/* dfx_live.c : live gesture recognition with a swappable model (DFX) on the PYNQ-Z2.
 *
 *   IMU (static PL) -> BRAM ring buffer -> PS: FIR and IIR filters, gesture capture, window (64 x 6) -> the CNN OR the SNN in the partition.
 *
 * Use it with the live notebook (board_app/(C) board_live_app.ipynb): draw a gesture, read the answer, press "Swap model", draw again.
 * It prints the same '# WINDOW', '#W', '# PRED ...', '# GESTURE done' lines as helloworld_ps_filters.c, but only for the model that is loaded,
 * plus  '# MODEL loaded=cnn|snn'  and, after a swap, '# DFX SWAP ...', the replay check and '# SWAP done'.
 *
 * Keys (115200 baud):  g = start a gesture, s = stop it (auto stop after 5 s), r / f / i = which stream is printed, q = stream printing on/off,
 *                      w = swap CNN <-> SNN, p = replay the 6 stored windows on the loaded model, t = status, h = help.
 * Build: add dfx_live.c, dfx_core.h, dfx_replay.h, imu_filters.h, imu_window.h to an application project (and no other file with a main).
 * Start-up (XSCT) is the same as for dfx_swap_test.c: full bitstream of config_cnn, partials into DDR at 0x10000000 and 0x11000000, run the ELF. */
#include "dfx_core.h"
#define WIN_PRINTF xil_printf
#include "imu_filters.h"
#include "imu_window.h"

typedef uint32_t tick_t;

#define MAGIC       0x494D5532u
#define W_MAGIC     0
#define SLOT_BASE   16
#define SLOT_WORDS  8
#define MEM(A)      BRAM_WORD(A)

enum { M_RAW = 0, M_FIR = 1, M_IIR = 2 };
static const char *STREAM_NAME[3] = { "raw", "fir", "iir" };
static const char *ACC_CLASS[5] = { "circle", "square", "triangle", "stroke", "idle" };

#define GEST_MAX  505
static int16_t gest[3][WIN_MAXN][WIN_CH];     /* the gesture in all three streams: [0] raw, [1] FIR, [2] IIR */
static double  win[3][WIN_STEPS][WIN_CH];     /* and its three windows */
static int16_t acc_win[WIN_STEPS * WIN_CH] __attribute__((aligned(64)));

/* float -> Q8.8, round half away from zero, saturate (same rule as c_hls_models.to_q88 in Python) */
static inline int16_t acc_q88(double v)
{
    double s = v * 256.0;
    s += (s >= 0.0) ? 0.5 : -0.5;
    if (s > 32767.0) s = 32767.0;
    if (s < -32768.0) s = -32768.0;
    return (int16_t)(int32_t)s;
}

/* run one window (doubles) on the module that is loaded now. filter_sel 0 raw, 1 FIR, 2 IIR. Returns 0 on success. */
static int accel_run_win(const double w[WIN_STEPS][WIN_CH], int filter_sel, int *pred, int16_t logits[5])
{
    for (int t = 0; t < WIN_STEPS; t++)
        for (int c = 0; c < WIN_CH; c++) acc_win[t * WIN_CH + c] = acc_q88(w[t][c]);
    return accel_run_q88(acc_win, filter_sel, pred, logits);
}

static void help(void)
{
    xil_printf("# keys: g start gesture, s stop | r f i stream | q stream printing | w swap model | p replay | t status | h help\r\n");
}

int main(void)
{
#ifdef USE_PLATFORM_C
    init_platform();
#else
    Xil_DCacheEnable();
#endif
    tick_init();
    sleep(1);
    {   /* measure the CPU clock: cycles counted in 100 ms */
        uint32_t c0 = tick_now(); usleep(100000); uint32_t c1 = tick_now();
        cpu_hz = (u64)(uint32_t)(c1 - c0) * 10ULL;
        xil_printf("# TICK check: %u ticks in 100 ms -> %u MHz CPU clock\r\n", (unsigned)(c1 - c0), (unsigned)(cpu_hz / 1000000ULL));
    }
    if (pcap_init() != 0) xil_printf("# WARN: PCAP (devcfg) driver did not initialise\r\n");
    gpio_write(OUT_RUN);

    xil_printf("# BRAM base 0x%08x, magic 0x%08x (expect 0x494D5532)\r\n", (unsigned)BRAM_BASE, (unsigned)MEM(W_MAGIC));
    if (MEM(W_MAGIC) != MAGIC) xil_printf("# WARN: magic word wrong, is the bitstream loaded?\r\n");
    xil_printf("# DFX live. GPIO 0x%08x, accelerator 0x%08x, gpio_in=0x%x, AP_CTRL=0x%x\r\n", (unsigned)DFX_GPIO_BASE, (unsigned)ACC_BASE,
               (unsigned)gpio_in(), (unsigned)Xil_In32(ACC_BASE + REG_AP_CTRL));
    xil_printf("# MODEL loaded=%s\r\n", MODEL_NAME[cur_model]);

    u32 last = MEM(W_COUNT);
    u32 overruns = 0, printed = 0;
    int mode = M_IIR;                      /* which stream is printed: the deployment filter */
    int quiet = 1;                         /* no sample stream (type q to switch it on/off) */
    fir_state_t fir; iir_state_t iir;
    fir_init(&fir); iir_init(&iir);
    int gesturing = 0, stop_req = 0;
    u32 ngest = 0, gest_seq0 = 0, gest_seq1 = 0, gest_ts1 = 0;
    u64 t_fir_sum = 0, t_iir_sum = 0;
    help();

    while (1) {
        while (XUartPs_IsReceiveData(STDIN_BASEADDRESS)) {
            char ch = (char)XUartPs_ReadReg(STDIN_BASEADDRESS, XUARTPS_FIFO_OFFSET);
            int m = (ch == 'r') ? M_RAW : (ch == 'f') ? M_FIR : (ch == 'i') ? M_IIR : -1;
            if (m >= 0) { mode = m; xil_printf("# MODE %s\r\n", STREAM_NAME[mode]); }
            if (ch == 'g' && !gesturing) {
                gesturing = 1; stop_req = 0; ngest = 0;
                xil_printf("# GESTURE start (stream %s, model %s): draw ONE gesture now, then press s (auto stop after 5 s)\r\n", STREAM_NAME[mode], MODEL_NAME[cur_model]);
            }
            if (ch == 's') stop_req = 1;
            if (ch == 'q') { quiet = !quiet; xil_printf("# STREAM printing %s (q toggles)\r\n", quiet ? "OFF" : "ON"); }
            if (ch == 'h') help();
            if (ch == 't') xil_printf("# MODEL loaded=%s gpio_out=0x%x gpio_in=0x%x ap_ctrl=0x%x ring_counter=%u\r\n", MODEL_NAME[cur_model],
                                      (unsigned)gpio_shadow, (unsigned)gpio_in(), (unsigned)Xil_In32(ACC_BASE + REG_AP_CTRL), (unsigned)MEM(W_COUNT));
            if (ch == 'p' && !gesturing) replay_all(cur_model, 1);
            if (ch == 'w') {
                if (gesturing) {
                    xil_printf("# SWAP refused: a gesture is being captured (press s first)\r\n");
                } else {
                    swap_stats_t st;
                    int rc = dfx_swap(cur_model == MODEL_CNN ? MODEL_SNN : MODEL_CNN, &st);
                    xil_printf("# MODEL loaded=%s\r\n", MODEL_NAME[cur_model]);
                    if (rc == 0) replay_all(cur_model, 1);
                    xil_printf("# SWAP done rc=%d\r\n", rc);
                    /* the IMU kept writing into the ring buffer during the swap: do NOT skip it, the loop below processes the backlog in order,
                     * so the filter state stays continuous */
                }
            }
        }
        u32 c1, c2;
        do { c1 = MEM(W_COUNT); c2 = MEM(W_COUNT); } while (c1 != c2);

        if (c1 - last > N_SLOTS) {
            overruns += (c1 - last) - N_SLOTS;
            last = c1 - N_SLOTS;
            xil_printf("# WARN: overruns so far %u\r\n", (unsigned)overruns);
        }

        while (last != c1) {
            u32 b  = SLOT_BASE + (last % N_SLOTS) * SLOT_WORDS;
            u32 ts = MEM(b + 1);
            u32 w2 = MEM(b + 2), w3 = MEM(b + 3), w4 = MEM(b + 4);
            int16_t x[6] = { (int16_t)(w2 & 0xFFFF), (int16_t)(w2 >> 16), (int16_t)(w3 & 0xFFFF), (int16_t)(w3 >> 16),
                             (int16_t)(w4 & 0xFFFF), (int16_t)(w4 >> 16) };
            int16_t yf[6], yi[6];

            tick_t ta = tick_now(); fir_step(&fir, x, yf);
            tick_t tb = tick_now(); iir_step(&iir, x, yi);
            tick_t tc = tick_now();
            t_fir_sum += (tick_t)(tb - ta); t_iir_sum += (tick_t)(tc - tb);

            if (gesturing) {
                for (int k = 0; k < WIN_CH; k++) { gest[0][ngest][k] = x[k]; gest[1][ngest][k] = yf[k]; gest[2][ngest][k] = yi[k]; }
                if (ngest == 0) gest_seq0 = MEM(b);
                gest_seq1 = MEM(b); gest_ts1 = ts;
                ngest++;
                if (ngest >= GEST_MAX || stop_req) {
                    gesturing = 0;
                    int m[3]; u32 us[3];
                    for (int sidx = 0; sidx < 3; sidx++) {
                        tick_t w0 = tick_now();
                        m[sidx] = window_make(gest[sidx], (int)ngest, win[sidx]);
                        us[sidx] = ticks_to_us((tick_t)(tick_now() - w0));
                    }
                    xil_printf("# WINDOW stream=%s samples=%u kept=%d time_us=%u seq=%u..%u\r\n", STREAM_NAME[mode], (unsigned)ngest, m[mode], (unsigned)us[mode],
                               (unsigned)gest_seq0, (unsigned)gest_seq1);
                    window_print(gest[mode], (int)ngest, win[mode], m[mode]);
                    xil_printf("# MODEL loaded=%s\r\n", MODEL_NAME[cur_model]);
                    for (int sidx = 0; sidx < 3; sidx++) {              /* the loaded model on raw, FIR and IIR */
                        if (m[sidx] <= 0) { xil_printf("# PRED model=%s stream=%s no window (code %d)\r\n", MODEL_NAME[cur_model], STREAM_NAME[sidx], m[sidx]); continue; }
                        int pred = -1; int16_t lg[5]; tick_t i0 = tick_now();
                        int rc = accel_run_win(win[sidx], sidx, &pred, lg);
                        u32 ius = ticks_to_us((tick_t)(tick_now() - i0));
                        if (rc == 0 && pred >= 0 && pred < 5)
                            xil_printf("# PRED model=%s stream=%s class=%d %s seq=%u ts=%u logits_q88=%d,%d,%d,%d,%d time_us=%u\r\n", MODEL_NAME[cur_model], STREAM_NAME[sidx],
                                       pred, ACC_CLASS[pred], (unsigned)gest_seq1, (unsigned)gest_ts1, (int)lg[0], (int)lg[1], (int)lg[2], (int)lg[3], (int)lg[4], (unsigned)ius);
                        else
                            xil_printf("# PRED model=%s stream=%s error %d (accelerator did not finish?)\r\n", MODEL_NAME[cur_model], STREAM_NAME[sidx], rc);
                    }
                    xil_printf("# GESTURE done\r\n");
                    last = MEM(W_COUNT);          /* printing took seconds: skip this backlog (not the swap backlog) */
                    break;
                }
                last++;
                continue;
            }

            const int16_t *o = (mode == M_FIR) ? yf : (mode == M_IIR) ? yi : x;
            if (!quiet) {
                xil_printf("%u,%d,%d,%d,%d,%d,%d\r\n", (unsigned)ts, (int)o[0], (int)o[1], (int)o[2], (int)o[3], (int)o[4], (int)o[5]);
                if (++printed % 100 == 0) {
                    u32 ns_f = (u32)((t_fir_sum * 1000000000ULL) / (100ULL * cpu_hz));
                    u32 ns_i = (u32)((t_iir_sum * 1000000000ULL) / (100ULL * cpu_hz));
                    xil_printf("# PS filter time per sample: FIR %u ns, IIR %u ns\r\n", (unsigned)ns_f, (unsigned)ns_i);
                    t_fir_sum = t_iir_sum = 0;
                }
            }
            last++;
        }
    }
    return 0;
}
