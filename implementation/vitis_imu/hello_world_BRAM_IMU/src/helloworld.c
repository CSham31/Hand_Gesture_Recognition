#include <stdio.h>
#include <stdint.h>
#include "platform.h"
#include "xil_printf.h"
#include "xparameters.h"
#include "sleep.h"
#include "xuartps_hw.h"        // XUartPs_IsReceiveData / XUartPs_ReadReg: type r, f or i in the serial terminal
#define WIN_PRINTF xil_printf   // the window printer in imu_window.h uses xil_printf on the board
#include "imu_filters.h"        // FIR and IIR, fixed point
#include "imu_window.h"         // trim + normalise + 64 steps
#define USE_ACCEL            // uncomment when the CNN/SNN accelerator is in the bitstream, and the base addresses are in ps_inference.h
#ifdef USE_ACCEL
#include "ps_inference.h"
#endif

// Time measurement: the ARM Cortex-A9 cycle counter (PMU), read with two assembler instructions. It needs no BSP header
// (xtime_l.h is not installed in this platform) and counts CPU cycles. 32 bit: it wraps after 6.6 s, and we only subtract.
#if defined(XPAR_CPU_CORE_CLOCK_FREQ_HZ)
  #define CPU_HZ  ((u64)XPAR_CPU_CORE_CLOCK_FREQ_HZ)
#elif defined(XPAR_CPU_CORTEXA9_CORE_CLOCK_FREQ_HZ)
  #define CPU_HZ  ((u64)XPAR_CPU_CORTEXA9_CORE_CLOCK_FREQ_HZ)
#else
  #define CPU_HZ  650000000ULL
#endif
typedef uint32_t tick_t;
#if defined(__arm__)
static inline void tick_init(void)
{
    uint32_t v;
    __asm__ volatile("mrc p15, 0, %0, c9, c12, 0" : "=r"(v));      // PMCR
    v |= 1u | 4u;                                                   // enable counters, reset the cycle counter
    __asm__ volatile("mcr p15, 0, %0, c9, c12, 0" :: "r"(v));
    __asm__ volatile("mcr p15, 0, %0, c9, c12, 1" :: "r"(0x80000000u));   // PMCNTENSET: enable the cycle counter
}
static inline tick_t tick_now(void)
{
    uint32_t v;
    __asm__ volatile("mrc p15, 0, %0, c9, c13, 0" : "=r"(v));      // PMCCNTR
    return v;
}
#else                                   /* host syntax check only */
static inline void tick_init(void) {}
static inline tick_t tick_now(void) { return 0; }
#endif

// Which UART receives the keys r / f / i / x: the same one that prints. The macro name differs between Vitis versions.
#ifndef STDIN_BASEADDRESS
  #ifdef STDOUT_BASEADDRESS
    #define STDIN_BASEADDRESS STDOUT_BASEADDRESS
  #elif defined(XPAR_XUARTPS_0_BASEADDR)
    #define STDIN_BASEADDRESS XPAR_XUARTPS_0_BASEADDR
  #elif defined(XPAR_PS7_UART_0_BASEADDR)
    #define STDIN_BASEADDRESS XPAR_PS7_UART_0_BASEADDR
  #else
    #error "No UART base address macro found: look in xparameters.h for the UART and define STDIN_BASEADDRESS"
  #endif
#endif

#define BRAM_BASE   XPAR_AXI_BRAM_CTRL_0_BASEADDR
#define MEM(A)      (((volatile u32*)BRAM_BASE)[A])

#define MAGIC       0x494D5532u
#define W_MAGIC     0
#define W_COUNT     1          // SAMPLE_COUNT, written last by the PL
#define SLOT_BASE   16         // word index of slot 0
#define SLOT_WORDS  8
#define N_SLOTS     256

// Which stream is printed:  r = raw,  f = FIR,  i = IIR   (change it any time by typing the key)
enum { M_RAW = 0, M_FIR = 1, M_IIR = 2 };
static const char *MODE_NAME[3] = { "raw", "fir", "iir" };
#define DEFAULT_MODE  M_RAW

// Gesture trigger: 'g' = start a gesture capture, 's' = stop it early; it also stops by itself after GEST_MAX samples (5 s).
// Then the window (trim -> normalise -> 64 steps) is computed on the PS and printed.
#define GEST_MAX  505
static int16_t gest[3][WIN_MAXN][WIN_CH];     // the gesture in all three streams: [0] raw, [1] FIR, [2] IIR
static double  win[3][WIN_STEPS][WIN_CH];     // and its three windows

// 'x' = capture N_CAP consecutive samples of raw + FIR + IIR in RAM, then print them all (check them in Python)
#define N_CAP  512
static int16_t cap[N_CAP][18];      // per sample: raw ax..gz, FIR ax..gz, IIR ax..gz (counts)
static u32     cap_seq[N_CAP];

// v is already scaled by 10^dec (dec = 3 or 4); prints e.g. -0.9609
static void fmt_fixed(char *o, int32_t v, int dec)
{
    int neg = v < 0;
    uint32_t a = neg ? (uint32_t)(-v) : (uint32_t)v;
    if (dec == 4)
        sprintf(o, "%s%u.%04u", neg ? "-" : "", (unsigned)(a / 10000u), (unsigned)(a % 10000u));
    else
        sprintf(o, "%s%u.%03u", neg ? "-" : "", (unsigned)(a / 1000u), (unsigned)(a % 1000u));
}

int main(void)
{
    init_platform();
    sleep(1);

    xil_printf("# BRAM base 0x%08x, magic 0x%08x (expect 0x494D5532)\r\n",
               (unsigned)BRAM_BASE, (unsigned)MEM(W_MAGIC));
    if (MEM(W_MAGIC) != MAGIC)
        xil_printf("# WARN: magic word wrong, is the new bitstream loaded?\r\n");

    u32 last     = MEM(W_COUNT);      // start at the newest sample
    u32 overruns = 0;
    u32 printed  = 0;
    int have_t0  = 0;

    int mode = DEFAULT_MODE;
#ifdef USE_ACCEL
    int quiet = 1;                                   // accelerator test: do not print the sample stream (only # lines); type q to switch it on/off
#else
    int quiet = 0;
#endif
    fir_state_t fir; iir_state_t iir;
    fir_init(&fir); iir_init(&iir);
    tick_init();
    int capturing = 0;
    int gesturing = 0, stop_req = 0;
    u32 ngest = 0, gest_seq0 = 0, gest_seq1 = 0, gest_ts1 = 0;
    u32 ncap = 0;
    tick_t t_cap_last = 0;                        // time of the last captured sample (stall detection)
    u64 t_fir_sum = 0, t_iir_sum = 0;            // filter time, in CPU cycles, summed over the last 100 samples
    xil_printf("# MODE %s  (r = raw, f = FIR, i = IIR | x = capture 512 samples of all three | g = start a gesture, s = stop it | q = stream printing on/off)\r\n", MODE_NAME[mode]);
    u32 t0       = 0;

    while (1) {
        while (XUartPs_IsReceiveData(STDIN_BASEADDRESS)) {           // non-blocking key check
            char ch = (char)XUartPs_ReadReg(STDIN_BASEADDRESS, XUARTPS_FIFO_OFFSET);
            int m = (ch == 'r') ? M_RAW : (ch == 'f') ? M_FIR : (ch == 'i') ? M_IIR : -1;
            if (m >= 0) { mode = m; xil_printf("# MODE %s\r\n", MODE_NAME[mode]); }
            if (ch == 'g' && !gesturing) {            // gesture trigger: start
                gesturing = 1; stop_req = 0; ngest = 0;
                xil_printf("# GESTURE start (stream %s): draw ONE gesture now, then press s (auto stop after 5 s)\r\n", MODE_NAME[mode]);
            }
            if (ch == 's') stop_req = 1;
            if (ch == 'q') { quiet = !quiet; xil_printf("# STREAM printing %s (q toggles)\r\n", quiet ? "OFF" : "ON"); }
            if (ch == 'x') {                         // start a capture: restart both filters on the next sample
                fir_init(&fir); iir_init(&iir);
                capturing = 1; ncap = 0; t_cap_last = tick_now();
                xil_printf("# CAPTURE start: move the board for 5 s, no printing until it is done\r\n");
            }
        }
        if (capturing) {                             // no new sample for 3 s: the sensor stream has stopped
            if ((tick_t)(tick_now() - t_cap_last) > (tick_t)(3ULL * CPU_HZ)) {
                capturing = 0;
                xil_printf("# CAPTURE stalled: no new samples for 3 s (got %u of %u). Is the IMU stream running?\r\n", (unsigned)ncap, (unsigned)N_CAP);
            }
        }
        u32 c1, c2;
        do { c1 = MEM(W_COUNT); c2 = MEM(W_COUNT); } while (c1 != c2);   // read twice

        if (c1 - last > N_SLOTS) {                 // PS too slow: slots were overwritten
            overruns += (c1 - last) - N_SLOTS;
            last = c1 - N_SLOTS;
            xil_printf("# WARN: overruns so far %u\r\n", (unsigned)overruns);
        }

        while (last != c1) {
            u32 b  = SLOT_BASE + (last % N_SLOTS) * SLOT_WORDS;
            u32 ts = MEM(b + 1);
            u32 w2 = MEM(b + 2);                   // {ay, ax}
            u32 w3 = MEM(b + 3);                   // {gx, az}
            u32 w4 = MEM(b + 4);                   // {gz, gy}
            u32 w5 = MEM(b + 5);                   // {0000, WHO_AM_I, STATUS}

            int16_t x[6] = { (int16_t)(w2 & 0xFFFF), (int16_t)(w2 >> 16),      // ax, ay
                             (int16_t)(w3 & 0xFFFF), (int16_t)(w3 >> 16),      // az, gx
                             (int16_t)(w4 & 0xFFFF), (int16_t)(w4 >> 16) };    // gy, gz  (raw counts)
            int16_t yf[6], yi[6];

            // Run BOTH filters on EVERY sample (their state needs the whole stream), then print the selected one.
            tick_t ta = tick_now(); fir_step(&fir, x, yf);
            tick_t tb = tick_now(); iir_step(&iir, x, yi);
            tick_t tc = tick_now();
            t_fir_sum += (tick_t)(tb - ta); t_iir_sum += (tick_t)(tc - tb);      // CPU cycles

            if (gesturing) {                         // store the gesture in all three streams (raw, FIR, IIR), no printing meanwhile
                for (int k = 0; k < WIN_CH; k++) { gest[0][ngest][k] = x[k]; gest[1][ngest][k] = yf[k]; gest[2][ngest][k] = yi[k]; }
                if (ngest == 0) gest_seq0 = MEM(b);
                gest_seq1 = MEM(b); gest_ts1 = ts;
                ngest++;
                if (ngest >= GEST_MAX || stop_req) {
                    gesturing = 0;
                    int m[3]; u32 us[3];
                    for (int sidx = 0; sidx < 3; sidx++) {                    // trim, normalise, 64 steps for each stream
                        tick_t w0 = tick_now();
                        m[sidx] = window_make(gest[sidx], (int)ngest, win[sidx]);
                        us[sidx] = (u32)(((u64)(tick_t)(tick_now() - w0) * 1000000ULL) / CPU_HZ);
                    }
                    xil_printf("# WINDOW stream=%s samples=%u kept=%d time_us=%u seq=%u..%u\r\n", MODE_NAME[mode], (unsigned)ngest, m[mode], (unsigned)us[mode],
                               (unsigned)gest_seq0, (unsigned)gest_seq1);
                    window_print(gest[mode], (int)ngest, win[mode], m[mode]);   // the stream selected with r / f / i (for the notebooks)
#ifdef USE_ACCEL
                    for (int model = 0; model < 2; model++) {                  // 0 = CNN, 1 = SNN: both IPs are in the bitstream
                        const char *mname = model ? "snn" : "cnn";
                        uintptr_t mbase = model ? SNN_CTRL_BASEADDR : CNN_CTRL_BASEADDR;
                        for (int sidx = 0; sidx < 3; sidx++) {                // same gesture, the matching weights for each stream
                            if (m[sidx] <= 0) { xil_printf("# PRED model=%s stream=%s no window (code %d)\r\n", mname, MODE_NAME[sidx], m[sidx]); continue; }
                            int pred = -1; int16_t lg[5]; tick_t i0 = tick_now();
                            int rc = accel_run(mbase, win[sidx], sidx, &pred, lg);
                            u32 ius = (u32)(((u64)(tick_t)(tick_now() - i0) * 1000000ULL) / CPU_HZ);
                            if (rc == 0 && pred >= 0 && pred < 5)
                                xil_printf("# PRED model=%s stream=%s class=%d %s seq=%u ts=%u logits_q88=%d,%d,%d,%d,%d time_us=%u\r\n", mname, MODE_NAME[sidx], pred, ACC_CLASS[pred],
                                           (unsigned)gest_seq1, (unsigned)gest_ts1, (int)lg[0], (int)lg[1], (int)lg[2], (int)lg[3], (int)lg[4], (unsigned)ius);
                            else
                                xil_printf("# PRED model=%s stream=%s error %d (accelerator did not finish?)\r\n", mname, MODE_NAME[sidx], rc);
                        }
                    }
#endif
                    xil_printf("# GESTURE done\r\n");
                    last = MEM(W_COUNT);               // printing took seconds: skip the backlog
                    break;
                }
                last++;
                continue;
            }

            if (capturing) {                         // store raw + FIR + IIR, print nothing until the buffer is full
                for (int k = 0; k < 6; k++) { cap[ncap][k] = x[k]; cap[ncap][6 + k] = yf[k]; cap[ncap][12 + k] = yi[k]; }
                cap_seq[ncap] = MEM(b);              // slot word 0 = sample sequence number
                t_cap_last = tick_now();
                if (++ncap == N_CAP) {
                    capturing = 0;
                    for (u32 i = 0; i < N_CAP; i++) {
                        xil_printf("#X,%u", (unsigned)cap_seq[i]);
                        for (int k = 0; k < 18; k++) xil_printf(",%d", (int)cap[i][k]);
                        xil_printf("\r\n");
                    }
                    xil_printf("# CAPTURE done\r\n");
                    last = MEM(W_COUNT);             // printing took seconds: skip the backlog
                    break;
                }
                last++;
                continue;
            }

            const int16_t *o = (mode == M_FIR) ? yf : (mode == M_IIR) ? yi : x;
            int32_t ax = o[0], ay = o[1], az = o[2], gx = o[3], gy = o[4], gz = o[5];

            if (!have_t0) { t0 = ts; have_t0 = 1; }
            // one tick = 66 clocks of 125 MHz = 0.528 us (check against clk_divider)
            u32 t_us = (u32)(((uint64_t)(ts - t0) * 66u) / 125u);

            // accel: counts x 0.122 mg   -> units of 1e-4 g
            // gyro : counts x 8.75 mdps  -> units of 1e-3 dps
            int32_t a4[3] = { (ax * 122 + (ax >= 0 ? 50 : -50)) / 100,
                              (ay * 122 + (ay >= 0 ? 50 : -50)) / 100,
                              (az * 122 + (az >= 0 ? 50 : -50)) / 100 };
            int32_t g3[3] = { (gx * 875 + (gx >= 0 ? 50 : -50)) / 100,
                              (gy * 875 + (gy >= 0 ? 50 : -50)) / 100,
                              (gz * 875 + (gz >= 0 ? 50 : -50)) / 100 };

            char s[6][16];
            for (int i = 0; i < 3; i++) {
                fmt_fixed(s[i],     a4[i], 4);
                fmt_fixed(s[3 + i], g3[i], 3);
            }

            if (!quiet)
            xil_printf("%u,%s,%s,%s,%s,%s,%s\r\n",
                       (unsigned)t_us, s[0], s[1], s[2], s[3], s[4], s[5]);

            // about once a second: tell the notebook which chip answered (ignored by the plot)
            if (++printed % 100 == 0 && !quiet) {
                xil_printf("# READY: LSM6DSO32 WHO_AM_I 0x%02x, ~101 Hz\r\n",
                           (unsigned)((w5 >> 8) & 0xFF));
                // mean time per sample for each filter (6 channels), in nanoseconds
                u32 ns_f = (u32)((t_fir_sum * 1000000000ULL) / (100ULL * CPU_HZ));
                u32 ns_i = (u32)((t_iir_sum * 1000000000ULL) / (100ULL * CPU_HZ));
                xil_printf("# PS filter time per sample: FIR %u ns, IIR %u ns\r\n", (unsigned)ns_f, (unsigned)ns_i);
                t_fir_sum = t_iir_sum = 0;
            }
            last++;
        }
    }
}