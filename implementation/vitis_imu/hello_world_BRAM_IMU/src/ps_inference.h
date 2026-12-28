/* ps_inference.h: run one gesture window through the CNN or SNN accelerator (PL), bare metal. 
 * NOT compiled into the program unless you  #define USE_ACCEL  in helloworld_ps_filters.c (it needs the accelerator in the bitstream).
 *
 *   window (64 x 6 doubles) -> Q8.8 int16 in a DDR buffer -> flush the cache -> write the buffer address to the IP -> ap_start
 *   -> poll ap_done -> read the class and the 5 logits from the IP's AXI-Lite registers.
 *
 * The IP holds the trained weights of all three filter variants; filter_sel picks the set that matches the stream the window came from:
 *   0 = raw, 1 = FIR, 2 = IIR.  So one IP and one data path serve all three filters.
 *
 * REGISTER MAP: the offsets below are my best guess from the lab's ds_cnn IP (control 0x00, input address 0x10/0x14, ...) and the argument
 * order (window, filter_sel, pred_out, logits_out). YOU MUST CHECK THEM against the file the HLS export generates:
 *   <ip>/drivers/.../src/x<kernel>_hw.h   -> XCNN_KERNEL_CONTROL_ADDR_WINDOW_DATA, ..._FILTER_SEL_DATA, ..._PRED_OUT_DATA, ..._LOGITS_OUT_BASE
 * and correct the four #defines below if they differ.
 */
#ifndef PS_INFERENCE_H
#define PS_INFERENCE_H
#include <stdint.h>
#include "xil_cache.h"
#include "xil_io.h"
#include "imu_window.h"

/* ---- from xparameters.h (name pattern XPAR_<IP NAME>_0_S_AXI_CONTROL_BASEADDR) or the Vivado Address Editor ---- */
/* Both networks are in the bitstream (Address Editor): CNN control 0x40010000, SNN control 0x40020000. The functions take the base address,
 * so one program runs both models. You can override the defaults with -D flags or the xparameters.h names. */
#ifndef CNN_CTRL_BASEADDR
#define CNN_CTRL_BASEADDR 0x40010000u
#endif
#ifndef SNN_CTRL_BASEADDR
#define SNN_CTRL_BASEADDR 0x40020000u
#endif

#define REG_AP_CTRL      0x00
#define REG_WINDOW_L     0x10
#define REG_WINDOW_H     0x14
#define REG_FILTER_SEL   0x1C     /* confirmed in xcnn_kernel_hw.h and xsnn_kernel_hw.h */
#define REG_PRED         0x24     /* confirmed */
#define REG_LOGITS       0x40     /* confirmed (base 0x40, high 0x4f). 5 x int16 packed two per 32-bit register */
#define AP_START         0x1
#define AP_DONE          0x2

static int16_t acc_win[WIN_STEPS * WIN_CH] __attribute__((aligned(64)));
static const char *ACC_CLASS[5] = { "circle", "square", "triangle", "stroke", "idle" };

/* float -> Q8.8, round half away from zero, saturate (the same rule as c_hls_models.to_q88 in Python) */
static inline int16_t acc_q88(double v)
{
    double s = v * 256.0;
    s += (s >= 0.0) ? 0.5 : -0.5;
    if (s > 32767.0) s = 32767.0;
    if (s < -32768.0) s = -32768.0;
    return (int16_t)(int32_t)s;
}

/* filter_sel: 0 raw, 1 FIR, 2 IIR (the stream the window came from). Returns 0 on success, -1 on timeout. pred = 0..4, logits[5] in Q8.8 */
static inline int accel_run(uintptr_t base, const double win[WIN_STEPS][WIN_CH], int filter_sel, int *pred, int16_t logits[5])
{
    for (int t = 0; t < WIN_STEPS; t++)
        for (int c = 0; c < WIN_CH; c++) acc_win[t * WIN_CH + c] = acc_q88(win[t][c]);
    Xil_DCacheFlushRange((UINTPTR)acc_win, sizeof acc_win);                    /* the IP reads DDR, not our cache */

    uint64_t addr = (uint64_t)(UINTPTR)acc_win;
    Xil_Out32(base + REG_WINDOW_L, (uint32_t)(addr & 0xFFFFFFFFu));
    Xil_Out32(base + REG_WINDOW_H, (uint32_t)(addr >> 32));
    Xil_Out32(base + REG_FILTER_SEL, (uint32_t)filter_sel);
    Xil_Out32(base + REG_AP_CTRL, AP_START);
    for (uint32_t guard = 0; !(Xil_In32(base + REG_AP_CTRL) & AP_DONE); guard++)
        if (guard > 100000000u) return -1;                                      /* about a second: something is wrong */

    *pred = (int)Xil_In32(base + REG_PRED);
    for (int k = 0; k < 5; k += 2) {
        uint32_t w = Xil_In32(base + REG_LOGITS + 2 * k);       /* two logits per register */
        logits[k] = (int16_t)(w & 0xFFFF);
        if (k + 1 < 5) logits[k + 1] = (int16_t)(w >> 16);
    }
    return 0;
}
#endif
