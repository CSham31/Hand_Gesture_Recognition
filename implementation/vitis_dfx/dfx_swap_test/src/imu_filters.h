/* imu_filters.h: FIR and IIR low-pass filters for the 6 IMU channels, fixed point, pure C (no Xilinx headers).
 *
 * Bit-exact with scripts/notebooks/c_fixed_filters.py (the Python golden model), so the PS result equals what the
 * Python pipeline and the CNN/SNN were trained on.
 *
 *   input / output : int16_t[6] = ax, ay, az, gx, gy, gz in sensor counts
 *   coefficients   : Q1.15 (real value = number / 32768), DC gain exactly 1 (gravity and offsets pass unchanged)
 *   y = sat16( (sum + 2^14) >> 15 ),  the sum is 64-bit so nothing overflows
 *   FIR : 31 taps, Hamming, 15 Hz at 100 Hz, delay 15 samples (150 ms)
 *   IIR : 2nd-order Butterworth, 15 Hz at 100 Hz, direct form I
 *   The state starts at the first sample (no start-up transient), like lfilter_zi in the Python pipeline.
 *
 * Use: call fir_step / iir_step for EVERY sample in order (the state needs the whole stream).
 */
#ifndef IMU_FILTERS_H
#define IMU_FILTERS_H
#include <stdint.h>

#define FIR_TAPS 31
#define NCH      6

static const int32_t FIR_B[FIR_TAPS] = {
      55,    29,   -45,  -144,  -158,    42,   402,   585,
     194,  -769, -1601, -1203,  1096,  4796,  8264,  9682,      /* 9682 = centre tap */
    8264,  4796,  1096, -1203, -1601,  -769,   194,   585,
     402,    42,  -158,  -144,   -45,    29,    55 };           /* designed for 101.4 Hz (dataprep/filters.py, FS_DESIGN), sum = 32768 */

#define IIR_B0   4201
#define IIR_B1   8404
#define IIR_B2   4201
#define IIR_NA1  25027     /* minus a1 (a1 = -25027 / 32768) */
#define IIR_NA2  (-9065)   /* minus a2 (a2 =   9065 / 32768) */

static inline int16_t imu_round_sat(int64_t acc)
{
    int64_t v = (acc + 16384) >> 15;
    return (int16_t)(v > 32767 ? 32767 : (v < -32768 ? -32768 : v));
}

/* ---------------------------------------------------------------- FIR */
typedef struct {
    int16_t buf[NCH][32];      /* circular delay line per channel (32 entries, 31 used) */
    uint8_t head;              /* where the newest sample is stored */
    uint8_t first;             /* 1 until the first sample has arrived */
} fir_state_t;

static inline void fir_init(fir_state_t *s) { s->head = 0; s->first = 1; }

static inline void fir_step(fir_state_t *s, const int16_t x[NCH], int16_t y[NCH])
{
    if (s->first) {                                  /* history = first sample */
        for (int c = 0; c < NCH; c++)
            for (int i = 0; i < 32; i++) s->buf[c][i] = x[c];
        s->first = 0;
    }
    for (int c = 0; c < NCH; c++) {
        s->buf[c][s->head] = x[c];
        int64_t acc = 0;
        for (int k = 0; k < FIR_TAPS; k++)
            acc += (int64_t)FIR_B[k] * s->buf[c][(s->head - k) & 31];     /* x[n-k] */
        y[c] = imu_round_sat(acc);
    }
    s->head = (s->head + 1) & 31;
}

/* ---------------------------------------------------------------- IIR */
typedef struct {
    int16_t x1[NCH], x2[NCH], y1[NCH], y2[NCH];
    uint8_t first;
} iir_state_t;

static inline void iir_init(iir_state_t *s) { s->first = 1; }

static inline void iir_step(iir_state_t *s, const int16_t x[NCH], int16_t y[NCH])
{
    if (s->first) {                                  /* all history = first sample */
        for (int c = 0; c < NCH; c++) s->x1[c] = s->x2[c] = s->y1[c] = s->y2[c] = x[c];
        s->first = 0;
    }
    for (int c = 0; c < NCH; c++) {
        int64_t acc = (int64_t)IIR_B0 * x[c] + (int64_t)IIR_B1 * s->x1[c] + (int64_t)IIR_B2 * s->x2[c]
                    + (int64_t)IIR_NA1 * s->y1[c] + (int64_t)IIR_NA2 * s->y2[c];
        int16_t v = imu_round_sat(acc);
        y[c] = v;
        s->x2[c] = s->x1[c]; s->x1[c] = x[c];
        s->y2[c] = s->y1[c]; s->y1[c] = v;
    }
}
#endif
