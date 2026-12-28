/* imu_window.h: from a captured gesture to the 64 x 6 network input. Pure C, no Xilinx headers.
 *
 * Same steps as the Python pipeline (scripts/notebooks/c_preproc.py: trim, normalise, to_steps), on FILTERED sensor counts:
 *   1. trim       : find where the hand actually moves and cut away the still parts before and after
 *   2. normalise  : remove the mean of every channel; divide accel (ax,ay,az) by their common RMS and gyro (gx,gy,gz) by theirs
 *   3. 64 steps   : resample the trimmed gesture to exactly 64 time steps (linear interpolation)
 * Nothing is fitted on data (no learned statistics), so training and deployment use the same function.
 * The result does not depend on the unit of the counts (the per-channel std and the per-group RMS cancel any scale).
 *
 *   x : n samples, each 6 int16 counts (ax ay az gx gy gz), already filtered, in time order
 *   out : 64 x 6 doubles.  Returns the number of samples kept after trimming (>= 2), or a negative error code.
 */
#ifndef IMU_WINDOW_H
#define IMU_WINDOW_H
#include <stdint.h>

/* sqrt without libm (the bare-metal link line may not include -lm): Newton iteration, v >= 0 */
static inline double win_sqrt(double v)
{
    if (v <= 0.0) return 0.0;
    double y = v > 1.0 ? v : 1.0;
    for (int i = 0; i < 64; i++) y = 0.5 * (y + v / y);
    return y;
}

#define WIN_STEPS   64
#define WIN_CH      6
#define WIN_MAXN    640            /* longest capture: 6.3 s at 101 Hz (the trigger stops at 5 s) */
#define TRIM_FRAC   0.15           /* motion = smoothed energy above 15 % of its maximum */
#define TRIM_PAD    5              /* samples kept before and after the motion */
#define TRIM_SMOOTH 15             /* moving-average length of the energy */

#define WIN_ERR_SHORT  (-1)        /* fewer than 40 samples */
#define WIN_ERR_NOMOVE (-2)        /* no sample above the threshold */

static inline int window_make(const int16_t x[][WIN_CH], int n, double out[WIN_STEPS][WIN_CH])
{
    static double e[WIN_MAXN], es[WIN_MAXN];
    static int16_t col[WIN_MAXN];
    double med[WIN_CH], sd[WIN_CH];
    if (n < 40) return WIN_ERR_SHORT;
    if (n > WIN_MAXN) n = WIN_MAXN;

    /* --- 1. trim: energy = sqrt( sum over channels of ((x - median) / std)^2 ), smoothed --- */
    for (int c = 0; c < WIN_CH; c++) {
        for (int i = 0; i < n; i++) col[i] = x[i][c];
        for (int i = 1; i < n; i++) {                          /* insertion sort, n <= 640 */
            int16_t v = col[i]; int j = i - 1;
            while (j >= 0 && col[j] > v) { col[j + 1] = col[j]; j--; }
            col[j + 1] = v;
        }
        med[c] = (n & 1) ? col[n / 2] : 0.5 * (col[n / 2 - 1] + col[n / 2]);
        double s = 0, s2 = 0;
        for (int i = 0; i < n; i++) { double d = x[i][c] - med[c]; s += d; s2 += d * d; }
        double m = s / n;                                      /* std of (x - median) = std of x (population) */
        { double var = s2 / n - m * m; sd[c] = win_sqrt(var > 0.0 ? var : 0.0); }
    }
    for (int i = 0; i < n; i++) {
        double q = 0;
        for (int c = 0; c < WIN_CH; c++) { double z = (x[i][c] - med[c]) / (sd[c] + 1e-9); q += z * z; }
        e[i] = win_sqrt(q);
    }
    double emax = 0;
    for (int i = 0; i < n; i++) {                              /* 'same' moving average, zero padded */
        double s = 0;
        for (int j = -(TRIM_SMOOTH / 2); j <= TRIM_SMOOTH / 2; j++) { int k = i + j; if (k >= 0 && k < n) s += e[k]; }
        es[i] = s / TRIM_SMOOTH;
        if (es[i] > emax) emax = es[i];
    }
    int first = -1, last = -1;
    for (int i = 0; i < n; i++) if (es[i] > TRIM_FRAC * emax) { if (first < 0) first = i; last = i; }
    if (first < 0) return WIN_ERR_NOMOVE;
    int a = first - TRIM_PAD; if (a < 0) a = 0;
    int b = last + TRIM_PAD + 1; if (b > n) b = n;
    int m = b - a;
    if (m < 2) return WIN_ERR_NOMOVE;

    /* --- 2. normalise: remove the mean, scale accel and gyro by their RMS --- */
    double mean[WIN_CH] = {0};
    for (int i = a; i < b; i++) for (int c = 0; c < WIN_CH; c++) mean[c] += x[i][c];
    for (int c = 0; c < WIN_CH; c++) mean[c] /= m;
    double ra = 0, rg = 0;
    for (int i = a; i < b; i++)
        for (int c = 0; c < WIN_CH; c++) { double d = x[i][c] - mean[c]; if (c < 3) ra += d * d; else rg += d * d; }
    ra = win_sqrt(ra / m) + 1e-9; rg = win_sqrt(rg / m) + 1e-9;

    /* --- 3. resample to 64 steps (np.interp on linspace(0,1,m) -> linspace(0,1,64)) --- */
    for (int k = 0; k < WIN_STEPS; k++) {
        double pos = (double)k * (m - 1) / (WIN_STEPS - 1);
        int i0 = (int)pos; if (i0 > m - 2) i0 = m - 2;
        double f = pos - i0;
        for (int c = 0; c < WIN_CH; c++) {
            double s = (c < 3) ? ra : rg;
            double v0 = (x[a + i0][c] - mean[c]) / s, v1 = (x[a + i0 + 1][c] - mean[c]) / s;
            out[k][c] = v0 * (1.0 - f) + v1 * f;
        }
    }
    return m;
}

/* Print a finished gesture: the filtered samples (#G) and the window (#W, values x 1000 as integers), so that Python can
 * recompute the window and run the models on it. WIN_PRINTF is xil_printf on the board and printf on the host. */
#ifndef WIN_PRINTF
#include <stdio.h>
#define WIN_PRINTF printf
#endif
static inline void window_print(const int16_t x[][WIN_CH], int n, double w[][WIN_CH], int m)
{
    for (int i = 0; i < n; i++)
        WIN_PRINTF("#G,%d,%d,%d,%d,%d,%d,%d\r\n", i, (int)x[i][0], (int)x[i][1], (int)x[i][2], (int)x[i][3], (int)x[i][4], (int)x[i][5]);
    if (m > 0)
        for (int k = 0; k < WIN_STEPS; k++) {
            int q[WIN_CH];
            for (int c = 0; c < WIN_CH; c++) q[c] = (int)(w[k][c] * 1000.0 + (w[k][c] >= 0 ? 0.5 : -0.5));
            WIN_PRINTF("#W,%d,%d,%d,%d,%d,%d,%d\r\n", k, q[0], q[1], q[2], q[3], q[4], q[5]);
        }
}
#endif
