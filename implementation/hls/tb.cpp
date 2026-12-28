// tb.cpp: testbench shared by both IPs. Define KERNEL_NAME (cnn_kernel or snn_kernel) via the compiler flags / the HLS config.
// vectors.txt: per case 384 window words (Q8.8) and the filter_sel (0 raw, 1 FIR, 2 IIR), then 6 expected words [class, logit0..logit4]. Returns 0 only if every case matches.
#include <stdio.h>
#include <stdint.h>
#ifndef KERNEL_NAME
#error "define KERNEL_NAME"
#endif
void KERNEL_NAME(const int16_t *window, int filter_sel, int *pred_out, int16_t logits_out[5]);

int main(int argc, char **argv)
{
    FILE *f = fopen(argc > 1 ? argv[1] : "vectors.txt", "r");
    if (!f) { printf("cannot open the vector file\n"); return 2; }
    int cases = 0, bad = 0, v;
    for (;;) {
        static int16_t w[384]; int16_t exp[6], lg[5]; int pred = -1, n;
        for (n = 0; n < 384; n++) { if (fscanf(f, "%d", &v) != 1) break; w[n] = (int16_t)v; }
        if (n < 384) break;
        int sel; if (fscanf(f, "%d", &sel) != 1) return 2;
        for (n = 0; n < 6; n++) { if (fscanf(f, "%d", &v) != 1) return 2; exp[n] = (int16_t)v; }
        KERNEL_NAME(w, sel, &pred, lg);
        int ok = (pred == exp[0]);
        for (n = 0; n < 5; n++) if (lg[n] != exp[1 + n]) ok = 0;
        if (!ok) { bad++; if (bad <= 5) printf("MISMATCH in case %d (pred %d, expected %d)\n", cases, pred, exp[0]); }
        cases++;
    }
    printf("%s: %d cases, %d mismatches -> %s\n", argc > 1 ? argv[1] : "vectors.txt", cases, bad, (cases > 0 && bad == 0) ? "PASS" : "FAIL");
    return (cases > 0 && bad == 0) ? 0 : 1;
}
