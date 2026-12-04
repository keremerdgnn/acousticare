/*
 * dsp_host_test.c - dsp.c'yi bilgisayarda (ESP32 olmadan) çalıştırır.
 * Derleme:  gcc -O2 -I../main dsp_host_test.c ../main/dsp.c -lm -o dsp_host_test
 * Kullanım: dsp_host_test body.f32 ref.f32 out_prefix [mod 0/1/2] [mu] [L] [anc 0/1] [gate 0/1] [agc 0/1] [beat_mu_scale] [mu_slow] [combo 0/1] [algo 0=NLMS 1=RLS]
 *   *.f32: 16 kHz, float32, ±1.0 normalize ham mikrofon verisi
 * Çıktı:    out_prefix_clean.f32 / _body.f32 / _ref.f32 (4 kHz), stdout'a BPM/ANC
 */
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include "dsp.h"

static float *load(const char *p, long *n) {
    FILE *f = fopen(p, "rb"); if (!f) { perror(p); exit(1); }
    fseek(f, 0, SEEK_END); long sz = ftell(f); fseek(f, 0, SEEK_SET);
    float *b = malloc(sz); *n = sz / 4; fread(b, 4, *n, f); fclose(f); return b;
}

int main(int argc, char **argv) {
    if (argc < 4) { fprintf(stderr, "kullanim: %s body ref out [mod mu L anc gate]\n", argv[0]); return 1; }
    long nb, nr; float *b = load(argv[1], &nb), *r = load(argv[2], &nr);
    long n = nb < nr ? nb : nr;
    static dsp_state_t s;
    dsp_init(&s, argc > 4 ? atoi(argv[4]) : DSP_MODE_KALP);
    if (argc > 5) s.nlms_mu = atof(argv[5]);
    if (argc > 6) s.nlms_L = atoi(argv[6]);
    if (argc > 7) s.anc_enable = atoi(argv[7]);
    if (argc > 8) s.gate_enable = atoi(argv[8]);
    if (argc > 10) s.nlms_beat_mu_scale = atof(argv[10]);
    if (argc > 11) s.nlms_mu_slow = atof(argv[11]);
    if (argc > 12) s.nlms_combo = atoi(argv[12]);
    if (argc > 13) s.anc_algo = atoi(argv[13]);
    if (argc > 9) { s.agc_enable = atoi(argv[9]); if (!s.agc_enable) s.out_gain = 1.0f; }

    char fn[512];
    sprintf(fn, "%s_clean.f32", argv[3]); FILE *fc = fopen(fn, "wb");
    sprintf(fn, "%s_body.f32", argv[3]);  FILE *fb = fopen(fn, "wb");
    sprintf(fn, "%s_ref.f32", argv[3]);   FILE *fr = fopen(fn, "wb");

    const int BLK = 64;   /* firmware ile aynı: 64 çerçeve = 4 ms */
    float ob[BLK], orf[BLK], oc[BLK];
    clock_t t0 = clock();
    long next_report = DSP_FS_IN;
    for (long i = 0; i + BLK <= n; i += BLK) {
        int k = dsp_process_block(&s, b + i, r + i, BLK, ob, orf, oc);
        fwrite(oc, 4, k, fc); fwrite(ob, 4, k, fb); fwrite(orf, 4, k, fr);
        if (i + BLK >= next_report) {
            printf("t=%5.1fs  BPM=%6.1f (guven %.2f)  ANC=%5.1f dB  kapi=%.2f  taban=%.2e  lambda=%.2f\n",
                   (double)(i + BLK) / DSP_FS_IN, s.bpm, s.bpm_conf,
                   dsp_anc_reduction_db(&s), s.gate_gain, s.noise_floor, s.combo_lambda);
            next_report += DSP_FS_IN;
        }
    }
    double sec = (double)(clock() - t0) / CLOCKS_PER_SEC;
    printf("RLS sifirlama=%u\n", s.rls_resets);
    printf("islem: %.3f s ses icin %.4f s CPU (x86); giris kirpilma=%u\n",
           (double)n / DSP_FS_IN, sec, s.in_clip_count);
    fclose(fc); fclose(fb); fclose(fr);
    return 0;
}
