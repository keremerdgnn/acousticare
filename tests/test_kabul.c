/*
 * test_kabul.c - SPEC.md'deki kabul kriterlerinin (KK) otomatik testleri.
 * main/dsp.c'yi OLDUĞU GİBİ, ESP32 olmadan bilgisayarda çalıştırır.
 *
 * Derleme ve çalıştırma (proje klasöründen):
 *   gcc -O2 -Imain tests/test_kabul.c main/dsp.c -lm -o tests/test_kabul && tests/test_kabul
 * Windows'ta esp-clang de olur:
 *   clang -O2 -Imain tests/test_kabul.c main/dsp.c -o tests/test_kabul.exe && tests\test_kabul.exe
 *
 * Çıkış kodu 0 = tüm kriterler geçti. Eşikleri gevşetmeden önce SPEC.md'yi değiştirin.
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "dsp.h"

#define FS      DSP_FS_IN          /* 16 kHz giriş */
#define BLK     64                 /* firmware ile aynı blok: 4 ms */
#define PI_F    3.14159265f

static int n_fail = 0, n_test = 0;
#define KONTROL(kosul, ...) do { n_test++; int ok_ = (kosul); \
    printf("%s  ", ok_ ? "GECTI " : "KALDI "); printf(__VA_ARGS__); printf("\n"); \
    if (!ok_) n_fail++; } while (0)

/* ---------- test sinyalleri ---------- */

static unsigned rng = 1u;
static float beyaz(void) { rng = rng * 1664525u + 1013904223u; return ((rng >> 9) / 4194304.0f) - 1.0f; }

/* Kalp benzeri sinyal: S1 (~50 Hz) ve S2 (~70 Hz) sönümlü patlamalar */
static float kalp(long n, float bpm, float A) {
    long per = (long)(FS * 60.0f / bpm), k = n % per;
    float t1 = k / (float)FS, t2 = (k - (long)(0.30f * FS)) / (float)FS, y = 0;
    if (t1 < 0.12f) y += sinf(2 * PI_F * 50 * t1) * expf(-t1 * 30);
    if (t2 >= 0 && t2 < 0.10f) y += 0.7f * sinf(2 * PI_F * 70 * t2) * expf(-t2 * 35);
    return A * y;
}

/* Ortam gürültüsü: motor benzeri (alçak frekans ağırlıklı renkli gürültü + 30 Hz harmonikleri) */
static float lp1 = 0, lp2 = 0;
static float motor(long n) {
    float w = beyaz();
    lp1 += 0.05f * (w - lp1); lp2 += 0.05f * (lp1 - lp2);
    float t = n / (float)FS, h = 0;
    for (int k = 1; k <= 6; k++) h += sinf(2 * PI_F * 30 * k * t + k) / k;
    return 3.0f * lp2 + 0.3f * h + 0.05f * w;
}

/* ---------- yardımcılar ---------- */

static void sade(dsp_state_t *s, dsp_mode_t m) {   /* doğrusal ölçüm için kapı/AGC kapalı */
    dsp_init(s, m);
    s->gate_enable = 0; s->agc_enable = 0; s->out_gain = 1.0f;
}

/* Kip filtresinin bir frekanstaki kazancı (dB); ANC kapalı, referans sessiz */
static float ton_kazanci(dsp_mode_t m, float f) {
    static dsp_state_t s; sade(&s, m); s.anc_enable = 0;
    float b[BLK], r[BLK] = {0}, o[BLK];
    double pin = 0, pout = 0; long n = 0;
    for (int blk = 0; blk < 2 * FS / BLK; blk++) {           /* 2 s */
        for (int i = 0; i < BLK; i++, n++) b[i] = 0.1f * sinf(2 * PI_F * f * n / FS);
        int k = dsp_process_block(&s, b, r, BLK, NULL, NULL, o);
        if (n > FS) {                                          /* ilk 1 s geçici rejim */
            for (int i = 0; i < BLK; i++) pin += b[i] * b[i];
            for (int i = 0; i < k; i++) pout += o[i] * o[i] * DSP_DECIM;
        }
    }
    return (float)(10 * log10(pout / pin));
}

/*
 * Gürültü senaryosu: vücut mik. = kalp + (gürültünün sızıntı yolundan geçmiş hali)
 *                    ortam mik. = gürültü
 * Aynı zincir yalnız kalp sesiyle de çalıştırılır (H); çıkışın H'den farkı artık gürültüdür.
 * Dönüş: kalp bandı SNR (dB); *korelasyon: çıkış ile H arasındaki benzerlik.
 */
static float senaryo(int anc, int algo, float *korelasyon) {
    static dsp_state_t s, h;
    sade(&s, DSP_MODE_KALP); sade(&h, DSP_MODE_KALP);
    s.anc_enable = anc; s.anc_algo = algo; h.anc_enable = anc; h.anc_algo = algo;
    rng = 1u; lp1 = lp2 = 0;
    static const float yol[6] = {0.0f, 0.55f, 0.25f, -0.15f, 0.08f, 0.03f};  /* kapsül sızıntı yolu */
    float hist[6] = {0};
    float b[BLK], r[BLK], hb[BLK], z[BLK] = {0}, o[BLK], ho[BLK];
    double ps = 0, pn = 0, sxy = 0, sxx = 0, syy = 0;
    long n = 0, T = 20L * FS, olc = 8L * FS;                   /* 20 s, ilk 8 s yakınsama */
    for (; n < T;) {
        for (int i = 0; i < BLK; i++, n++) {
            float g = 0.04f * motor(n);
            for (int j = 5; j > 0; j--) hist[j] = hist[j - 1];
            hist[0] = g;
            float sizan = 0; for (int j = 0; j < 6; j++) sizan += yol[j] * hist[j];
            float k = kalp(n, 72, 0.02f);
            b[i] = k + sizan; r[i] = g; hb[i] = k;
        }
        int m = dsp_process_block(&s, b, r, BLK, NULL, NULL, o);
        dsp_process_block(&h, hb, z, BLK, NULL, NULL, ho);
        if (n > olc) for (int i = 0; i < m; i++) {
            double e = o[i] - ho[i];
            ps += (double)ho[i] * ho[i]; pn += e * e;
            sxy += (double)o[i] * ho[i]; sxx += (double)o[i] * o[i]; syy += (double)ho[i] * ho[i];
        }
    }
    if (korelasyon) *korelasyon = (float)(sxy / sqrt(sxx * syy));
    return (float)(10 * log10(ps / pn));
}

int main(void) {
    printf("== US-2  Dinleme kipleri (bant geçiren) ==\n");
    float g;
    g = ton_kazanci(DSP_MODE_KALP, 100);    KONTROL(fabsf(g) <= 3, "KK-2.1 Kalp kipi 100 Hz geçer (±3 dB): %.1f dB", g);
    g = ton_kazanci(DSP_MODE_KALP, 600);    KONTROL(g <= -20,     "KK-2.2 Kalp kipi 600 Hz bastırılır (<= -20 dB): %.1f dB", g);
    g = ton_kazanci(DSP_MODE_AKCIGER, 400); KONTROL(fabsf(g) <= 3, "KK-2.3 Akciğer kipi 400 Hz geçer (±3 dB): %.1f dB", g);
    g = ton_kazanci(DSP_MODE_AKCIGER, 30);  KONTROL(g <= -20,     "KK-2.4 Akciğer kipi 30 Hz bastırılır (<= -20 dB): %.1f dB", g);

    printf("== US-1  Gürültüde net dinleme (ANC) ==\n");
    float kor_n, kor_r;
    float snr_kapali = senaryo(0, 0, NULL);
    float snr_nlms   = senaryo(1, 0, &kor_n);
    float snr_rls    = senaryo(1, 1, &kor_r);
    printf("        ANC kapalı SNR %.1f dB | NLMS %.1f dB | RLS %.1f dB\n", snr_kapali, snr_nlms, snr_rls);
    KONTROL(snr_nlms - snr_kapali >= 10, "KK-1.1 NLMS kalp bandı SNR iyileşmesi >= 10 dB: %+.1f dB", snr_nlms - snr_kapali);
    KONTROL(kor_n >= 0.90f,              "KK-1.2 NLMS çıkışı kalp sesini korur (korelasyon >= 0.90): %.3f", kor_n);
    KONTROL(snr_rls - snr_kapali >= 10,  "KK-1.3 RLS kalp bandı SNR iyileşmesi >= 10 dB: %+.1f dB", snr_rls - snr_kapali);

    /* KK-1.4: 60 s sessizlik (RLS wind-up / NLMS sıfıra bölme) -> NaN olmamalı */
    for (int algo = 0; algo <= 1; algo++) {
        static dsp_state_t s; dsp_init(&s, DSP_MODE_KALP); s.anc_algo = algo;
        float z[BLK] = {0}, o[BLK]; int bozuk = 0;
        for (long i = 0; i < 60L * FS / BLK; i++) {
            int k = dsp_process_block(&s, z, z, BLK, NULL, NULL, o);
            for (int j = 0; j < k; j++) if (!isfinite(o[j])) bozuk = 1;
        }
        KONTROL(!bozuk, "KK-1.4 %s 60 s sessizlikte kararlı (NaN/Inf yok)", algo ? "RLS " : "NLMS");
    }

    printf("== US-3  Kalp hızı ==\n");
    {
        static dsp_state_t s; dsp_init(&s, DSP_MODE_KALP);
        float b[BLK], r[BLK], o[BLK]; long n = 0; rng = 7u;
        for (; n < 15L * FS;) {
            for (int i = 0; i < BLK; i++, n++) { r[i] = 0.002f * beyaz(); b[i] = kalp(n, 72, 0.02f) + 0.5f * r[i]; }
            dsp_process_block(&s, b, r, BLK, NULL, NULL, o);
        }
        KONTROL(fabsf(s.bpm - 72) <= 3, "KK-3.1 72 BPM sinyalde BPM 72 ±3: %.1f (güven %.2f)", s.bpm, s.bpm_conf);
    }

    printf("\n%d test, %d kalan\n", n_test, n_fail);
    return n_fail ? 1 : 0;
}
