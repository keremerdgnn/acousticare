/*
 * dsp.h - Dijital Steteskop DSP çekirdeği (donanımdan bağımsız, saf C)
 *
 * Bu dosya hem ESP32-S3 üzerinde hem de bilgisayarda (gcc) derlenir.
 * Böylece aynı algoritma, cihaz bağlı değilken WAV kayıtları üzerinde
 * birebir test edilebilir (tools/dsp_host_test.c).
 *
 * İşleme hattı (her iki kanal için ön kısım aynıdır):
 *
 *   16 kHz PDM  ->  DC engelleyici  ->  Anti-alias LPF (4. derece, 1.6 kHz)
 *               ->  4'e seyreltme (4 kHz)
 *               ->  Mod bant geçiren (HPF 4. derece + LPF 4. derece)
 *               ->  NLMS ANC  (d = vücut, x = ortam)
 *               ->  Soft-Gate (sürekli aşağı yönlü genişletici)
 *               ->  Yavaş AGC  ->  Yumuşak limitleyici  ->  çıkış
 *
 *   Paralelde: Shannon enerji zarfı -> otokorelasyon -> BPM
 */
#ifndef STETESKOP_DSP_H
#define STETESKOP_DSP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DSP_FS_IN        16000            /* PDM çıkış örnekleme hızı           */
#define DSP_DECIM        4                /* seyreltme oranı                      */
#define DSP_FS           (DSP_FS_IN / DSP_DECIM)  /* işleme hızı: 4000 Hz       */
#define DSP_NLMS_MAX_L   128              /* 4 kHz'de 32 ms akustik yol           */
#define DSP_MAX_DELAY    32               /* nedensellik payı üst sınırı (8 ms)   */
#define DSP_RLS_MAX_L    32               /* RLS O(L^2): 4 kHz'de L=16 önerilir    */

/* BPM: zarf 4000/40 = 100 Hz'e indirilir, 6 s pencere */
#define DSP_ENV_DECIM    40
#define DSP_ENV_FS       (DSP_FS / DSP_ENV_DECIM)
#define DSP_BPM_WIN      (DSP_ENV_FS * 6)

typedef enum {
    DSP_MODE_KALP    = 0,   /* 20  - 200  Hz */
    DSP_MODE_AKCIGER = 1,   /* 100 - 1000 Hz */
    DSP_MODE_GENIS   = 2,   /* 20  - 1000 Hz */
    DSP_MODE_COUNT
} dsp_mode_t;

/* Direct-Form II Transposed biquad (float, ESP32-S3 FPU için uygun) */
typedef struct {
    float b0, b1, b2, a1, a2;
    float z1, z2;
} biquad_t;

typedef struct {
    /* ----- Ayarlanabilir parametreler (dsp_init sonrası değiştirilebilir) ----- */
    int   nlms_L;            /* filtre uzunluğu (<= DSP_NLMS_MAX_L)                */
    float nlms_mu;           /* hızlı filtrenin adım boyutu (siren vb. değişken gürültü) */
    float nlms_mu_slow;      /* yavaş filtrenin adım boyutu (motor/pembe, düşük artık)   */
    int   nlms_combo;        /* 1: iki filtrenin konveks kombinasyonu, 0: yalnız hızlı  */
    float nlms_beat_mu_scale;/* kalp vuruşu sırasında mu çarpanı (0 = dondur)       */
    int   anc_enable;
    int   d_delay;           /* birincil kanal gecikmesi, örnek (8 = 2 ms), <= DSP_MAX_DELAY */
    int   anc_algo;          /* 0 = NLMS (varsayılan), 1 = RLS (bkz. README)          */
    int   rls_L;             /* RLS filtre uzunluğu (<= DSP_RLS_MAX_L)               */
    float rls_lambda;        /* unutma faktörü, 0.999 = ~0.25 s hafıza @4 kHz         */
    float rls_delta;         /* P başlangıç değeri                                   */
    int   gate_enable;
    int   agc_enable;
    float gate_floor_db;     /* kapalı kapı zayıflatması, ör. -18 dB                 */
    float gate_ratio;        /* genişletici oranı (2 = eşik altında 1 dB -> 2 dB)    */
    float gate_thr_over_floor_db; /* eşik = gürültü tabanı + bu kadar dB            */
    float out_gain;          /* AGC kapalıyken sabit kazanç                          */
    float agc_target;        /* AGC hedef tepe seviyesi (tam ölçek = 1.0)            */
    float agc_max_gain;
    float agc_min_gain;

    /* ----- Durum ----- */
    dsp_mode_t mode;
    float dc_xb, dc_yb, dc_xo, dc_yo;     /* DC engelleyici durumları            */
    biquad_t aa_b[2], aa_o[2];            /* anti-alias, 16 kHz                   */
    int   decim_phase;
    biquad_t bp_b[4], bp_o[4];            /* mod bant geçiren, 4 kHz              */
    biquad_t bp_m[4];                     /* RLS'de ANC dB'yi bant içinde ölçmek için */

    float nlms_w[DSP_NLMS_MAX_L];         /* hızlı filtre                         */
    float nlms_w2[DSP_NLMS_MAX_L];        /* yavaş filtre                         */
    float combo_a;                        /* karışım parametresi, lambda=sigmoid(a)*/
    float combo_p;                        /* (y1-y2)^2 ortalaması                  */
    float combo_lambda;                   /* teşhis: 1 = hızlı, 0 = yavaş          */
    float rls_w[DSP_RLS_MAX_L];
    float rls_P[DSP_RLS_MAX_L][DSP_RLS_MAX_L];
    uint32_t rls_resets;                  /* teşhis: sayısal sıfırlama sayısı       */
    float nlms_x[2 * DSP_NLMS_MAX_L];     /* çift uzunluklu dairesel tampon       */
    float d_line[DSP_MAX_DELAY + 1];      /* birincil kanal gecikme hattı          */
    int   d_idx;
    int   nlms_idx;
    float nlms_energy;
    int   nlms_energy_recalc;

    float env_fast;          /* hızlı zarf (kapı için)                              */
    float noise_floor;       /* gürültü tabanı takipçisi                            */
    float gate_gain;         /* yumuşatılmış kapı kazancı (0..1)                    */
    int   beat_active;

    float agc_peak;
    float agc_gain;

    /* BPM */
    float shannon_acc;
    int   shannon_cnt;
    float env_buf[DSP_BPM_WIN];
    int   env_idx;
    int   env_filled;
    float env_lp;
    int   bpm_counter;
    float bpm;               /* son tahmin, 0 = geçersiz                            */
    float bpm_conf;          /* 0..1 periyodiklik güveni                             */

    /* teşhis */
    uint32_t in_clip_count;
    float    p_d, p_e;       /* ANC öncesi/sonrası güç (yavaş ortalama)             */
} dsp_state_t;

/* Varsayılanları yükler ve filtreleri hesaplar */
void dsp_init(dsp_state_t *s, dsp_mode_t mode);
/* Mod değiştirir (bant geçiren katsayıları yeniden hesaplanır, NLMS sıfırlanır) */
void dsp_set_mode(dsp_state_t *s, dsp_mode_t mode);
void dsp_reset_nlms(dsp_state_t *s);

/*
 * 16 kHz giriş örneklerini (normalize, ±1.0) işler.
 * Her DSP_DECIM girişte bir çıkış üretilir; çıkış dizilerine yazılan
 * örnek sayısı döndürülür. out_* NULL olabilir.
 *   out_body : seyreltilmiş geniş bant vücut sinyali  (teşhis/kayıt)
 *   out_ref  : seyreltilmiş geniş bant ortam sinyali  (teşhis/kayıt)
 *   out_clean: son işlenmiş sinyal (kulaklık / uygulama)
 */
int dsp_process_block(dsp_state_t *s,
                      const float *body_in, const float *ref_in, int n_in,
                      float *out_body, float *out_ref, float *out_clean);

/* ANC'nin şu an sağladığı bastırma (dB, pozitif = iyi) */
float dsp_anc_reduction_db(const dsp_state_t *s);

#ifdef __cplusplus
}
#endif
#endif
