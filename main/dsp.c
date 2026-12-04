/*
 * dsp.c - Dijital Steteskop DSP çekirdeği (bkz. dsp.h)
 */
#include "dsp.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ------------------------------------------------------------------ */
/* Yardımcılar                                                          */
/* ------------------------------------------------------------------ */

/* Zaman sabitinden (saniye) tek kutuplu yumuşatma katsayısı */
static float tau_coef(float tau_s, float fs)
{
    return 1.0f - expf(-1.0f / (tau_s * fs));
}

static float db2lin(float db) { return powf(10.0f, db / 20.0f); }

static inline float biquad_run(biquad_t *b, float x)
{
    float y = b->b0 * x + b->z1;
    b->z1 = b->b1 * x - b->a1 * y + b->z2;
    b->z2 = b->b2 * x - b->a2 * y;
    return y;
}

/* RBJ Audio-EQ-Cookbook alçak / yüksek geçiren tasarımı */
static void biquad_design(biquad_t *b, int highpass, float fc, float q, float fs)
{
    float w0 = 2.0f * (float)M_PI * fc / fs;
    float cw = cosf(w0), sw = sinf(w0);
    float alpha = sw / (2.0f * q);
    float a0 = 1.0f + alpha;
    float b0, b1, b2;
    if (highpass) {
        b0 = (1.0f + cw) / 2.0f; b1 = -(1.0f + cw); b2 = (1.0f + cw) / 2.0f;
    } else {
        b0 = (1.0f - cw) / 2.0f; b1 = 1.0f - cw;    b2 = (1.0f - cw) / 2.0f;
    }
    b->b0 = b0 / a0; b->b1 = b1 / a0; b->b2 = b2 / a0;
    b->a1 = (-2.0f * cw) / a0;
    b->a2 = (1.0f - alpha) / a0;
    b->z1 = b->z2 = 0.0f;
}

/* 4. derece Butterworth = Q'ları 0.5412 ve 1.3066 olan iki bölüm */
static const float BW4_Q[2] = { 0.54119610f, 1.30656296f };

static void mode_band(dsp_mode_t m, float *f_lo, float *f_hi)
{
    switch (m) {
    case DSP_MODE_KALP:    *f_lo = 20.0f;  *f_hi = 200.0f;  break;
    case DSP_MODE_AKCIGER: *f_lo = 100.0f; *f_hi = 1000.0f; break;
    default:               *f_lo = 20.0f;  *f_hi = 1000.0f; break;
    }
}

/* ------------------------------------------------------------------ */
/* Sabit zaman katsayıları (4 kHz için init'te hesaplanır)              */
/* ------------------------------------------------------------------ */
static float K_ENV_ATT, K_ENV_REL;      /* kapı zarfı                         */
static float K_NF_DOWN, K_NF_UP;        /* gürültü tabanı                     */
static float K_GATE_ATT, K_GATE_REL;    /* kapı kazancı yumuşatma             */
static float K_AGC_PEAK_REL, K_AGC_GAIN;/* AGC                                */
static float K_POW;                     /* güç ölçümü                          */
static float K_ENV_LP;                  /* BPM zarf alçak geçiren (100 Hz)    */


void dsp_reset_nlms(dsp_state_t *s)
{
    memset(s->nlms_w, 0, sizeof(s->nlms_w));
    memset(s->nlms_w2, 0, sizeof(s->nlms_w2));
    s->combo_a = 0.0f; s->combo_p = 1e-6f; s->combo_lambda = 0.5f;
    memset(s->rls_w, 0, sizeof(s->rls_w));
    memset(s->rls_P, 0, sizeof(s->rls_P));
    for (int i = 0; i < DSP_RLS_MAX_L; i++) s->rls_P[i][i] = s->rls_delta;
    memset(s->nlms_x, 0, sizeof(s->nlms_x));
    memset(s->d_line, 0, sizeof(s->d_line));
    s->d_idx = 0;
    s->nlms_idx = 0;
    s->nlms_energy = 0.0f;
    s->nlms_energy_recalc = 0;
}

void dsp_set_mode(dsp_state_t *s, dsp_mode_t mode)
{
    float lo, hi;
    if (mode >= DSP_MODE_COUNT) mode = DSP_MODE_GENIS;
    s->mode = mode;
    mode_band(mode, &lo, &hi);
    for (int i = 0; i < 2; i++) {
        biquad_design(&s->bp_b[i],     1, lo, BW4_Q[i], DSP_FS);
        biquad_design(&s->bp_b[i + 2], 0, hi, BW4_Q[i], DSP_FS);
        biquad_design(&s->bp_o[i],     1, lo, BW4_Q[i], DSP_FS);
        biquad_design(&s->bp_o[i + 2], 0, hi, BW4_Q[i], DSP_FS);
        biquad_design(&s->bp_m[i],     1, lo, BW4_Q[i], DSP_FS);
        biquad_design(&s->bp_m[i + 2], 0, hi, BW4_Q[i], DSP_FS);
    }
    dsp_reset_nlms(s);   /* farklı bantta eski katsayılar yanlış olur */
}

void dsp_init(dsp_state_t *s, dsp_mode_t mode)
{
    memset(s, 0, sizeof(*s));

    /* --- Varsayılan parametreler (kayıtlar üzerinde ayarlandı, README) --- */
    s->nlms_L              = 32;     /* 4 kHz'de 8 ms                          */
    s->nlms_mu             = 0.02f;   /* kayıt+sentetik testte en dengeli (README) */
    s->nlms_mu_slow        = 0.01f;
    s->nlms_combo          = 0;       /* deneysel; kalp sesini de silmeye meyilli */
    s->nlms_beat_mu_scale  = 0.1f;   /* vuruş sırasında öğrenmeyi yavaşlat      */
    s->anc_enable          = 1;
    s->d_delay             = 8;       /* 2 ms: gerçek kayıtlarda +1 dB (README)     */
    s->anc_algo            = 0;       /* 0 NLMS (gerçek kayıtta kanıtlı), 1 RLS: 'm' tuşu */
    s->rls_L               = 24;      /* 4 kHz'de 6 ms (d_delay=8 ile birlikte)     */
    s->rls_lambda          = 0.999f;
    s->rls_delta           = 100.0f;
    s->gate_enable         = 1;
    s->agc_enable          = 1;
    s->gate_floor_db       = -18.0f; /* tamamen susturma: üfürümleri yok etmez   */
    s->gate_ratio          = 2.0f;
    s->gate_thr_over_floor_db = 6.0f;
    s->out_gain            = 8.0f;
    s->agc_target          = 0.5f;
    s->agc_max_gain        = 250.0f;  /* 48 dB: MEMS mikrofonda kalp sesi çok zayıf (-68 dBFS) */
    s->agc_min_gain        = 1.0f;

    /* Anti-alias: 16 kHz'de 1.6 kHz 4. derece Butterworth */
    for (int i = 0; i < 2; i++) {
        biquad_design(&s->aa_b[i], 0, 1600.0f, BW4_Q[i], DSP_FS_IN);
        biquad_design(&s->aa_o[i], 0, 1600.0f, BW4_Q[i], DSP_FS_IN);
    }

    K_ENV_ATT      = tau_coef(0.002f, DSP_FS);
    K_ENV_REL      = tau_coef(0.030f, DSP_FS);
    K_NF_DOWN      = tau_coef(0.100f, DSP_FS);
    K_NF_UP        = tau_coef(3.000f, DSP_FS);
    K_GATE_ATT     = tau_coef(0.001f, DSP_FS);
    K_GATE_REL     = tau_coef(0.060f, DSP_FS);
    K_AGC_PEAK_REL = tau_coef(3.000f, DSP_FS);
    K_AGC_GAIN     = tau_coef(0.500f, DSP_FS);
    K_POW          = tau_coef(1.000f, DSP_FS);
    K_ENV_LP       = tau_coef(0.020f, DSP_ENV_FS);

    s->noise_floor = 1e-4f;
    s->gate_gain   = 1.0f;
    s->agc_peak    = 0.01f;
    s->agc_gain    = s->out_gain;

    dsp_set_mode(s, mode);
}

float dsp_anc_reduction_db(const dsp_state_t *s)
{
    if (s->p_e <= 1e-20f || s->p_d <= 1e-20f) return 0.0f;
    return 10.0f * log10f(s->p_d / s->p_e);
}


/* ------------------------------------------------------------------ */
/* RLS: üstel ağırlıklı en küçük kareler. P simetrik tutulur (yalnız    */
/* üst üçgen hesaplanıp aynalanır), 1/lambda önceden hesaplanır (bölme  */
/* yok), vuruş sırasında güncelleme tamamen dondurulur, sayısal bozulma */
/* (NaN, negatif payda, aşırı büyüme) görülürse P sıfırlanır.           */
/* ------------------------------------------------------------------ */
static void rls_reset(dsp_state_t *s)
{
    memset(s->rls_w, 0, sizeof(s->rls_w));
    memset(s->rls_P, 0, sizeof(s->rls_P));
    for (int i = 0; i < DSP_RLS_MAX_L; i++) s->rls_P[i][i] = s->rls_delta;
    s->rls_resets++;
}

static float rls_step(dsp_state_t *s, float d, const float *xv)
{
    /* pencere NLMS dairesel tamponundan gelir: rls_L <= nlms_L olmalı */
    const int L = s->rls_L < s->nlms_L ? s->rls_L : s->nlms_L;
    float *w = s->rls_w;
    float y = 0.0f;
    for (int k = 0; k < L; k++) y += w[k] * xv[k];
    float e = d - y;
    if (!s->anc_enable) return d;
    /* vuruş sırasında veya referans neredeyse sessizken (< -80 dBFS RMS) öğrenme yok:
       uyarım olmadan P matrisi sınırsız büyür (RLS wind-up) */
    if (s->beat_active || s->nlms_energy < (float)s->nlms_L * 1e-8f) return e;

    float Px[DSP_RLS_MAX_L];
    float xPx = 0.0f;
    for (int i = 0; i < L; i++) {
        const float *Pi = s->rls_P[i];
        float acc = 0.0f;
        for (int j = 0; j < L; j++) acc += Pi[j] * xv[j];
        Px[i] = acc;
        xPx += xv[i] * acc;
    }
    float den = s->rls_lambda + xPx;
    if (!(den > 0.0f) || !isfinite(den)) { rls_reset(s); return e; }
    float inv_den = 1.0f / den;
    float inv_lam = 1.0f / s->rls_lambda;
    for (int i = 0; i < L; i++) w[i] += Px[i] * inv_den * e;
    float tr = 0.0f;
    for (int i = 0; i < L; i++) {
        float ki = Px[i] * inv_den;
        for (int j = i; j < L; j++) {
            float v = (s->rls_P[i][j] - ki * Px[j]) * inv_lam;
            s->rls_P[i][j] = v;
            s->rls_P[j][i] = v;
        }
        tr += s->rls_P[i][i];
    }
    /* sessizlikte P sınırsız büyüyebilir (wind-up); float32 hassasiyeti için sınırla */
    if (!isfinite(tr) || tr > 1e12f || s->rls_P[0][0] < 0.0f) rls_reset(s);
    return e;
}

/* ------------------------------------------------------------------ */
/* NLMS: çift uzunluklu dairesel tampon -> kaydırma yok, O(L)           */
/* ------------------------------------------------------------------ */
static float nlms_step(dsp_state_t *s, float d, float x)
{
    const int L = s->nlms_L;

    /* birincil kanalı d_delay örnek geciktir: referans mikrofon gürültüyü
       vücut mikrofonundan biraz SONRA duysa bile filtre nedensel kalır */
    {
        int D = s->d_delay < 0 ? 0 : (s->d_delay > DSP_MAX_DELAY ? DSP_MAX_DELAY : s->d_delay);
        s->d_line[s->d_idx] = d;
        int r = s->d_idx - D; if (r < 0) r += DSP_MAX_DELAY + 1;
        d = s->d_line[r];
        if (++s->d_idx > DSP_MAX_DELAY) s->d_idx = 0;
    }

    int idx = s->nlms_idx - 1;
    if (idx < 0) idx += L;
    float old = s->nlms_x[idx];           /* L örnek önceki değer, pencereden çıkıyor */
    s->nlms_x[idx]     = x;
    s->nlms_x[idx + L] = x;
    s->nlms_idx = idx;
    s->nlms_energy += x * x - old * old;

    const float *xv = &s->nlms_x[idx];    /* xv[0] = en yeni, xv[L-1] = en eski */
    float *w = s->nlms_w;

    if (s->anc_algo == 1) {
        float e = rls_step(s, d, xv);
        if (!isfinite(e)) { dsp_reset_nlms(s); return d; }
        return e;
    }

    if (++s->nlms_energy_recalc >= 1024) { /* float kayma birikimini temizle */
        float en = 0.0f;
        for (int k = 0; k < L; k++) en += xv[k] * xv[k];
        s->nlms_energy = en;
        s->nlms_energy_recalc = 0;
    }
    if (s->nlms_energy < 0.0f) s->nlms_energy = 0.0f;

    float *w2 = s->nlms_w2;
    float y1 = 0.0f, y2 = 0.0f;
    for (int k = 0; k < L; k++) { y1 += w[k] * xv[k]; y2 += w2[k] * xv[k]; }
    float e1 = d - y1, e2 = d - y2;

    if (!s->anc_enable) return d;

    /* konveks kombinasyon: y = lam*y1 + (1-lam)*y2, lam = sigmoid(a) */
    float e;
    if (s->nlms_combo) {
        float lam = 1.0f / (1.0f + expf(-s->combo_a));
        float y = lam * y1 + (1.0f - lam) * y2;
        e = d - y;
        float dy = y1 - y2;
        s->combo_p += (dy * dy - s->combo_p) * 0.01f;
        if (!s->beat_active) {
            s->combo_a += 0.5f * e * dy * lam * (1.0f - lam) / (s->combo_p + 1e-9f);
            if (s->combo_a > 4.0f) s->combo_a = 4.0f;
            if (s->combo_a < -4.0f) s->combo_a = -4.0f;
        }
        s->combo_lambda = lam;
    } else {
        e = e1;
    }

    float sc = s->beat_active ? s->nlms_beat_mu_scale : 1.0f;
    const float eps = (float)L * 1e-7f;   /* ~ -70 dBFS altı sessizlikte patlamayı önler */
    float inv = 1.0f / (s->nlms_energy + eps);
    float g1 = s->nlms_mu * sc * e1 * inv;
    float g2 = s->nlms_mu_slow * sc * e2 * inv;
    const float leak = 0.99999f;
    if (s->nlms_combo) {
        for (int k = 0; k < L; k++) {
            w[k]  = leak * w[k]  + g1 * xv[k];
            w2[k] = leak * w2[k] + g2 * xv[k];
        }
    } else {
        for (int k = 0; k < L; k++) w[k] = leak * w[k] + g1 * xv[k];
    }

    if (!isfinite(e)) { dsp_reset_nlms(s); return d; }
    return e;
}

/* ------------------------------------------------------------------ */
/* Soft-Gate: sürekli aşağı yönlü genişletici                           */
/*   eşik üstü: kazanç 1                                               */
/*   eşik altı: kazanç = (zarf/eşik)^(oran-1), alt sınır gate_floor     */
/*   kazanç hızlı açılır (1 ms), yavaş kapanır (60 ms) -> kırpılma yok  */
/* ------------------------------------------------------------------ */
static float soft_gate(dsp_state_t *s, float e)
{
    float a = fabsf(e);
    s->env_fast += (a - s->env_fast) * (a > s->env_fast ? K_ENV_ATT : K_ENV_REL);

    /* gürültü tabanı: aşağı hızlı, yukarı çok yavaş (minimum takibi) */
    s->noise_floor += (s->env_fast - s->noise_floor) *
                      (s->env_fast < s->noise_floor ? K_NF_DOWN : K_NF_UP);
    if (s->noise_floor < 1e-6f) s->noise_floor = 1e-6f;

    float thr = s->noise_floor * db2lin(s->gate_thr_over_floor_db);
    s->beat_active = s->env_fast > thr * 1.41f;

    if (!s->gate_enable) { s->gate_gain = 1.0f; return e; }

    float gmin = db2lin(s->gate_floor_db);
    float target = 1.0f;
    if (s->env_fast < thr) {
        float r = s->env_fast / thr;
        target = (s->gate_ratio == 2.0f) ? r : powf(r, s->gate_ratio - 1.0f);
        if (target < gmin) target = gmin;
    }
    s->gate_gain += (target - s->gate_gain) *
                    (target > s->gate_gain ? K_GATE_ATT : K_GATE_REL);
    return e * s->gate_gain;
}

/* Yumuşak limitleyici: 0.8'e kadar doğrusal, üstü tanh ile 1.0'a yaklaşır */
static float soft_limit(float x)
{
    float ax = fabsf(x);
    if (ax <= 0.8f) return x;
    float y = 0.8f + 0.2f * tanhf((ax - 0.8f) / 0.2f);
    return x < 0 ? -y : y;
}

static float agc(dsp_state_t *s, float x)
{
    if (!s->agc_enable) return x * s->out_gain;
    float a = fabsf(x);
    if (a > s->agc_peak) s->agc_peak = a;
    else s->agc_peak += (a - s->agc_peak) * K_AGC_PEAK_REL;
    if (s->agc_peak < 1e-6f) s->agc_peak = 1e-6f;
    float want = s->agc_target / s->agc_peak;
    if (want > s->agc_max_gain) want = s->agc_max_gain;
    if (want < s->agc_min_gain) want = s->agc_min_gain;
    /* kazanç düşüşü hızlı (patlamayı önle), artışı yavaş */
    float k = want < s->agc_gain ? K_AGC_GAIN * 20.0f : K_AGC_GAIN;
    if (k > 1.0f) k = 1.0f;
    s->agc_gain += (want - s->agc_gain) * k;
    return x * s->agc_gain;
}

/* ------------------------------------------------------------------ */
/* BPM: log-enerji zarfı (100 Hz) üzerinde normalize otokorelasyon      */
/* ------------------------------------------------------------------ */
static void bpm_update(dsp_state_t *s)
{
    const int N = DSP_BPM_WIN;
    static float tmp[DSP_BPM_WIN];
    float mean = 0.0f;
    for (int i = 0; i < N; i++) {
        tmp[i] = s->env_buf[(s->env_idx + i) % N];
        mean += tmp[i];
    }
    mean /= N;
    for (int i = 0; i < N; i++) tmp[i] -= mean;

    float r0 = 0.0f;
    for (int i = 0; i < N; i++) r0 += tmp[i] * tmp[i];
    if (r0 <= 1e-12f) { s->bpm = 0; s->bpm_conf = 0; return; }

    const int kmin = (int)(DSP_ENV_FS * 60.0f / 180.0f);  /* 180 BPM */
    const int kmax = (int)(DSP_ENV_FS * 60.0f / 40.0f);   /*  40 BPM */
    float r[DSP_ENV_FS * 2];
    int best = -1; float bestv = -1.0f;
    for (int k = kmin - 1; k <= kmax + 1; k++) {
        float acc = 0.0f;
        for (int i = 0; i + k < N; i++) acc += tmp[i] * tmp[i + k];
        acc /= r0 * (float)(N - k) / (float)N;   /* yanlılık düzeltmesi */
        r[k] = acc;
    }
    for (int k = kmin; k <= kmax; k++) {
        if (r[k] > r[k - 1] && r[k] >= r[k + 1] && r[k] > bestv) { bestv = r[k]; best = k; }
    }
    if (best < 0 || bestv < 0.25f) { s->bpm_conf = bestv > 0 ? bestv : 0; s->bpm = 0; return; }

    /* parabolik ara değerleme */
    float ym = r[best - 1], y0 = r[best], yp = r[best + 1];
    float den = ym - 2 * y0 + yp;
    float delta = (fabsf(den) > 1e-9f) ? 0.5f * (ym - yp) / den : 0.0f;
    float period = (best + delta) / (float)DSP_ENV_FS;
    float nb = 60.0f / period;

    if (s->bpm > 0 && fabsf(nb - s->bpm) < 0.15f * s->bpm) s->bpm = 0.6f * s->bpm + 0.4f * nb;
    else s->bpm = nb;
    s->bpm_conf = bestv > 1.0f ? 1.0f : bestv;
}

static void bpm_feed(dsp_state_t *s, float e)
{
    s->shannon_acc += e * e;
    if (++s->shannon_cnt < DSP_ENV_DECIM) return;
    float en = 10.0f * log10f(s->shannon_acc / DSP_ENV_DECIM + 1e-12f);
    s->shannon_acc = 0; s->shannon_cnt = 0;
    s->env_lp += (en - s->env_lp) * K_ENV_LP;
    s->env_buf[s->env_idx] = s->env_lp;
    s->env_idx = (s->env_idx + 1) % DSP_BPM_WIN;
    if (s->env_filled < DSP_BPM_WIN) s->env_filled++;
    if (++s->bpm_counter >= DSP_ENV_FS) {       /* saniyede bir */
        s->bpm_counter = 0;
        if (s->env_filled >= DSP_BPM_WIN) bpm_update(s);
    }
}

/* ------------------------------------------------------------------ */
/* Ana blok işleyici                                                    */
/* ------------------------------------------------------------------ */
int dsp_process_block(dsp_state_t *s,
                      const float *body_in, const float *ref_in, int n_in,
                      float *out_body, float *out_ref, float *out_clean)
{
    const float R = 0.995f;   /* DC engelleyici, 16 kHz'de ~13 Hz */
    int n_out = 0;

    for (int i = 0; i < n_in; i++) {
        float xb = body_in[i], xo = ref_in[i];
        if (fabsf(xb) > 0.999f || fabsf(xo) > 0.999f) s->in_clip_count++;

        float yb = xb - s->dc_xb + R * s->dc_yb; s->dc_xb = xb; s->dc_yb = yb;
        float yo = xo - s->dc_xo + R * s->dc_yo; s->dc_xo = xo; s->dc_yo = yo;

        yb = biquad_run(&s->aa_b[1], biquad_run(&s->aa_b[0], yb));
        yo = biquad_run(&s->aa_o[1], biquad_run(&s->aa_o[0], yo));

        if (++s->decim_phase < DSP_DECIM) continue;
        s->decim_phase = 0;

        /* ---- 4 kHz alanı ---- */
        float e, pd_in, pe_in;
        if (s->anc_algo == 1) {
            /* RLS GENİŞ BANTTA adapte olur, mod filtresi SONRA uygulanır.
               Dar bantta (ör. 20-200 Hz @4 kHz) giriş otokorelasyon matrisi çok kötü
               koşullu olur ve float32 RLS bozulur (test: 22.7 dB -> 4.4 dB).
               Geniş bantta float32 = float64 sonucu verir. */
            float ew = nlms_step(s, yb, yo);
            e = ew;
            for (int k = 0; k < 4; k++) e = biquad_run(&s->bp_b[k], e);
            pd_in = yb;
            for (int k = 0; k < 4; k++) pd_in = biquad_run(&s->bp_m[k], pd_in);
            pe_in = e;                     /* her iki algoritmada da ANC dB bant içinde */
            (void)ew;
        } else {
            float db = yb, dr = yo;
            for (int k = 0; k < 4; k++) {
                db = biquad_run(&s->bp_b[k], db);
                dr = biquad_run(&s->bp_o[k], dr);
            }
            e = nlms_step(s, db, dr);
            pd_in = db; pe_in = e;
        }

        s->p_d += (pd_in * pd_in - s->p_d) * K_POW;
        s->p_e += (pe_in * pe_in - s->p_e) * K_POW;

        bpm_feed(s, e);

        float g = soft_gate(s, e);
        float o = soft_limit(agc(s, g));

        if (out_body)  out_body[n_out]  = yb;
        if (out_ref)   out_ref[n_out]   = yo;
        if (out_clean) out_clean[n_out] = o;
        n_out++;
    }
    return n_out;
}
