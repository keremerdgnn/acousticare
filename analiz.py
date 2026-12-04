"""
analiz.py - Kayıtların çevrimdışı analizi ve parametre ayarı (cihaz bağlı olmadan)

İçinde firmware'deki dsp.c'nin Python ikizi vardır: aynı kayıt üzerinde mod, mu, L,
kapı ayarlarını değiştirip sonucu dinleyebilir / ölçebilirsiniz. Bulduğunuz en iyi
değerleri dsp.c -> dsp_init() içine yazın.

Kullanım:
  python analiz.py                       # SESLER/ içindeki en son kayıt
  python analiz.py SESLER/2026-12-01_10-00-00   # belirli kayıt (dosya ön eki)
  python analiz.py --mod 2                # akciğer modu (varsayılan algoritma NLMS)
  python analiz.py --algo rls             # RLS ile dene
  python analiz.py --mu 0.03 --L 64      # NLMS ayarları
  python analiz.py --tara                # NLMS mu x L ızgarası + RLS karşılaştırması
  python analiz.py --anc-kapali          # ANC'siz dinlemek için

Hem yeni (v2, 4 kHz) hem eski (16 kHz, x20 kazançlı) kayıtları okur.
Çıktılar: <onek>_ANALIZ.png ve <onek>_ANALIZ_cikis.wav
"""
import argparse, glob, json, os, sys
import numpy as np
import scipy.io.wavfile as wav
import scipy.signal as sg

FS_IN, DECIM = 16000, 4
FS = FS_IN // DECIM
BW4_Q = (0.54119610, 1.30656296)
MOD_BANT = {1: (20, 200), 2: (100, 1000), 3: (20, 1000)}
MOD_AD = {1: "Kalp", 2: "Akciğer", 3: "Geniş"}


# ---------------------------------------------------------------- filtreler (dsp.c ile aynı)
def biquad(highpass, fc, q, fs):
    w0 = 2 * np.pi * fc / fs
    cw, sw = np.cos(w0), np.sin(w0)
    al = sw / (2 * q); a0 = 1 + al
    if highpass:
        b = [(1 + cw) / 2, -(1 + cw), (1 + cw) / 2]
    else:
        b = [(1 - cw) / 2, 1 - cw, (1 - cw) / 2]
    return np.array([b[0] / a0, b[1] / a0, b[2] / a0, 1.0, -2 * cw / a0, (1 - al) / a0])


def bw4(highpass, fc, fs):
    return np.vstack([biquad(highpass, fc, q, fs) for q in BW4_Q])


def tau(t, fs=FS):
    return 1 - np.exp(-1 / (t * fs))


# ---------------------------------------------------------------- kayıt okuma
def kayit_bul(onek):
    if onek is None:
        d = sorted(glob.glob(os.path.join("SESLER", "*_1_vucut_sesi.wav")), key=os.path.getmtime)
        if not d:
            sys.exit("SESLER/ içinde kayıt yok.")
        onek = d[-1].replace("_1_vucut_sesi.wav", "")
    return onek


def kayit_oku(onek):
    rb, b = wav.read(onek + "_1_vucut_sesi.wav")
    rr, r = wav.read(onek + "_2_dis_ortam_sesi.wav")
    n = min(len(b), len(r))
    b, r = b[:n].astype(float), r[:n].astype(float)
    meta = {}
    if os.path.exists(onek + "_bilgi.json"):
        meta = json.load(open(onek + "_bilgi.json", encoding="utf-8"))
    kirp = float(np.mean((np.abs(b) >= 32700) | (np.abs(r) >= 32700)) * 100)
    if rb == FS:                       # v2: cihazda zaten DC + AA + seyreltme yapıldı
        g = meta.get("raw_tx_gain", 16.0)
        return b / 32767 / g, r / 32767 / g, meta, kirp, "v2"
    # eski format: 16 kHz, DC engelli, x20 -> ham ölçeğe dön, AA + seyreltme (dsp.c gibi)
    if rb != FS_IN:                    # 8 kHz vb. eski kayıtlar -> 16 kHz'e çevir
        b = sg.resample_poly(b, FS_IN, rb); r = sg.resample_poly(r, FS_IN, rb)
    b, r = b / 20 / 32768, r / 20 / 32768
    aa = bw4(False, 1600, FS_IN)
    b = sg.sosfilt(aa, b)[DECIM - 1::DECIM]
    r = sg.sosfilt(aa, r)[DECIM - 1::DECIM]
    return b, r, meta, kirp, f"eski ({rb} Hz)"


# ---------------------------------------------------------------- DSP ikizi
def dsp_ikiz(b, r, mod=1, mu=0.02, L=32, beat_mu=0.1, anc=True, kapi=True, agc=True,
             kapi_taban_db=-18, kapi_oran=2.0, esik_db=6.0, D=8, algo=1, rls_L=24, lam=0.999,
             delta=100.0):
    """algo=1: RLS (geniş bantta adapte, sonra mod filtresi) - firmware varsayılanı
       algo=0: NLMS (mod filtresinden sonra adapte)"""
    lo, hi = MOD_BANT[mod]
    sos = np.vstack([bw4(True, lo, FS), bw4(False, hi, FS)])
    if algo == 1:
        db, dr = np.asarray(b, float), np.asarray(r, float)
    else:
        db = sg.sosfilt(sos, b)
        dr = sg.sosfilt(sos, r)
    n = len(db)
    d_gec = np.concatenate([np.zeros(D), db[:n - D]])
    bq = sos.copy(); zs = np.zeros((4, 2))
    Lr = min(rls_L, L); wr = np.zeros(Lr); P = np.eye(Lr) * delta
    d_bp = sg.sosfilt(sos, d_gec) if algo == 1 else d_gec

    K_EA, K_ER, K_ND, K_NU = tau(.002), tau(.030), tau(.100), tau(3.0)
    K_GA, K_GR, K_AP, K_AG, K_P = tau(.001), tau(.060), tau(3.0), tau(.5), tau(1.0)
    gmin = 10 ** (kapi_taban_db / 20); thr_k = 10 ** (esik_db / 20)

    w = np.zeros(L); xb = np.zeros(L)
    e_out = np.zeros(n); out = np.zeros(n); kap = np.zeros(n); beat = np.zeros(n, bool)
    env = 0.0; nf = 1e-4; gg = 1.0; bact = False; peak = 0.01; ag = 8.0
    eps = L * 1e-7
    for i in range(n):
        xb[1:] = xb[:-1]; xb[0] = dr[i]
        if algo == 1:
            xv = xb[:Lr]
            e = d_gec[i] - wr @ xv
            if not anc:
                e = d_gec[i]
            elif not bact and xb @ xb >= L * 1e-8:
                Px = P @ xv; den = lam + xv @ Px
                if not (den > 0) or not np.isfinite(den):
                    wr[:] = 0; P = np.eye(Lr) * delta
                else:
                    wr += Px / den * e
                    P = (P - np.outer(Px / den, Px)) / lam; P = 0.5 * (P + P.T)
                    tr = np.trace(P)
                    if not np.isfinite(tr) or tr > 1e12 or P[0, 0] < 0:
                        wr[:] = 0; P = np.eye(Lr) * delta
            for k in range(4):                     # mod filtresi (DF2T, örnek örnek)
                b0, b1, b2, _, a1, a2 = bq[k]
                y = b0 * e + zs[k, 0]
                zs[k, 0] = b1 * e - a1 * y + zs[k, 1]
                zs[k, 1] = b2 * e - a2 * y
                e = y
        else:
            e = d_gec[i] - w @ xb
            if anc:
                m = mu * (beat_mu if bact else 1.0)
                w = 0.99999 * w + (m * e / (xb @ xb + eps)) * xb
            else:
                e = d_gec[i]
        e_out[i] = e
        a = abs(e)
        env += (a - env) * (K_EA if a > env else K_ER)
        nf += (env - nf) * (K_ND if env < nf else K_NU); nf = max(nf, 1e-6)
        thr = nf * thr_k
        bact = env > thr * 1.41; beat[i] = bact
        if kapi:
            tgt = 1.0
            if env < thr:
                tgt = max(gmin, (env / thr) ** (kapi_oran - 1))
            gg += (tgt - gg) * (K_GA if tgt > gg else K_GR)
        else:
            gg = 1.0
        kap[i] = gg
        y = e * gg
        if agc:
            ay = abs(y)
            peak = ay if ay > peak else peak + (ay - peak) * K_AP
            want = min(250.0, max(1.0, 0.5 / max(peak, 1e-6)))
            k = min(1.0, K_AG * 20) if want < ag else K_AG
            ag += (want - ag) * k
            y *= ag
        else:
            y *= 8.0
        ay = abs(y)
        if ay > 0.8:
            y = np.sign(y) * (0.8 + 0.2 * np.tanh((ay - 0.8) / 0.2))
        out[i] = y
    return dict(d=d_bp, ref=sg.sosfilt(sos, dr) if algo == 1 else dr, e=e_out, out=out, kapi=kap, beat=beat)


def bpm_tahmin(e):
    """dsp.c ile aynı yöntem: 10 ms log-enerji zarfı, 6 s otokorelasyon."""
    m = len(e) // 40
    en = 10 * np.log10(np.mean(e[:m * 40].reshape(m, 40) ** 2, axis=1) + 1e-12)
    en = sg.lfilter([tau(0.02, 100)], [1, -(1 - tau(0.02, 100))], en, zi=[en[0] * (1 - tau(0.02, 100))])[0]
    sonuc = []
    for s in range(600, m + 1, 100):
        x = en[s - 600:s] - en[s - 600:s].mean()
        r0 = x @ x
        if r0 <= 0:
            continue
        lag = np.arange(33, 151)
        r = np.array([(x[:-k] @ x[k:]) / (r0 * (600 - k) / 600) for k in lag])
        pk, _ = sg.find_peaks(r)
        if len(pk) == 0:
            continue
        k = pk[np.argmax(r[pk])]
        if r[k] < 0.25:
            continue
        sonuc.append((s / 100, 6000 / lag[k], r[k]))
    return sonuc


def metrikler(sonuc, ref_beat):
    """Gerçek kayıtta 'temiz' referans yok: vuruş/boşluk gücü oranı vekil SNR olarak kullanılır.
    ref_beat: ANC kapalı çalıştırmadan elde edilen vuruş maskesi (tüm ayarlarda aynı)."""
    sk = len(sonuc["d"]) // 5           # ilk %20: yakınsama
    d, e = sonuc["d"][sk:], sonuc["e"][sk:]
    bm = ref_beat[sk:]
    if bm.sum() < 10 or (~bm).sum() < 10:
        return dict(anc_bosluk_db=0, vurus_kaybi_db=0, snr_giris=0, snr_cikis=0)
    p = lambda x, m: np.mean(x[m] ** 2) + 1e-20
    return dict(
        anc_bosluk_db=10 * np.log10(p(d, ~bm) / p(e, ~bm)),     # sessiz aralıkta gürültü azalması
        # vuruş gücünden boşluk (gürültü) gücü çıkarılır: yalnız kalp sesinin kaybı
        vurus_kaybi_db=10 * np.log10(max(p(d, bm) - p(d, ~bm), 1e-20) / max(p(e, bm) - p(e, ~bm), 1e-20)),
        snr_giris=10 * np.log10(p(d, bm) / p(d, ~bm)),
        snr_cikis=10 * np.log10(p(e, bm) / p(e, ~bm)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("onek", nargs="?")
    ap.add_argument("--mod", type=int, default=1, choices=[1, 2, 3])
    ap.add_argument("--mu", type=float, default=0.02)
    ap.add_argument("--L", type=int, default=32)
    ap.add_argument("--algo", choices=["rls", "nlms"], default="nlms")
    ap.add_argument("--anc-kapali", action="store_true")
    ap.add_argument("--kapi-kapali", action="store_true")
    ap.add_argument("--tara", action="store_true", help="mu x L ızgarası")
    ap.add_argument("--goster", action="store_true", help="grafiği ekranda aç")
    a = ap.parse_args()

    onek = kayit_bul(a.onek)
    b, r, meta, kirp, fmt = kayit_oku(onek)
    print(f"Kayıt: {os.path.basename(onek)}  format={fmt}  süre={len(b) / FS:.1f} s")
    if meta:
        print(f"  kayıp paket={meta.get('kayip_paket')}  olaylar={meta.get('olaylar')}")
    if fmt.startswith("eski"):
        print("  NOT: eski firmware UART'a sığmayan veriyi düşürüyordu; bu kayıtlarda örnek kaybı"
              " ve zaman ekseni kayması olabilir (BPM yüksek çıkabilir).")

    # --- 1. giriş sağlığı
    print(f"\n[1] Giriş: kırpılma %{kirp:.2f}  vücut RMS {20 * np.log10(np.std(b) + 1e-12):.1f} dBFS"
          f"  ortam RMS {20 * np.log10(np.std(r) + 1e-12):.1f} dBFS")
    f, Pb = sg.welch(b, FS, nperseg=2048)
    _, Pr = sg.welch(r, FS, nperseg=2048)
    for lo, hi in [(0, 20), (20, 200), (200, 500), (500, 1000), (1000, 2000)]:
        m = (f >= lo) & (f < hi)
        print(f"    {lo:4d}-{hi:<4d} Hz   vücut %{100 * Pb[m].sum() / Pb.sum():5.1f}   ortam %{100 * Pr[m].sum() / Pr.sum():5.1f}")

    # --- 2. ANC potansiyeli: koherens
    # koherens yalnız vuruş ARALARINDA ölçülür (kalp sesi ortamda olmadığı için ölçümü bozar)
    ref0 = dsp_ikiz(b, r, a.mod, anc=False, kapi=False, agc=False, algo=0)
    beat_ref = ref0["beat"]
    bos = ~np.convolve(beat_ref, np.ones(200), "same").astype(bool)
    fc, C = sg.coherence(b[bos] if bos.sum() > 4096 else b, r[bos] if bos.sum() > 4096 else r, FS, nperseg=1024)
    lo, hi = MOD_BANT[a.mod]
    m = (fc >= lo) & (fc <= hi)
    cmean = float(np.mean(C[m]))
    _, Pdd = sg.welch(b[bos] if bos.sum() > 4096 else b, FS, nperseg=1024)
    teorik = 10 * np.log10(np.sum(Pdd[m]) / max(np.sum(Pdd[m] * (1 - C[m])), 1e-30))  # güç ağırlıklı
    print(f"\n[2] Vücut-ortam koherensi, vuruş araları ({lo}-{hi} Hz): {cmean:.2f}"
          f"  -> teorik en fazla ANC ≈ {teorik:.1f} dB")
    if cmean < 0.2:
        print("    Koherens düşük: ya ortam sessiz, ya da ortam mikrofonu vücut mikrofonuna sızan"
              " gürültüyü duymuyor. ANC bu kayıtta pek bir şey yapamaz (algoritma hatası değil).")

    # --- 3. DSP ikizi
    alg = 1 if a.algo == "rls" else 0
    if a.tara:
        print("\n[3] NLMS ızgarası (RLS'nin μ'sü yoktur): gürültü azalması (sessiz aralık) / vuruş kaybı, dB")
        en_iyi = None
        for L in (16, 32, 64):
            satir = []
            for mu in (0.005, 0.01, 0.02, 0.05, 0.1):
                mt = metrikler(dsp_ikiz(b, r, a.mod, mu, L, kapi=False, agc=False, algo=0), beat_ref)
                skor = mt["anc_bosluk_db"] - 2 * max(0, mt["vurus_kaybi_db"] - 0.5)
                satir.append(f"μ={mu:<5}: {mt['anc_bosluk_db']:5.1f}/{mt['vurus_kaybi_db']:4.1f}")
                if en_iyi is None or skor > en_iyi[0]:
                    en_iyi = (skor, mu, L)
            print(f"  L={L:3d}  " + "  ".join(satir))
        if en_iyi[0] < 1.0:
            print("  -> hiçbir ayar kalp sesine zarar vermeden 1 dB'den fazla kazandırmıyor."
                  " Varsayılan (μ=0.02, L=32) kalsın.")
        else:
            print(f"  -> önerilen: μ={en_iyi[1]}, L={en_iyi[2]} (vuruşu koruyarak en çok gürültü azaltan)")
            a.mu, a.L = en_iyi[1], en_iyi[2]
        if alg == 1:
            r_mt = metrikler(dsp_ikiz(b, r, a.mod, kapi=False, agc=False, algo=1), beat_ref)
            print(f"  RLS (L=24, λ=0.999): {r_mt['anc_bosluk_db']:5.1f}/{r_mt['vurus_kaybi_db']:4.1f}")

    s = dsp_ikiz(b, r, a.mod, a.mu, a.L, anc=not a.anc_kapali, kapi=not a.kapi_kapali, algo=alg)
    mt = metrikler(s, beat_ref)
    ayar = "RLS L=24 λ=0.999" if alg == 1 else f"NLMS μ={a.mu} L={a.L}"
    print(f"\n[4] Sonuç (mod={MOD_AD[a.mod]}, {ayar}):")
    print(f"    sessiz aralıkta gürültü azalması : {mt['anc_bosluk_db']:5.1f} dB")
    print(f"    vuruş gücü kaybı                 : {mt['vurus_kaybi_db']:5.1f} dB  (≈0 olmalı)")
    print(f"    vuruş/boşluk oranı (vekil SNR)   : {mt['snr_giris']:5.1f} -> {mt['snr_cikis']:5.1f} dB (yalnız ANC)")
    # izolasyon: ortam mikrofonundaki kalp sesi vücut mikrofonuna göre ne kadar zayıf
    pw = lambda x, m: np.mean(x[m] ** 2)
    dd, rr = ref0["d"], ref0["ref"]
    hb = pw(dd, beat_ref) - pw(dd, ~beat_ref); hr = pw(rr, beat_ref) - pw(rr, ~beat_ref)
    if hb > 0:
        izo = 10 * np.log10(hb / hr) if hr > 0 else float("inf")
        print(f"    izolasyon (ortam mik. kalbi ne kadar az duyuyor): "
              f"{'>40' if not np.isfinite(izo) else f'{izo:.1f}'} dB  (hedef ≥20 dB)")
    if mt["vurus_kaybi_db"] > 1.0:
        print("    UYARI: ANC kalp sesini de zayıflatıyor -> ortam mikrofonu vücut sesini duyuyor"
              " (akustik sızıntı). Ortam mikrofonunu kapsülden daha iyi yalıtın / uzaklaştırın;"
              " hedef ≥20 dB izolasyon. O zamana kadar μ'yü düşürün veya ANC'yi kapatın (A tuşu).")
    kap_g = 20 * np.log10(np.mean(s["kapi"][~beat_ref]) + 1e-6)
    print(f"    soft-gate boşluk zayıflatması     : {kap_g:5.1f} dB")
    bp = bpm_tahmin(s["e"])
    if bp:
        v = np.array([x[1] for x in bp])
        print(f"    BPM: medyan {np.median(v):.0f}  (min {v.min():.0f}, max {v.max():.0f}, {len(v)} pencere)")
    else:
        print("    BPM: güvenilir periyot bulunamadı")

    wav.write(onek + "_ANALIZ_cikis.wav", FS, np.int16(np.clip(s["out"], -1, 1) * 32767))

    import matplotlib
    if not a.goster:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = np.arange(len(b)) / FS
    fig, ax = plt.subplots(5, 1, figsize=(13, 13))
    ax[0].plot(t, s["d"], lw=.5, label="vücut (bant içi)")
    ax[0].plot(t, s["ref"], lw=.5, alpha=.7, label="ortam (bant içi)"); ax[0].legend(loc="upper right")
    ax[0].set_title(f"{os.path.basename(onek)} — {MOD_AD[a.mod]} modu")
    ax[1].plot(t, s["e"], lw=.5, color="tab:green"); ax[1].set_title(f"ANC çıkışı ({ayar})")
    ax[2].plot(t, s["out"], lw=.5, color="darkgreen"); ax[2].plot(t, s["kapi"], color="r", lw=.8, label="kapı kazancı")
    ax[2].legend(loc="upper right"); ax[2].set_title("Son çıkış (soft-gate + AGC + limitleyici)")
    ax[3].semilogy(f, Pb, label="vücut"); ax[3].semilogy(f, Pr, label="ortam"); ax[3].set_xlim(0, 1200)
    ax[3].legend(); ax[3].set_title("Güç spektrumu"); ax[3].set_xlabel("Hz")
    ax[4].plot(fc, C); ax[4].set_xlim(0, 1200); ax[4].set_ylim(0, 1); ax[4].axvspan(lo, hi, alpha=.15)
    ax[4].set_title("Vücut-ortam koherensi (ANC potansiyeli; 1'e yakın = iyi)"); ax[4].set_xlabel("Hz")
    for x in ax:
        x.grid(alpha=.3)
    plt.tight_layout()
    plt.savefig(onek + "_ANALIZ.png", dpi=90)
    print(f"\nKaydedildi: {onek}_ANALIZ.png, {onek}_ANALIZ_cikis.wav")
    if a.goster:
        plt.show()


if __name__ == "__main__":
    main()
