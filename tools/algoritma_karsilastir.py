"""
algoritma_karsilastir.py - NLMS, VSS-NLMS, RLS, CTRANC ve STFT-Wiener'i AYNI kayıt üzerinde karşılaştırır.

Kullanım (proje klasöründen):
  python tools/algoritma_karsilastir.py SESLER/2026-10-04_14-45-07 SESLER/2026-10-04_17-18-10

Çıktı: her algoritma için "gürültü azalması / kalp sesi kaybı" (dB). İyi sonuç: ilki büyük, ikincisi ≈0.
Bu dosyadaki algoritmalar referans amaçlı Python sürümleridir; cihazdakiler main/dsp.c içindedir.
"""
import os, sys, numpy as np, scipy.signal as sg
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import analiz as A
FS=4000
def gecik(d,D=8): return np.concatenate([np.zeros(D),d[:-D]])

def nlms(d,x,L=32,mu=0.02,beat=None,beat_mu=0.1):
    d=gecik(d); w=np.zeros(L); xb=np.zeros(L); e=np.zeros(len(d))
    for i in range(len(d)):
        xb[1:]=xb[:-1]; xb[0]=x[i]; ei=d[i]-w@xb; e[i]=ei
        m=mu*(beat_mu if (beat is not None and beat[i-1]) else 1)
        w+=m*ei*xb/(xb@xb+L*1e-7)
    return e
def vss(d,x,L=32,mu_max=0.02,alpha=4.3e4):   # sizin formülünüz, normalize ölçekte
    d=gecik(d); w=np.zeros(L); xb=np.zeros(L); e=np.zeros(len(d))
    for i in range(len(d)):
        xb[1:]=xb[:-1]; xb[0]=x[i]; ei=d[i]-w@xb; e[i]=ei
        mu=mu_max/(1+alpha*ei*ei); w+=mu*ei*xb/(xb@xb+L*1e-7)
    return e
def rls(d,x,L=16,lam=0.999,delta=100.0,beat=None):
    d=gecik(d); w=np.zeros(L); xb=np.zeros(L); P=np.eye(L)*delta; e=np.zeros(len(d))
    for i in range(len(d)):
        xb[1:]=xb[:-1]; xb[0]=x[i]; ei=d[i]-w@xb; e[i]=ei
        if beat is not None and beat[i-1]: continue
        Px=P@xb; k=Px/(lam+xb@Px); w+=k*ei
        P=(P-np.outer(k,Px))/lam; P=0.5*(P+P.T)
    return e
def wiener_stft(d,x,beat=None,nper=256):     # frekans alanında iki kanallı ANC (offline)
    f,t,D=sg.stft(d,FS,nperseg=nper,noverlap=nper*3//4); _,_,X=sg.stft(x,FS,nperseg=nper,noverlap=nper*3//4)
    Sxx=np.full(D.shape[0],1e-12); Sdx=np.zeros(D.shape[0],complex); E=np.zeros_like(D)
    hop=nper//4
    for j in range(D.shape[1]):
        q=beat is not None and beat[min(len(beat)-1,j*hop):min(len(beat),j*hop+nper)].any()
        if not q:
            Sxx=0.9*Sxx+0.1*np.abs(X[:,j])**2; Sdx=0.9*Sdx+0.1*D[:,j]*np.conj(X[:,j])
        H=Sdx/(Sxx+1e-12); E[:,j]=D[:,j]-H*X[:,j]
    _,e=sg.istft(E,FS,nperseg=nper,noverlap=nper*3//4); return e[:len(d)]

def ctranc(d,x,beat,L=32,M=16,mu=0.02,mu_v=0.01):
    """Çapraz konuşmaya dayanıklı ANC: v filtresi, temiz çıkıştan (e) referanstaki
    kalp sızıntısını tahmin edip x'ten çıkarır; w filtresi temizlenmiş x ile gürültüyü siler.
    w yalnız boşlukta, v yalnız vuruşta öğrenir (birbirini bozmasınlar)."""
    d=gecik(d); n=len(d)
    w=np.zeros(L); v=np.zeros(M); xb=np.zeros(L); eb=np.zeros(M); e=np.zeros(n)
    for i in range(n):
        xc=x[i]-v@eb                       # referanstan kalp sızıntısını çıkar
        xb[1:]=xb[:-1]; xb[0]=xc
        ei=d[i]-w@xb; e[i]=ei
        b=beat[i-1]
        if not b: w+=mu*ei*xb/(xb@xb+L*1e-7)
        else:     v+=mu_v*xc*eb/(eb@eb+M*1e-7)
        eb[1:]=eb[:-1]; eb[0]=ei
    return e

def hazirla(ts):
    b,r,_,_,_=A.kayit_oku(ts)
    sos=np.vstack([A.bw4(True,20,FS),A.bw4(False,200,FS)])
    d=sg.sosfilt(sos,b); x=sg.sosfilt(sos,r)
    beat=A.dsp_ikiz(b,r,1,anc=False,kapi=False,agc=False,algo=0)['beat']
    return d,x,beat
def olc(d,e,beat):
    d=gecik(d); sk=len(d)//5; d,bm=d[sk:],beat[sk:]; e=e[sk:sk+len(d)]
    p=lambda s,m: np.mean(s[m]**2)
    hd=max(p(d,bm)-p(d,~bm),1e-20); he=max(p(e,bm)-p(e,~bm),1e-20)
    return 10*np.log10(p(d,~bm)/p(e,~bm)), 10*np.log10(hd/he)
ALG={
 'Sadece bant filtresi':lambda d,x,b: gecik(d),
 'NLMS (μ.02 L32)':lambda d,x,b: nlms(d,x),
 'NLMS + vuruşta yavaşla':lambda d,x,b: nlms(d,x,beat=b),
 'VSS-NLMS (sizin formül)':lambda d,x,b: vss(d,x),
 'RLS (L16 λ.999)':lambda d,x,b: rls(d,x),
 'RLS + vuruşta dondur':lambda d,x,b: rls(d,x,beat=b),
 'CTRANC (sızıntıya dayanıklı)':lambda d,x,b: ctranc(d,x,b),
 'STFT Wiener (offline)':lambda d,x,b: wiener_stft(d,x,b),
}

if __name__=="__main__":
    kay={os.path.basename(k):k for k in sys.argv[1:]}
    if not kay: sys.exit(__doc__)
    data={k:hazirla(v) for k,v in kay.items()}
    print(f"{'':28s}"+''.join(f'{k[-8:]:>18s}' for k in kay))
    for ad,f in ALG.items():
        row=[olc(d,f(d,x,b),b) for (d,x,b) in data.values()]
        print(f'{ad:28s}'+''.join(f'{g:9.1f} /{l:5.1f}  ' for g,l in row))
