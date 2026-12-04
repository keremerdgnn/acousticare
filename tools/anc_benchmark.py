"""
anc_benchmark.py - Eski ve yeni ANC zincirini bilinen gürültüyle karşılaştırır.

Gerçek kalp kaydına sentetik motor/siren/konuşma/pembe gürültü, gerçekçi bir
kapsül sızıntı yoluyla (gecikme + alçak geçiren + yankı) eklenir; ortam mikrofonu
gürültüyü doğrudan duyar. Kalp bandındaki SNR eski firmware ile yeni dsp.c için ölçülür.

Önce:  gcc -O2 -I../main dsp_host_test.c ../main/dsp.c -lm -o dsp_host_test
Sonra: python anc_benchmark.py            (tablo)
       python anc_benchmark.py grid motor (mu x L taraması)
"""
import os, tempfile
KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "dsp_host_test" + (".exe" if os.name == "nt" else ""))
TMP = tempfile.mkdtemp()
import numpy as np, scipy.signal as s, scipy.io.wavfile as w, subprocess, sys
fs=16000; rng=np.random.default_rng(1)
_,v=w.read(os.path.join(KOK,'SESLER','2026-10-07_00-19-32_1_vucut_sesi.wav'))
heart=v.astype(np.float64)/20/32768          # ham seviye (~-30 dBFS tepe)
N=len(heart); t=np.arange(N)/fs
def noise(kind):
    if kind=='siren':  # 2-tonlu ambulans: 650/950 Hz, 2 Hz salınım + harmonikler
        f=800+150*np.sign(np.sin(2*np.pi*0.7*t)); ph=2*np.pi*np.cumsum(f)/fs
        x=np.sin(ph)+0.4*np.sin(2*ph)+0.2*np.sin(0.5*ph)
    elif kind=='motor': # dizel: 35 Hz temel + harmonikler + bant gürültü
        x=sum(np.sin(2*np.pi*35*k*t+rng.uniform(0,6))/k for k in range(1,8))
        x+=s.lfilter(*s.butter(2,[40,300],'bp',fs=fs),rng.standard_normal(N))*3
    elif kind=='konusma': # konuşma benzeri: AM modüle pembe gürültü 100-1000
        x=s.lfilter(*s.butter(2,[90,1200],'bp',fs=fs),rng.standard_normal(N))
        x*=0.5+0.5*np.abs(np.sin(2*np.pi*3*t))
    else: # pembe
        x=s.lfilter([0.049922035,-0.095993537,0.050612699,-0.004408786],[1,-2.494956002,2.017265875,-0.522189400],rng.standard_normal(N))
    return x/np.std(x)
# kapsüle sızma yolu: 0.4 ms gecikme + alçak geçiren + yankı (kapsül rezonansı)
h=np.zeros(64); h[6]=1; h[15]=-0.35; h[29]=0.15
h=s.lfilter(*s.butter(2,1200,fs=fs),h)
def mix(kind, snr_db):
    n=noise(kind)
    ref=n*0.05                                   # dış mikrofon
    leak=s.lfilter(h,1,n)
    bp=s.butter(4,[20,200],'bp',fs=fs,output='sos')
    ph=np.mean(s.sosfilt(bp,heart)**2); pn=np.mean(s.sosfilt(bp,leak)**2)
    leak*=np.sqrt(ph/pn/10**(snr_db/10))
    selfn=10**(-75/20)                           # MEMS öz gürültüsü ~-75 dBFS
    b=heart+leak+selfn*rng.standard_normal(N); r=ref+selfn*rng.standard_normal(N)
    return b.astype(np.float32), r.astype(np.float32), leak
def run(b,r,tag,args):
    b.tofile(f'{TMP}/{tag}_b.f32'); r.tofile(f'{TMP}/{tag}_r.f32')
    subprocess.run([BIN,f'{TMP}/{tag}_b.f32',f'{TMP}/{tag}_r.f32',f'{TMP}/{tag}']+[str(a) for a in args],capture_output=True)
    return np.fromfile(f'{TMP}/{tag}_clean.f32',np.float32).astype(float)
def old_alg(b,r):   # eski firmware'in birebir taklidi
    vb=np.clip(b*32768*20,-32760,32760); vr=np.clip(r*32768*20,-32760,32760)
    L=128; mu=0.002; wv=np.zeros(L); xb=np.zeros(L); out=np.zeros(len(b)); lp=0
    for i in range(len(b)):
        xb[1:]=xb[:-1]; xb[0]=vr[i]; y=wv@xb; en=xb@xb+1e-4; e=vb[i]-y
        wv=np.clip(wv+mu*e*xb/en,-2,2); lp=0.1*e+0.9*lp; out[i]=lp
    return out
def snr_ref(out, ref):
    sk=len(out)//4                       # ilk %25: yakınsama süresi, dışarıda
    res=out[sk:]-ref[sk:]
    return 10*np.log10(np.sum(ref[sk:]**2)/np.sum(res**2))
mode=sys.argv[1] if len(sys.argv)>1 else 'tablo'
z=np.zeros(N,np.float32); hb=heart.astype(np.float32)
H_new=run(hb,z,'h',[0,0.05,32,0,0,0]); H_old=old_alg(hb,z)
if mode=='tablo':
  print(f"{'gurultu':9s} {'giris':>6s} {'eski':>6s} {'yeni ANC yok':>12s} {'yeni ANC':>9s}   (kalp bandi SNR, dB)")
  for kind in ['motor','siren','konusma','pembe']:
    for snr in [0,-10]:
        b,r,_=mix(kind,snr)
        sin=snr_ref(run(b,z*0+0,'i',[0,0.05,32,0,0,0]),H_new)
        old=snr_ref(old_alg(b,r),H_old)
        new=snr_ref(run(b,r,'a',[0,0.02,32,1,0,0]),H_new)
        print(f"{kind:9s} {snr:6.0f} {snr_ref(old_alg(b,z),H_old):6.1f}->{old:5.1f} {sin:12.1f} {new:9.1f}")
else:
  b,r,_=mix(sys.argv[2] if len(sys.argv)>2 else 'motor',-10)
  for L in [16,32,64,128]:
    print('L',L,' '.join(f"mu={mu}:{snr_ref(run(b,r,'g',[0,mu,L,1,0,0]),H_new):.1f}" for mu in [0.01,0.02,0.05,0.1,0.2]))
