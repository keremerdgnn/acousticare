"""
ses_kaydedici.py - ESP32 steteskoptan N saniye kayıt alır.

Kullanım:  python ses_kaydedici.py [PORT] [SURE_SN] [--mod 1|2|3]
Örnek:     python ses_kaydedici.py COM4 20 --mod 1

SESLER/ klasörüne tarihli 3 WAV (4 kHz, 16 bit) + bir JSON özet yazar:
  *_1_vucut_sesi.wav   seyreltilmiş ham vücut mikrofonu (x16 kazanç)
  *_2_dis_ortam_sesi.wav seyreltilmiş ham ortam mikrofonu (x16 kazanç)
  *_3_filtrelenmis_saf_ses.wav cihazın son çıkışı
Kayıp/bozuk paket sayısı JSON'a yazılır; kayıp > 0 ise kayıt analiz için şüphelidir.
"""
import argparse, json, os, sys, time, wave
from datetime import datetime
import numpy as np
import serial
from protokol import PaketCozucu, FS, RAW_TX_GAIN, MODLAR


def wav_yaz(yol, x):
    x = np.clip(np.round(x * 32767), -32768, 32767).astype("<i2")
    with wave.open(yol, "wb") as f:
        f.setnchannels(1); f.setsampwidth(2); f.setframerate(FS)
        f.writeframes(x.tobytes())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default="COM4")
    ap.add_argument("sure", nargs="?", type=float, default=20)
    ap.add_argument("--baud", type=int, default=1000000)
    ap.add_argument("--mod", choices=["1", "2", "3"], help="kayıttan önce modu ayarla")
    ap.add_argument("--klasor", default="SESLER")
    a = ap.parse_args()

    os.makedirs(a.klasor, exist_ok=True)
    try:
        ser = serial.Serial(a.port, a.baud, timeout=0.05)
    except serial.SerialException as e:
        sys.exit(f"HATA: {a.port} açılamadı ({e}). Canlı ekran / idf.py monitor açık olmasın.")
    time.sleep(0.5)
    if a.mod:
        ser.write(a.mod.encode()); time.sleep(0.3)
    ser.reset_input_buffer()

    coz = PaketCozucu()
    v, o, t = [], [], []
    hedef = int(a.sure * FS)
    n = 0
    print(f"KAYIT BAŞLADI ({a.sure:.0f} s). Steteskobu yerleştirin...")
    son_rapor = time.time()
    while n < hedef:
        vb, vo, vt = coz.besle(ser.read(4096))
        if len(vb):
            v.append(vb); o.append(vo); t.append(vt); n += len(vb)
        if time.time() - son_rapor > 1:
            d = coz.durum
            print(f"  {n / FS:5.1f}/{a.sure:.0f} s  BPM={d.get('bpm', 0):5.1f}  "
                  f"ANC={d.get('anc_db', 0):4.1f} dB  CPU=%{d.get('cpu', 0)}  kayıp={coz.kayip_paket}")
            son_rapor = time.time()
    ser.close()

    v, o, t = (np.concatenate(x)[:hedef] for x in (v, o, t))
    etiket = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    # ham kanallar, cihazdaki gibi x16 ölçekle saklanır (analiz.py geri çevirir)
    wav_yaz(os.path.join(a.klasor, f"{etiket}_1_vucut_sesi.wav"), v * RAW_TX_GAIN)
    wav_yaz(os.path.join(a.klasor, f"{etiket}_2_dis_ortam_sesi.wav"), o * RAW_TX_GAIN)
    wav_yaz(os.path.join(a.klasor, f"{etiket}_3_filtrelenmis_saf_ses.wav"), t)
    meta = dict(tarih=etiket, fs=FS, raw_tx_gain=RAW_TX_GAIN, sure_s=len(v) / FS,
                mod=MODLAR.get(coz.durum.get("mod"), "?"), cihaz_durumu=coz.durum,
                kayip_paket=coz.kayip_paket, bozuk_paket=coz.bozuk_paket, olaylar=coz.olay,
                format="v2")
    with open(os.path.join(a.klasor, f"{etiket}_bilgi.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)
    print("\nKayıt tamam:", coz.ozet())
    if coz.kayip_paket or coz.olay["I2S_TASMA"]:
        print("UYARI: veri kaybı var, bu kaydı ölçüm için kullanmayın (kablo/baud kontrol).")
    if coz.olay["KIRPILMA"]:
        print("UYARI: giriş kırpılması oldu; mikrofon kazancını/kapsül basıncını azaltın.")
    print(f"Dosyalar: {a.klasor}/{etiket}_*.wav")


if __name__ == "__main__":
    main()
