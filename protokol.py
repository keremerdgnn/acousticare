"""
protokol.py - ESP32 steteskop ikili paketlerini çözer (kaydedici ve canlı ekran ortak kullanır).

Paket (113 bayt, 4 ms):
  A5 5A | seq | mod | bayrak | kapi | cpu | bpm_guven | bpm*10 (u16) | anc_db*10 (i16)
  | mu*10000 (u16) | L | n | n x (vucut, ortam, temiz) int16 | toplam & 0xFF
Kontrol toplamı bozuk paketler atılır; sıra numarasındaki boşluklar sayılır.
"""
import struct
import numpy as np

FS = 4000              # cihazdan gelen örnekleme hızı
RAW_TX_GAIN = 16.0     # firmware'deki RAW_TX_GAIN ile aynı olmalı
PKT_N = 16
PKT_SIZE = 16 + PKT_N * 6 + 1
MODLAR = {0: "KALP (20-200 Hz)", 1: "AKCIGER (100-1000 Hz)", 2: "GENIS (20-1000 Hz)"}
BAYRAK = {0: "ANC", 1: "KAPI", 2: "AGC", 3: "I2S_TASMA", 4: "KUYRUK_DUSME", 5: "KIRPILMA"}
_HDR = struct.Struct("<2sBBBBBBHhHBB")


class PaketCozucu:
    def __init__(self):
        self.buf = bytearray()
        self.son_seq = None
        self.kayip_paket = 0
        self.bozuk_paket = 0
        self.toplam_paket = 0
        self.olay = {ad: 0 for b, ad in BAYRAK.items() if b >= 3}
        self.durum = {}

    def besle(self, veri: bytes):
        """Ham baytları ekler; (vucut, ortam, temiz) numpy dizilerini döndürür.
        vucut/ortam ham mikrofon ölçeğindedir (±1.0 tam ölçek), temiz ±1.0."""
        self.buf += veri
        parcalar = []
        while True:
            i = self.buf.find(b"\xa5\x5a")
            if i < 0:
                del self.buf[:-1]
                break
            if len(self.buf) - i < PKT_SIZE:
                del self.buf[:i]
                break
            p = bytes(self.buf[i:i + PKT_SIZE])
            if (sum(p[2:-1]) & 0xFF) != p[-1] or p[15] != PKT_N:
                self.bozuk_paket += 1
                del self.buf[:i + 1]          # yanlış senkron: bir bayt ilerle
                continue
            del self.buf[:i + PKT_SIZE]
            (_, seq, mod, bay, kapi, cpu, guven, bpm10, anc10, mu4, L, n) = _HDR.unpack_from(p)
            if self.son_seq is not None:
                fark = (seq - self.son_seq - 1) & 0xFF
                self.kayip_paket += fark
            self.son_seq = seq
            self.toplam_paket += 1
            for b, ad in BAYRAK.items():
                if b >= 3 and bay & (1 << b):
                    self.olay[ad] += 1
            self.durum = dict(mod=mod, anc=bool(bay & 1), kapi_acik=bool(bay & 2), agc=bool(bay & 4),
                              kapi=kapi / 255, cpu=cpu, bpm=bpm10 / 10, bpm_guven=guven / 255,
                              anc_db=anc10 / 10, mu=mu4 / 10000, L=L,
                              algo="RLS" if bay & 0x40 else "NLMS")
            parcalar.append(np.frombuffer(p, dtype="<i2", count=n * 3, offset=16))
        if not parcalar:
            e = np.zeros(0)
            return e, e, e
        d = np.concatenate(parcalar).reshape(-1, 3).astype(np.float64)
        k = 1.0 / 32767.0
        return d[:, 0] * k / RAW_TX_GAIN, d[:, 1] * k / RAW_TX_GAIN, d[:, 2] * k

    def ozet(self):
        oran = 100 * self.kayip_paket / max(1, self.kayip_paket + self.toplam_paket)
        return (f"paket={self.toplam_paket} kayip={self.kayip_paket} (%{oran:.2f}) "
                f"bozuk={self.bozuk_paket} olaylar={self.olay}")
