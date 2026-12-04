"""
canli_ekran.py - Canlı fonokardiyogram monitörü + cihaz kontrolü

Kullanım: python canli_ekran.py [PORT]
Klavye (pencere seçiliyken): 1 kalp | 2 akciğer | 3 geniş | A ANC | G kapı | C AGC
                             + / - mu | L filtre uzunluğu | R filtre sıfırla | M NLMS<->RLS
"""
import sys
import numpy as np
import pyqtgraph as pg
import serial
from PyQt5.QtWidgets import QApplication
from PyQt5.QtCore import QTimer, Qt
from protokol import PaketCozucu, FS, MODLAR

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM4"
BAUD = 1000000
SURE = 5
N = FS * SURE

try:
    ser = serial.Serial(PORT, BAUD, timeout=0)
    ser.reset_input_buffer()
except Exception as e:
    sys.exit(f"HATA: {PORT} açılamadı: {e}")

coz = PaketCozucu()
veri = np.zeros((3, N))
yaz = 0                         # dairesel yazma imleci (osiloskop gibi tarama)

app = QApplication(sys.argv)


class Pencere(pg.GraphicsLayoutWidget):
    TUS = {Qt.Key_1: b"1", Qt.Key_2: b"2", Qt.Key_3: b"3", Qt.Key_A: b"a", Qt.Key_G: b"g",
           Qt.Key_C: b"c", Qt.Key_Plus: b"+", Qt.Key_Minus: b"-", Qt.Key_L: b"l", Qt.Key_R: b"r",
           Qt.Key_M: b"m"}

    def keyPressEvent(self, ev):
        k = self.TUS.get(ev.key())
        if k:
            ser.write(k)


win = Pencere(show=True, title="Canlı Fonokardiyogram (PCG)")
win.resize(1200, 850)
win.setBackground("k")
bilgi = win.addLabel("", row=0, col=0)
p = [win.addPlot(title=t, row=i + 1, col=0) for i, t in enumerate(
    ["1. Vücut mikrofonu (ham, geniş bant)", "2. Ortam mikrofonu (gürültü referansı)", "3. İşlenmiş çıkış"])]
renk = ["c", (255, 128, 0), "g"]
egri = [p[i].plot(pen=pg.mkPen(renk[i], width=1 if i < 2 else 1.5)) for i in range(3)]
imlec = [pp.addLine(x=0, pen=pg.mkPen((90, 90, 90))) for pp in p]
for pp in p:
    pp.showGrid(x=True, y=True, alpha=0.3)
    pp.setXRange(0, SURE, padding=0)
p[2].setYRange(-1, 1)
t_ekseni = np.arange(N) / FS


def guncelle():
    global yaz
    n_bekleyen = ser.in_waiting
    if not n_bekleyen:
        return
    v, o, t = coz.besle(ser.read(n_bekleyen))
    m = len(v)
    if m == 0:
        return
    m = min(m, N)
    idx = (yaz + np.arange(m)) % N
    veri[0, idx], veri[1, idx], veri[2, idx] = v[-m:], o[-m:], t[-m:]
    yaz = (yaz + m) % N
    for i in range(3):
        egri[i].setData(t_ekseni, veri[i])
        imlec[i].setValue(yaz / FS)
    ust = max(np.max(np.abs(veri[0])), np.max(np.abs(veri[1])), 1e-4) * 1.1
    p[0].setYRange(-ust, ust); p[1].setYRange(-ust, ust)   # aynı ölçek: sızıntı gözle görülsün

    d = coz.durum
    bpm = f"{d['bpm']:.0f}" if d.get("bpm", 0) > 0 and d.get("bpm_guven", 0) > 0.3 else "--"
    uyar = ""
    if coz.kayip_paket or coz.olay["I2S_TASMA"]:
        uyar += "  <span style='color:#f55'>VERİ KAYBI</span>"
    if coz.olay["KIRPILMA"]:
        uyar += "  <span style='color:#fa0'>KIRPILMA</span>"
    bilgi.setText(
        f"<span style='font-size:15pt'><b>BPM {bpm}</b></span> &nbsp; "
        f"Mod: {MODLAR.get(d.get('mod'), '?')} &nbsp; ANC: {d.get('algo', '?') if d.get('anc') else 'kapalı'} "
        f"({d.get('anc_db', 0):.1f} dB) &nbsp; " + (f"μ={d.get('mu', 0):.4f} L={d.get('L', 0)}" if d.get('algo') == "NLMS" else "L=24 λ=0.999") + " &nbsp; "
        f"Kapı: {'AÇIK' if d.get('kapi_acik') else 'kapalı'} ({d.get('kapi', 0):.2f}) &nbsp; "
        f"AGC: {'AÇIK' if d.get('agc') else 'kapalı'} &nbsp; CPU %{d.get('cpu', 0)} &nbsp; "
        f"kayıp paket {coz.kayip_paket}{uyar}")


timer = QTimer()
timer.timeout.connect(guncelle)
timer.start(33)                 # ~30 FPS

if __name__ == "__main__":
    sys.exit(app.exec_())
