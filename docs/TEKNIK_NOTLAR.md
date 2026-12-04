# Teknik notlar — firmware, ölçüm geçmişi ve donanım

DSP ve firmware'in ayrıntılı açıklaması, algoritma karşılaştırmaları ve donanım önerileri.
Klasör yolları projenin köküne göredir (SESLER/ kayıt klasörü bu depoda yok).
Hedefler: kalp bandında ≥10 dB SNR iyileşmesi, uçtan uca <10 ms gecikme, 3 mod (kalp/akciğer/geniş).

## Klasör yapısı

```
main/dsp.c, dsp.h        Donanımdan bağımsız DSP çekirdeği (ESP32'de ve PC'de aynen derlenir)
main/steteskop_main.c    ESP32-S3: PDM okuma, iki çekirdekli görevler, paket akışı, komutlar, (ops.) DAC
protokol.py              Paket çözücü (kontrol toplamı + kayıp paket sayacı)
ses_kaydedici.py         Kayıt -> SESLER/*.wav + *_bilgi.json
canli_ekran.py           Canlı PCG ekranı, BPM, ANC dB; klavyeyle cihaz kontrolü
analiz.py                Çevrimdışı analiz + dsp.c'nin Python ikizi + parametre taraması
tools/dsp_host_test.c    dsp.c'yi PC'de WAV verisiyle çalıştırır (cihaz gerekmez)
tools/anc_benchmark.py   Eski ve yeni algoritmayı bilinen gürültüyle karşılaştırır
tools/algoritma_karsilastir.py  NLMS/VSS/RLS/CTRANC/Wiener'i aynı kayıtta karşılaştırır
web/steteskop_monitor.html  Tarayıcı monitörü: USB ile canlı izleme, WAV analizi, dinleme, etiketli kayıt
eski/                    Önceki betikler ve eski sdkconfig (yalnızca referans)
```

## Eski koddaki sorunlar ve çözümleri

| # | Sorun (eski kod) | Etkisi | Çözüm |
|---|---|---|---|
| 1 | Her örnek ayrı ayrı 16 kHz × 8 bayt = **128 kB/s** gönderiliyordu; 1 Mbaud UART en fazla ~100 kB/s taşır | Verinin **~%22'si kayboluyordu**: kayıtlarda saniyede onlarca kopma, "cızırtı", kayan zaman ekseni (BPM yanlış) | DSP 4 kHz'de çalışıyor, 16 örneklik paketler: **28 kB/s** (%28 bant). DSP UART'ı hiç beklemiyor; kuyruk dolarsa paket atılıyor ve bu bayrakla bildiriliyor |
| 2 | Senkron `FF 7F` ses verisinin içinde de geçebiliyordu, kontrol toplamı yoktu | Yanlış hizalanan paketler = sahte sıçramalar | `A5 5A` başlık + sıra no + kontrol toplamı; bozuk/kayıp paketler sayılıyor |
| 3 | `vTaskDelay(1)` ile 100 Hz tick = her döngüde **10 ms uyku** | I2S DMA taşması, ek veri kaybı | Kaldırıldı. Okuma DMA'yı bekliyor, tick 1000 Hz |
| 4 | Sabit ×20 kazanç + sert kırpma (±32760) | Eski "temiz" kayıtta **%6.8 kırpılma** | Tüm işlem ±1.0 float'ta; çıkışta yumuşak tanh limitleyici |
| 5 | NLMS 16 kHz'de 128 tap, her örnekte dizi kaydırma ve tap başına bölme | Gereksiz CPU yükü, yavaş yakınsama (μ=0.002) | 4 kHz'de 32 tap (aynı 8 ms akustik yol), dairesel tampon, koşan enerji, tek bölme |
| 6 | NLMS kalp vuruşu sırasında da tam hızla öğreniyordu | Kalp sesinin bir kısmı da "gürültü" diye siliniyordu | Vuruş algılanınca μ × 0.1 (sentetik testte ortalama **+3.4 dB**) |
| 7 | Mod seçimi yoktu; tek kutuplu LPF (~270 Hz) | Akciğer sesleri kesiliyordu | 4. derece Butterworth bant geçiren: Kalp 20-200, Akciğer 100-1000, Geniş 20-1000 Hz |
| 8 | Soft-gate kazancı 0'a kadar iniyordu, zaman sabitleri örneklemeye bağlıydı | Diyastolik üfürümler (tanısal!) tamamen silinebilirdi | Sürekli genişletici (oran 2), alt sınır −18 dB, 1 ms açılma / 60 ms kapanma, gürültü tabanını otomatik izler |
| 9 | CPU 160 MHz, `-Og` (debug) optimizasyon | — | 240 MHz, `-O2`; DSP ayrı çekirdekte (çekirdek 1), UART çekirdek 0'da |
| 10 | BPM, mod, ANC durumu yoktu | — | Cihazda BPM (otokorelasyon), ANC dB, kapı, CPU % her pakette |

## Test sonuçları (cihaz bağlı değilken, PC'de aynı C kodu)

**Kontrollü gürültü testi** (`tools/anc_benchmark.py`): gerçek kalp kaydınıza bilinen gürültü, gerçekçi
bir kapsül sızıntı yoluyla eklendi. Kalp bandı SNR'ı (dB):

| Gürültü | Giriş SNR | Eski kod çıkışı | **Yeni kod çıkışı** |
|---|---|---|---|
| Motor | −10 | 2.9 | **12.7** |
| Siren | −10 | −1.5 | **8.0** |
| Konuşma | −10 | −0.4 | **12.9** |
| Pembe | −10 | 5.8 | **12.3** |

Yeni zincir −10 dB girişte **+20 ila +23 dB** iyileştirme sağlıyor; eski kodda bu +6 ila +17 dB'ydi.
Python ikizi (`analiz.py`) C koduyla birebir aynı çıktıyı veriyor (korelasyon 1.00000).

**Gerçek kayıtlarınız** (`analiz.py`):
- 2026-10-07 kayıtları: vuruş aralarında vücut–ortam koherensi ~0.1. Ortam mikrofonu, vücut mikrofonuna sızan gürültüyü
  duymuyor (veya ortam sessizdi). Bu durumda hiçbir ANC algoritması işe yaramaz.
- 2026-10-04 kayıtları (NLMS / VSS / RLS denemeleriniz): koherens 0.83–0.94, yani ANC'nin çalışabileceği gerçek ortak gürültü var.
  Ama **izolasyon yalnızca 4–12 dB**: ortam mikrofonu kalp sesini de duyuyor (hedef ≥20 dB). Kalp sesi bir hoparlör/telefondan
  havaya çalındıysa bu beklenir; o zaman test düzeneği değişmeli (aşağıda "akustik fantom").
- Eski kayıtlardaki BPM (162) güvenilir değil: veri kaybı zaman eksenini sıkıştırıyor.

> Sentetik testteki sızıntı yolu doğrusal ve tutarlı. Gerçekte elde edeceğiniz ANC, iki mikrofon arasındaki
> **koherensle sınırlıdır**. `analiz.py` her kayıt için bu teorik sınırı ve izolasyonu hesaplıyor.

## Algoritma karşılaştırması (NLMS, VSS-NLMS, RLS ve diğerleri)

Ekran görüntülerinizdeki NLMS, VSS ve RLS denemeleri **farklı kayıtlarda, farklı gürültüyle** yapılmıştı; o yüzden
yan yana kıyaslanamazdı. Hepsi **aynı** sinyaller üzerinde, aynı ön filtreyle yeniden çalıştırıldı.

**Sentetik (doğru cevap biliniyor), −10 dB giriş, kalp bandı çıkış SNR'ı (dB):**

| Algoritma | Motor | Siren | Konuşma | Pembe | Ortalama |
|---|---|---|---|---|---|
| NLMS (düz) | 6.3 | 12.7 | 11.6 | 6.6 | 9.3 |
| NLMS + vuruşta yavaşla | 12.1 | 11.6 | 14.8 | 12.5 | 12.8 |
| VSS-NLMS (sizin formülünüz) | 13.3 | 2.2 | 14.3 | 13.5 | 10.9 |
| STFT Wiener (offline, 64 ms gecikme) | 13.3 | 11.7 | 13.5 | 12.9 | 12.9 |
| RLS, dar bantta, float64 | 16.4 | 16.8 | 21.0 | 15.8 | 17.5 |
| **RLS + vuruşta dondur, float64** | 22.8 | 14.9 | 29.0 | 23.7 | **22.6** |
| RLS + dondur, dar bantta, **float32** (ESP32) | — | — | — | — | **4.4 (bozuluyor)** |
| **RLS + dondur, geniş bantta, float32 (yeni firmware)** | 22.1 | 15.0 | 27.0 | 23.1 | **22.4** |

**Gerçek kayıtlarınız (2026-10-04), gürültü azalması / kalp kaybı (dB):** bütün algoritmalar 8–10 dB azaltıyor ve
aralarındaki fark ≤1 dB. Sınırı algoritma değil, mikrofon yerleşimi (izolasyon ve koherens) belirliyor.

Çıkan sonuçlar:
- **NLMS seçiminiz doğru.** Referans mikrofonlu ANC için standart ve sağlam yöntem. Vuruş sırasında öğrenmeyi yavaşlatmak
  en önemli iyileştirme (+3.5 dB).
- **VSS fikriniz** (hata büyükken μ'yü küçült) aslında vuruşları korumak için doğru sezgi, ama sirende çöküyor (2.2 dB).
  Vuruşu ayrıca algılayıp yavaşlatmak daha tutarlı.
- **RLS gerçekten daha iyi** (mikrofon yerleşimi düzelince +9 dB bekleniyor). Ancak sizin denediğiniz biçimiyle ESP32'de
  iki sorunu var:
  1. 16 kHz'de L=32: her örnekte 1024 bölme işlemi yapılıyordu, CPU'ya sığmıyordu.
  2. Dar bantta (20–200 Hz) float32 ile P matrisi bozuluyor.
  Yeni firmware'de RLS 4 kHz'de, L=24, **geniş bantta** adapte oluyor. Bölme yok, P simetrik tutuluyor, sessizlikte
  güncelleme duruyor. 10 dakikalık zorlu testte NaN çıkmadı.
- Denenen ama kazandırmayanlar: iki NLMS'in konveks birleşimi (kalp sesini de siliyor); CTRANC (sızıntıya dayanıklı
  ANC): bazı kayıtlarda kalp kaybını azalttı ama gürültü azalmasını ~1 dB düşürdü, sonuç karışık. Asıl çözüm izolasyon.
- Kendi kayıtlarınızda tekrar etmek için: `python tools/algoritma_karsilastir.py SESLER/<kayit1> SESLER/<kayit2>`
- **Nedensellik gecikmesi** 0.5 → 2 ms: gerçek kayıtlarda +1 dB. Gürültü vücut mikrofonuna ortam mikrofonundan **önce**
  ulaşıyor; ortam mikrofonunu gürültü kaynağına daha yakın/dışa dönük yerleştirin.

Varsayılan: **NLMS** (gerçek veride kanıtlı). Canlı ekranda **M** tuşu ile RLS'ye geçin ve kulakla karşılaştırın.
Offline: `python analiz.py --algo rls`.

## Kurulum ve derleme

1. Eski derleme kalıntılarını silin: `build/`, `managed_components/`, `sdkconfig`, `dependencies.lock`
   (blink örneğinden gelen `led_strip` bağımlılığı kaldırıldı).
2. ESP-IDF terminalinde (VS Code ESP-IDF eklentisi ile de olur):
   ```
   idf.py set-target esp32s3
   idf.py build flash
   ```
   `sdkconfig`, `sdkconfig.defaults`'tan yeniden oluşur (240 MHz, -O2, 1000 Hz tick).
3. `idf.py monitor` **kullanmayın**. Akış ikilidir; Python araçlarını kullanın (port aynı anda tek programa açılır).

### Bağlantılar

| Sinyal | ESP32-S3 | Not |
|---|---|---|
| PDM CLK | GPIO4 | iki mikrofonda ortak |
| PDM DATA | GPIO5 | iki mikrofonda ortak |
| Vücut mik. SEL | 3V3 (sağ kanal) | `CH_BODY 1` |
| Ortam mik. SEL | GND (sol kanal) | `CH_REF 0`. Kanallar ters ise bu ikisini değiştirin |
| PCM5102A BCK/LRCK/DIN | GPIO15/16/17 | `USE_DAC 1` yapın; modülde SCK=GND, FMT=GND, XSMT=3V3 |

Akış aynı anda iki yoldan gider: USB-UART köprüsü (UART0, 1 Mbaud) ve çipin kendi USB'si (USB-Serial/JTAG).
Kartın hangi USB girişini kullanırsanız kullanın veri gelir.

## Kullanım

```
pip install pyserial numpy scipy matplotlib pyqtgraph PyQt5
python canli_ekran.py COM4          # canlı izleme
python ses_kaydedici.py COM4 20 --mod 1   # 20 s kalp modu kaydı
python analiz.py --tara             # son kaydı analiz et, en iyi μ/L'yi öner
```

Canlı ekranda (veya herhangi bir seri terminalden) tek karakter komutlar:
`1` kalp, `2` akciğer, `3` geniş, `A` ANC aç/kapa, `G` kapı aç/kapa, `C` AGC aç/kapa,
`+`/`-` μ, `L` filtre uzunluğu (16→32→64), `R` filtreyi sıfırla, `M` NLMS ↔ RLS.

Ekranda **VERİ KAYBI** veya **KIRPILMA** uyarısı görürseniz o kaydı ölçüm için kullanmayın.

## Web monitörü (web/steteskop_monitor.html)

Dosyaya çift tıklayıp **Chrome veya Edge** ile açın (Firefox ve Safari USB seri bağlantıyı desteklemez).
- **USB ile bağlan:** ESP32'nin portunu seçin. Canlı iz, BPM, ANC dB, CPU ve kayıp paket görünür; düğmeler komutları cihaza gönderir.
- **WAV kayıtlarını aç:** `_1_vucut_sesi.wav` ve `_2_dis_ortam_sesi.wav` dosyalarını birlikte seçin. Kayıt, cihazdaki DSP'nin
  tarayıcı kopyasıyla işlenir (C ve Python sürümüyle birebir aynı çıktı). Ayarları değiştirip **Dinle** ile farkı duyun.
- **Kayıt ve etiket:** dinleme noktası ve not ile birlikte zip indirir. İçindeki dosyalar `analiz.py`'nin beklediği formattadır,
  SESLER klasörüne çıkarın.
- Python'daki canlı ekran ile aynı anda açmayın; seri port tek programa açılır.

## Parametre ayarlama akışı

1. Gürültülü ortamda (hoparlör + desibelmetre) `ses_kaydedici.py` ile kayıt alın.
2. `python analiz.py --tara` komutunu çalıştırın. Önce **koherensi** kontrol edin; düşükse önce donanımı düzeltin.
3. Önerilen μ/L ile `*_ANALIZ_cikis.wav` dosyasını dinleyin. "Vuruş gücü kaybı" ≈0 dB olmalı.
4. Beğendiğiniz değerleri `main/dsp.c` → `dsp_init()` içine yazın.

Varsayılanlar: NLMS L=32 (4 kHz'de 8 ms), μ=0.02, vuruş sırasında μ×0.1, nedensellik gecikmesi 2 ms; RLS L=24, λ=0.999;
kapı eşiği gürültü tabanı +6 dB, kapı tabanı −18 dB.
Daha sert kapı için `gate_thr_over_floor_db` değerini 8-10 yapın. Üfürüm dinlenecekse −18 dB'nin altına inmeyin.

`nlms_combo=1` (iki filtrenin konveks kombinasyonu) deneysel olarak duruyor. Testte kalp sesini de silmeye
meyilli olduğu için varsayılan olarak kapalı.

## Donanım önerileri (verilerden çıkan)

- **Ortam mikrofonu kalp sesini duymamalı.** Kapsül ile arasına elastomer yalıtım koyun, mümkünse tamburun
  arkasına/gövdeye alın ve mikrofon portunu dışarı baksın. Kontrol: `analiz.py`'deki "izolasyon" ≥20 dB olmalı.
- **Akustik fantom:** kalp sesini havaya değil, hoparlörün üzerine konan silikon/jel pede çalın ve steteskobu pede
  bastırın. Havaya çalınan kalp sesini ortam mikrofonu da duyar; bu durumda izolasyon ölçümü anlamsızlaşır.
- **Ortam mikrofonu, kapsüle sızan gürültüyü duymalı.** İki mikrofon birbirinden ne kadar uzaksa
  (özellikle 200 Hz üstünde) koherens o kadar düşer. Birkaç cm'den fazla uzaklaştırmayın.
- Kırpılma görürseniz kapsülü cilde daha hafif bastırın. Bir MEMS PDM mikrofonun kazancı yazılımla değil yerleşimle ayarlanır.

## Gecikme bütçesi (USE_DAC=1)

PDM DMA bloğu 2 ms + işleme <0.5 ms + DAC DMA 2×2 ms + nedensellik gecikmesi 2 ms ≈ **8.5 ms**
(+ bant filtrelerinin düşük frekanstaki grup gecikmesi). Deney 2'deki osiloskop ölçümüyle doğrulayın.

## Henüz yapılmayanlar

- BLE 5.0 akışı ve mobil uygulama (İP-3). Paket formatı BLE için de uygun: 113 bayt/4 ms ≈ 28 kB/s.
  Bu, 2M PHY'de ve büyük MTU ile mümkün. Gerekirse yalnızca "temiz" kanal gönderilerek 8 kB/s'ye düşürülebilir.
- PCM5102A çıkışı (`USE_DAC`) kodlandı ama donanımda denenmedi.
- RLS donanımda denenmedi. Tahmini CPU yükü %10'un altında; ekranda CPU % görünür.
- Firmware ESP-IDF ile burada derlenemedi. DSP çekirdeği PC'de derlenip test edildi; `steteskop_main.c` IDF
  başlık taklitleriyle sözdizimi kontrolünden geçti. İlk `idf.py build`'de çıkabilecek küçük hataları bildirin.
