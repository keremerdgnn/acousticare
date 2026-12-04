# AcoustiCare — Spesifikasyon (v1)

> Bu belge kendi kendine yeter: projeyi hiç bilmeyen bir geliştirici (veya kodlama ajanı)
> ek soru sormadan doğru şeyi yapabilmelidir. Belirsiz bir nokta görürsen koda değil,
> önce bu belgeye yaz. Ayrıntılı ölçüm geçmişi ve donanım notları: docs/TEKNIK_NOTLAR.md.

## 1. Amaç

**Kim?** Hastane öncesi acil sağlık personeli (112 paramedikleri) ve acil servis hekimleri.

**Hangi problem?** Seyir hâlindeki ambulansta kabin gürültüsü 80–95 dB(A), acil serviste
65–75 dB(A). Kalp sesleri ise düşük genlikli ve 20–200 Hz bandında; akciğer sesleri
100–1000 Hz. Mekanik stetoskopla dinleme bu gürültüde başarısız olur. Personel ya ambulansı
durdurur ya da oskültasyonu atlayıp monitörlere (SpO2, EKG) güvenir. Dinlenen ses
kaydedilip hastaneye de iletilemez.

**Çözüm:** İki PDM MEMS mikrofonlu, ESP32-S3 üzerinde gerçek zamanlı adaptif gürültü
engelleme (NLMS, isteğe bağlı RLS) yapan, kalp hızını ölçen, sesi kaydedip bilgisayara/
telefona aktaran düşük maliyetli (~100–150 USD) dijital stetoskop.

**Hedefler:** kalp bandında ≥ 10 dB SNR iyileşmesi, uçtan uca < 10 ms
gecikme, 3 dinleme kipi (kalp / akciğer / geniş).

## 2. Sistem (bugünkü hâli)

```
 Vücut mik. (PDM, SEL=3V3, sağ) ─┐ ortak CLK GPIO4 / DATA GPIO5
 Ortam mik. (PDM, SEL=GND, sol) ─┴─► ESP32-S3 I2S-PDM, 16 kHz stereo
                                          │
   Çekirdek 1 · dsp_task ── main/dsp.c (donanımdan bağımsız, PC'de de derlenir)
     DC engelleme → anti-alias 1.6 kHz → 4'e seyreltme (4 kHz)
     → kip bant geçiren (4. derece Butterworth)
     → ANC: NLMS L=32, μ=0.02, vuruşta μ×0.1, 2 ms nedensellik gecikmesi | RLS L=24, λ=0.999
     → soft-gate (oran 2, taban −18 dB) → AGC → yumuşak limitleyici
     ∥ BPM: enerji zarfı (100 Hz) → otokorelasyon, 6 s pencere
                                          │ 113 baytlık paket / 4 ms
   Çekirdek 0 · tx_task ── UART0 1 Mbaud + USB-Serial/JTAG ──► web monitörü / Python araçları
                         ◄── tek karakter komutlar (1 2 3 a g c + - l r m)
   (ops.) PCM5102A DAC → kulaklık   [USE_DAC=1, donanımda denenmedi]
```

| Kip | Bant |
|---|---|
| Kalp (`1`) | 20–200 Hz |
| Akciğer (`2`) | 100–1000 Hz |
| Geniş (`3`) | 20–1000 Hz |

**Paket:** `A5 5A`, sıra no, kip, bayraklar, kapı, CPU %, BPM, ANC dB, μ, L, 16 × {vücut, ortam, temiz}
int16, kontrol toplamı. Format `main/steteskop_main.c` başında; `protokol.py` ve
`web/steteskop_monitor.html` buna göre yazılmıştır, üçü birlikte değişir.

## 3. Kapsam (v1 — dönem projesi)

Mevcut ve korunacak:
- Çift mikrofon yakalama, DSP zinciri, 3 kip, NLMS/RLS, BPM, paket akışı, komutlar.
- Web monitörü (canlı iz, WAV analizi, dinleme, etiketli kayıt) ve Python araçları.

Bu dönem eklenecek:
- Donanımda doğrulama: `idf.py build flash`, CPU yükü, akustik fantom ile ölçüm raporu.
- BLE akışı: aynı paket formatı, web monitörüne Web Bluetooth bağlantısı.
- Kayıtların hekime iletilmesi (indirilen zip'in paylaşılması).

## 4. Kapsam dışı (v1'de açıkça YAPILMAYACAKLAR)

1. Yapay zekâ ile üfürüm/anomali tespiti, hastalık tahmini (kayıtlar ileride bunun veri seti olacak).
2. Bulut sunucusu, HBYS entegrasyonu, kullanıcı hesabı / giriş.
3. Batarya devresi, PCB ve son kullanıcı kasası (v1 breadboard + USB besleme).
4. Yerel (native) iOS/Android uygulaması — v1'de arayüz web monitörüdür.
5. CE / MDR sertifikası; cihaz tanı koymaz, “tanı aracı” iddiası yoktur.
6. Hasta kimlik bilgisi (ad, TC no vb.) — hiçbir ekranda ve dosyada böyle bir alan yok.

## 5. Kullanıcı hikâyeleri ve kabul kriterleri

`[otomatik]` = `tests/test_kabul.c` ile bilgisayarda doğrulanır.
`[cihazda]` = donanımla, elle ölçülür; sonuç docs/OLCUMLER.md'ye yazılır.

### US-1 · Gürültüde net dinleme
*Bir paramedik olarak, seyir hâlindeki ambulansta kalp sesini duyabilmek istiyorum;
böylece ambulansı durdurmadan triyaj kararı verebilirim.*

Senaryo: kalp benzeri sinyal (72 BPM) + bilinmeyen bir kapsül sızıntı yolundan vücut
mikrofonuna giren motor gürültüsü, giriş SNR ≈ −10 dB; ilk 8 s yakınsama hariç.

- **KK-1.1** `[otomatik]` NLMS ile kalp bandı SNR'ı, ANC kapalıya göre **≥ 10 dB** iyileşir.
- **KK-1.2** `[otomatik]` NLMS çıkışı ile yalnız-kalp çıkışı arasındaki korelasyon **≥ 0.90** (kalp sesi silinmez).
- **KK-1.3** `[otomatik]` RLS ile aynı iyileşme **≥ 10 dB**.
- **KK-1.4** `[otomatik]` NLMS ve RLS 60 s sessiz girişte kararlıdır (NaN/Inf yok).
- **KK-1.5** `[cihazda]` Akustik fantomda, 85 dB(A) ambulans gürültüsü altında `analiz.py` ile ölçülen
  gürültü azalması **≥ 10 dB**; ölçüm öncesi izolasyon **≥ 20 dB** olmalı (değilse önce donanım düzeltilir).
- **KK-1.6** `[cihazda]` `USE_DAC=1` iken mikrofondan kulaklığa gecikme **< 10 ms** (osiloskop);
  pakette CPU yükü **< %50**.

### US-2 · Dinleme kipleri
*Bir acil hekimi olarak, kalp ve akciğer seslerini ayrı bantlarda dinlemek istiyorum;
böylece motor uğultusu ve konuşma dikkatimi dağıtmaz.*

- **KK-2.1** `[otomatik]` Kalp kipi: 100 Hz **±3 dB** içinde geçer.
- **KK-2.2** `[otomatik]` Kalp kipi: 600 Hz en az **20 dB** bastırılır.
- **KK-2.3** `[otomatik]` Akciğer kipi: 400 Hz **±3 dB** içinde geçer.
- **KK-2.4** `[otomatik]` Akciğer kipi: 30 Hz en az **20 dB** bastırılır.
- **KK-2.5** `[cihazda]` Web monitöründe Kalp/Akciğer/Geniş düğmesine basılınca bir sonraki
  paketlerde kip alanı değişir.

### US-3 · Canlı izleme ve kalp hızı
*Bir paramedik olarak, sesi ekranda canlı görmek ve kalp hızını okumak istiyorum;
böylece dinlerken ritmi de değerlendirebilirim.*

- **KK-3.1** `[otomatik]` 72 BPM'lik sinyalde 15 s sonra BPM **72 ± 3**.
- **KK-3.2** `[cihazda]` USB ile 60 s akışta web monitörünün kayıp paket sayacı **< %1**.
- **KK-3.3** `[cihazda, yapılacak]` BLE ile aynı akış, kayıp **< %1**.

### US-4 · Kayıt ve konsültasyon
*Bir paramedik olarak, şüpheli bir sesi kaydedip hastanedeki hekime göndermek istiyorum;
böylece hasta varmadan uzman görüşü alınabilir.*

- **KK-4.1** `[cihazda]` Web monitöründe “Kayıt ve etiket” zip'i 3 WAV + `bilgi.json` içerir ve
  `analiz.py` bu kaydı hatasız açar.
- **KK-4.2** `[cihazda]` Dosya adı yalnızca tarih-saattir (`YYYY-MM-DD_HH-MM-SS_...`); dosyalarda
  kişisel veri alanı yoktur (KVKK).
- **KK-4.3** `[yapılacak]` Kayıt, telefondan paylaşım menüsüyle hekime gönderilebilir.

## 6. Dikey dilimler

| Dilim | Kullanıcıya görünen sonuç | Kriterler | Durum |
|---|---|---|---|
| 1 | İki mikrofon, USB akışı, Python/web monitöründe canlı iz | KK-3.2 | Tamam |
| 2 | DSP zinciri: 3 kip, NLMS/RLS, soft-gate, BPM | KK-1.1–1.4, 2.1–2.4, 3.1 | Testler yeşil |
| 3 | Donanımda doğrulama ve 85 dB ölçüm raporu | KK-1.5, 1.6, 2.5 | Sıradaki |
| 4 | BLE akışı + web monitörüne Web Bluetooth | KK-3.3 | Planlandı |
| 5 | Kayıt paylaşımı ve kasa prototipi | KK-4.1–4.3 | Planlandı |

## 7. Uçtan uca doğrulama

1. `tests/test_kabul` → `10 test, 0 kalan`.
2. `idf.py build flash`; web monitörünü Chrome'da aç, USB ile bağlan. Masaya vurma ortam
   kanalında görünür, temiz kanalda bastırılır; BPM ve CPU % akar.
3. Akustik fantom (kalp sesi jel pedden) + hoparlörden 85 dB(A) ambulans gürültüsü:
   20 s kayıt → `python analiz.py` → izolasyon, koherens, gürültü azalması docs/OLCUMLER.md'ye.

## 8. Açık kararlar

- **Kasa:** gerçek stetoskop başlığına montaj mı, 3D baskı gövde mi?
- **Mikrofon modeli:** PDM MEMS modülün tam parça adı (raporda yanlışlıkla INMP441 yazıyor; o I2S mikrofonu).
- **BLE bant genişliği:** paket 28 kB/s; yetmezse yalnız temiz kanal gönderilir (~8 kB/s).
- **Arayüz:** Web Bluetooth'lu web monitörü (Chrome/Android) mi, ayrıca mobil uygulama mı?
