# Proje
AcoustiCare: ESP32-S3 + iki PDM MEMS mikrofonlu, gürültü engellemeli dijital stetoskop.
Kapsam, kabul kriterleri (KK-x.y) ve dilimler: @SPEC.md · Ölçüm geçmişi ve donanım: @docs/TEKNIK_NOTLAR.md

# Komutlar
gcc -O2 -Imain tests/test_kabul.c main/dsp.c -lm -o tests/test_kabul && tests/test_kabul   # kabul testleri, cihazsız
idf.py set-target esp32s3 && idf.py build flash     # ESP-IDF v5.5.3, port COM6
python analiz.py --tara                             # son kaydı analiz et
web/steteskop_monitor.html                          # Chrome/Edge ile aç (Web Serial)

# Kurallar
- `main/dsp.c` saf C kalır: ESP-IDF, FreeRTOS, I2S, UART başlığı oraya GİRMEZ (PC'de derlenmesi şart).
- DSP'yi değiştirirsen `analiz.py` ve web monitöründeki ikizleri de aynı şekilde değiştir; korelasyon 1.0 kalmalı.
- Paket formatı üç yerde: `steteskop_main.c`, `protokol.py`, web monitörü. Biri değişirse üçü birlikte.
- Kanallar: CH_BODY 1 (SEL=3V3), CH_REF 0 (SEL=GND). Değiştirme.
- DSP döngüsünde malloc, printf, bekleme yok; DSP hiçbir zaman UART'ı beklemez.
- Her yeni KK önce `tests/test_kabul.c`'de başarısız bir testle başlar; testler geçmeden "bitti" deme.
- Test eşiklerini gevşetme. Eşik yanlışsa önce SPEC.md'yi değiştir ve bana sor.
- Hasta kimlik bilgisi tutan alan, değişken veya dosya adı ekleme (KVKK).

# Bilinen tuzaklar
- `idf.py monitor` kullanma: akış ikili, portu Python/web monitörü kullanır (aynı anda tek program).
- RLS dar bantta float32'de bozulur; bu yüzden geniş bantta adapte olup kip filtresi SONRA uygulanır.
- Gerçek kayıtlarda sınırı algoritma değil mikrofon izolasyonu belirliyor (docs/TEKNIK_NOTLAR.md); önce izolasyonu ölç.
