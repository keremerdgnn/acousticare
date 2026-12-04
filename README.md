# AcoustiCare — Gürültü Engellemeli Dijital Stetoskop

BİL 4009 Yazılım Gereksinim Analizi dönem projesi · Kerem Aziz Erdoğan (230603021) · Güz 2026

Acil sağlık personeli için ESP32-S3 tabanlı, iki PDM mikrofonlu, NLMS adaptif gürültü
engellemeli dijital stetoskop. Kalp hızını ölçer, sesi kaydeder ve web arayüzünde canlı gösterir.

| Belge | İçerik |
|---|---|
| [SPEC.md](SPEC.md) | Ne yapılacak, ne yapılmayacak; 4 kullanıcı hikâyesi, 17 kabul kriteri, dikey dilimler |
| [CLAUDE.md](CLAUDE.md) | Kodlama ajanının her oturumda okuduğu komutlar ve kurallar |
| [docs/TEKNIK_NOTLAR.md](docs/TEKNIK_NOTLAR.md) | Firmware ayrıntıları, ölçüm geçmişi, algoritma karşılaştırması, donanım |

## Klasörler
```
main/        ESP32-S3 firmware (ESP-IDF): dsp.c/.h saf C DSP çekirdeği, steteskop_main.c donanım
tests/       test_kabul.c — SPEC.md kabul kriterlerinin otomatik testleri (cihazsız)
tools/       dsp_host_test.c, ANC karşılaştırma betikleri
web/         steteskop_monitor.html — tarayıcıda canlı izleme, WAV analizi, kayıt
*.py         analiz.py, canli_ekran.py, ses_kaydedici.py, protokol.py
docs/        teknik notlar ve görseller
```

## Hızlı başlangıç
```
# 1) Kabul testleri (ESP32 gerekmez)
gcc -O2 -Imain tests/test_kabul.c main/dsp.c -lm -o tests/test_kabul
tests/test_kabul            # beklenen: "10 test, 0 kalan"

# 2) Firmware (ESP-IDF terminali)
idf.py set-target esp32s3
idf.py build flash

# 3) Canlı izleme: web/steteskop_monitor.html dosyasını Chrome veya Edge ile aç → "USB ile bağlan"
```

## Durum
| Dilim | Sonuç | Durum |
|---|---|---|
| 1 | İki mikrofon, USB akışı, web monitörü | Tamam |
| 2 | DSP zinciri: 3 kip, NLMS/RLS, soft-gate, BPM | Testler yeşil (10/10) |
| 3 | Donanımda doğrulama, 85 dB ölçüm raporu | Sıradaki |
| 4 | BLE akışı, Web Bluetooth | Planlandı |
| 5 | Kayıt paylaşımı, kasa prototipi | Planlandı |
