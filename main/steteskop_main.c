/*
 * steteskop_main.c - ESP32-S3 Çift Mikrofonlu Dijital Steteskop
 *
 *  Çekirdek 1 (dsp_task) : PDM okuma -> dsp.c -> paket kuyruğu (+ opsiyonel DAC)
 *  Çekirdek 0 (tx_task)  : paketleri UART'a yaz, UART'tan komut oku
 *
 *  DSP hiçbir zaman UART'ı beklemez: kuyruk dolarsa paket atılır ve
 *  bir sonraki pakette "DROP" bayrağı kalkar (eski kodda UART tıkanınca
 *  I2S DMA taşıyor ve örnekler sessizce kayboluyordu).
 *
 *  Paket formatı (113 bayt, 4 ms = 16 örnek @ 4 kHz), little-endian:
 *    0  0xA5  1  0x5A  2 seq  3 mod  4 bayraklar  5 kapı(0-255)  6 CPU %
 *    7 BPM güveni(0-255)  8-9 BPM*10  10-11 ANC dB*10 (int16)
 *    12-13 mu*10000  14 L  15 n(=16)
 *    16.. n x {vücut, ortam, temiz} int16
 *    son bayt: bayt[2..son-1] toplamı & 0xFF
 *  bayraklar: b0 ANC, b1 KAPI, b2 AGC, b3 I2S taşma, b4 kuyruk düşmesi, b5 giriş kırpılma, b6 RLS
 *
 *  UART komutları (tek karakter): 1 kalp, 2 akciğer, 3 geniş,
 *    a ANC aç/kapa, g kapı aç/kapa, c AGC aç/kapa, + / - mu, l L(16/32/64), r filtre sıfırla,
 *    m algoritma NLMS <-> RLS
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/i2s_pdm.h"
#include "driver/i2s_std.h"
#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "dsp.h"

/* ======================= DONANIM AYARLARI ======================= */
#define PDM_CLK_PIN        4
#define PDM_DAT_PIN        5
/* SEL pini GND olan mikrofon SOL, 3V3 olan SAĞ kanala düşer.
   Eski kodla aynı eşleme: [0]=ortam, [1]=vücut. Ters ise 0/1'i değiştirin. */
#define CH_BODY            1
#define CH_REF             0

#define USE_DAC            0       /* PCM5102A bağlanınca 1 yapın            */
#define DAC_BCK_PIN        15
#define DAC_WS_PIN         16
#define DAC_DOUT_PIN       17      /* PCM5102A: SCK=GND, FMT=GND, XSMT=3V3   */

/* Veri İKİ yoldan birden gönderilir; kart hangi USB girişinden bağlıysa o çalışır:
   - UART0 (GPIO43/44): kart üzerindeki USB-UART çipi (CP210x/CH340) olan "UART" girişi
   - USB-Serial/JTAG  : çipin kendi USB'si ("USB" girişi veya tek girişli kartlar) */
#define STREAM_UART        UART_NUM_0
#define STREAM_BAUD        1000000
#define RAW_TX_GAIN        16.0f   /* vücut/ortam kanalları kayıt için *16   */

#if USE_DAC
#define DMA_FRAMES         32      /* 2 ms blok: uçtan uca gecikme < 10 ms hedefi */
#else
#define DMA_FRAMES         64      /* 4 ms blok (yalnız UART akışı)               */
#endif
#define PKT_N              16      /* 16 örnek @4 kHz = 4 ms / paket         */
#define PKT_SIZE           (16 + PKT_N * 6 + 1)
#define PKT_QUEUE_LEN      64      /* 256 ms tampon                          */

static const char *TAG = "steteskop";

typedef struct { uint8_t b[PKT_SIZE]; } pkt_t;

static i2s_chan_handle_t rx_handle;
#if USE_DAC
static i2s_chan_handle_t tx_handle;
#endif
static QueueHandle_t pkt_q, cmd_q;
static volatile uint32_t i2s_ovf_count;
static dsp_state_t dsp;            /* büyük yapı: yığında değil, statik */

/* ---------------------------------------------------------------- */
static IRAM_ATTR bool on_rx_ovf(i2s_chan_handle_t h, i2s_event_data_t *e, void *ctx)
{
    i2s_ovf_count++;
    return false;
}

static void i2s_rx_init(void)
{
    i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    cc.dma_desc_num  = 6;              /* 6 x 4 ms = 24 ms güvenlik payı      */
    cc.dma_frame_num = DMA_FRAMES;     /* düşük gecikme: okuma 4 ms'de döner  */
    ESP_ERROR_CHECK(i2s_new_channel(&cc, NULL, &rx_handle));

    i2s_pdm_rx_config_t pc = {
        .clk_cfg  = I2S_PDM_RX_CLK_DEFAULT_CONFIG(DSP_FS_IN),
        .slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = { .clk = PDM_CLK_PIN, .din = PDM_DAT_PIN },
    };
    ESP_ERROR_CHECK(i2s_channel_init_pdm_rx_mode(rx_handle, &pc));

    i2s_event_callbacks_t cbs = { .on_recv_q_ovf = on_rx_ovf };
    ESP_ERROR_CHECK(i2s_channel_register_event_callback(rx_handle, &cbs, NULL));
    ESP_ERROR_CHECK(i2s_channel_enable(rx_handle));
}

#if USE_DAC
static void i2s_tx_init(void)
{
    i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
    cc.dma_desc_num  = 2;              /* gecikmeyi düşük tut: 2 x 4 ms       */
    cc.dma_frame_num = DMA_FRAMES;
    cc.auto_clear    = true;           /* veri yetişmezse sessizlik, cızırtı değil */
    ESP_ERROR_CHECK(i2s_new_channel(&cc, &tx_handle, NULL));
    i2s_std_config_t sc = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(DSP_FS_IN),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = { .mclk = I2S_GPIO_UNUSED, .bclk = DAC_BCK_PIN, .ws = DAC_WS_PIN,
                      .dout = DAC_DOUT_PIN, .din = I2S_GPIO_UNUSED },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_handle, &sc));
    ESP_ERROR_CHECK(i2s_channel_enable(tx_handle));
}

/* 4 kHz -> 16 kHz: sıfır ekleme + 4. derece 1.6 kHz LPF (x4 kazanç) */
static biquad_t interp[2];
static void interp_init(void)
{
    const float q[2] = { 0.54119610f, 1.30656296f };
    for (int i = 0; i < 2; i++) {
        float w0 = 2.0f * (float)M_PI * 1600.0f / DSP_FS_IN, cw = cosf(w0), al = sinf(w0) / (2 * q[i]);
        float a0 = 1 + al;
        interp[i] = (biquad_t){ (1 - cw) / 2 / a0, (1 - cw) / a0, (1 - cw) / 2 / a0,
                                -2 * cw / a0, (1 - al) / a0, 0, 0 };
    }
}
static inline float bq(biquad_t *b, float x)
{
    float y = b->b0 * x + b->z1;
    b->z1 = b->b1 * x - b->a1 * y + b->z2;
    b->z2 = b->b2 * x - b->a2 * y;
    return y;
}
#endif

static inline int16_t sat16(float v)
{
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)lrintf(v);
}

static void apply_cmd(char c)
{
    switch (c) {
    case '1': dsp_set_mode(&dsp, DSP_MODE_KALP);    break;
    case '2': dsp_set_mode(&dsp, DSP_MODE_AKCIGER); break;
    case '3': dsp_set_mode(&dsp, DSP_MODE_GENIS);   break;
    case 'a': dsp.anc_enable  = !dsp.anc_enable;  break;
    case 'g': dsp.gate_enable = !dsp.gate_enable; break;
    case 'c': dsp.agc_enable  = !dsp.agc_enable;  break;
    case '+': dsp.nlms_mu = fminf(dsp.nlms_mu * 1.5f, 0.5f);   break;
    case '-': dsp.nlms_mu = fmaxf(dsp.nlms_mu / 1.5f, 0.001f); break;
    case 'l': dsp.nlms_L = dsp.nlms_L >= 64 ? 16 : dsp.nlms_L * 2; dsp_reset_nlms(&dsp); break;
    case 'r': dsp_reset_nlms(&dsp); break;
    case 'm': dsp.anc_algo = !dsp.anc_algo; dsp_reset_nlms(&dsp); break;
    default: break;
    }
}

/* ---------------------------------------------------------------- */
static void dsp_task(void *arg)
{
    static int16_t raw[DMA_FRAMES * 2];
    static float fb[DMA_FRAMES], fr[DMA_FRAMES];
    static float ob[DMA_FRAMES / DSP_DECIM], orf[DMA_FRAMES / DSP_DECIM], oc[DMA_FRAMES / DSP_DECIM];
#if USE_DAC
    static int16_t dac[DMA_FRAMES * 2];
#endif
    pkt_t pkt;
    int fill = 0;
    uint8_t seq = 0, sticky = 0;
    uint32_t last_ovf = 0, last_clip = 0;
    int64_t busy_us = 0, win_start = esp_timer_get_time();
    uint8_t cpu_pct = 0;

    const float k = 1.0f / 32768.0f;

    for (;;) {
        size_t got = 0;
        if (i2s_channel_read(rx_handle, raw, sizeof(raw), &got, portMAX_DELAY) != ESP_OK) continue;
        int64_t t0 = esp_timer_get_time();

        char c;
        while (xQueueReceive(cmd_q, &c, 0) == pdTRUE) apply_cmd(c);

        int frames = got / (2 * sizeof(int16_t));
        for (int i = 0; i < frames; i++) {
            fb[i] = raw[2 * i + CH_BODY] * k;
            fr[i] = raw[2 * i + CH_REF]  * k;
        }
        int n = dsp_process_block(&dsp, fb, fr, frames, ob, orf, oc);

#if USE_DAC
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < DSP_DECIM; j++) {
                float v = (j == 0) ? oc[i] * DSP_DECIM : 0.0f;
                v = bq(&interp[1], bq(&interp[0], v));
                int16_t s = sat16(v * 32767.0f);
                dac[2 * (i * DSP_DECIM + j)] = s;
                dac[2 * (i * DSP_DECIM + j) + 1] = s;
            }
        }
        size_t wr;
        i2s_channel_write(tx_handle, dac, n * DSP_DECIM * 2 * sizeof(int16_t), &wr, pdMS_TO_TICKS(2));
#endif

        if (i2s_ovf_count != last_ovf)        { sticky |= 1 << 3; last_ovf = i2s_ovf_count; }
        if (dsp.in_clip_count != last_clip)   { sticky |= 1 << 5; last_clip = dsp.in_clip_count; }

        for (int i = 0; i < n; i++) {
            int16_t *d = (int16_t *)&pkt.b[16];
            float vb = ob[i] * RAW_TX_GAIN * 32767.0f, vr = orf[i] * RAW_TX_GAIN * 32767.0f;
            if (fabsf(vb) > 32767.0f || fabsf(vr) > 32767.0f) sticky |= 1 << 5;
            d[fill * 3 + 0] = sat16(vb);
            d[fill * 3 + 1] = sat16(vr);
            d[fill * 3 + 2] = sat16(oc[i] * 32767.0f);
            if (++fill < PKT_N) continue;
            fill = 0;

            uint8_t *h = pkt.b;
            uint16_t bpm10 = (uint16_t)lrintf(dsp.bpm * 10.0f);
            int16_t  anc10 = (int16_t)lrintf(dsp_anc_reduction_db(&dsp) * 10.0f);
            uint16_t mu4   = (uint16_t)lrintf(dsp.nlms_mu * 10000.0f);
            h[0] = 0xA5; h[1] = 0x5A; h[2] = seq++; h[3] = (uint8_t)dsp.mode;
            h[4] = (dsp.anc_enable ? 1 : 0) | (dsp.gate_enable ? 2 : 0) | (dsp.agc_enable ? 4 : 0) |
                   (dsp.anc_algo ? 0x40 : 0) | sticky;
            h[5] = (uint8_t)lrintf(dsp.gate_gain * 255.0f);
            h[6] = cpu_pct;
            h[7] = (uint8_t)lrintf(fminf(fmaxf(dsp.bpm_conf, 0.0f), 1.0f) * 255.0f);
            memcpy(&h[8], &bpm10, 2); memcpy(&h[10], &anc10, 2); memcpy(&h[12], &mu4, 2);
            h[14] = (uint8_t)dsp.nlms_L; h[15] = PKT_N;
            uint8_t sum = 0;
            for (int j = 2; j < PKT_SIZE - 1; j++) sum += h[j];
            h[PKT_SIZE - 1] = sum;

            if (xQueueSend(pkt_q, &pkt, 0) == pdTRUE) sticky = 0;
            else sticky |= 1 << 4;          /* UART yetişemedi: paket atıldı, DSP devam */
        }

        int64_t t1 = esp_timer_get_time();
        busy_us += t1 - t0;
        if (t1 - win_start >= 1000000) {      /* saniyelik CPU yükü */
            cpu_pct = (uint8_t)(busy_us * 100 / (t1 - win_start));
            busy_us = 0; win_start = t1;
        }
    }
}

static void push_cmds(const uint8_t *rx, int n)
{
    for (int i = 0; i < n; i++) {
        char c = (char)rx[i];
        if (c != '\r' && c != '\n') xQueueSend(cmd_q, &c, 0);
    }
}

static void tx_task(void *arg)
{
    pkt_t pkt;
    uint8_t rx[16];
    for (;;) {
        if (xQueueReceive(pkt_q, &pkt, pdMS_TO_TICKS(20)) == pdTRUE) {
            uart_write_bytes(STREAM_UART, pkt.b, PKT_SIZE);
            /* bilgisayar portu açmamışsa tampon dolar; beklemeden geç (DSP etkilenmez) */
            usb_serial_jtag_write_bytes(pkt.b, PKT_SIZE, 0);
        }
        push_cmds(rx, uart_read_bytes(STREAM_UART, rx, sizeof(rx), 0));
        push_cmds(rx, usb_serial_jtag_read_bytes(rx, sizeof(rx), 0));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Dijital steteskop basliyor (fs=%d Hz, isleme=%d Hz)", DSP_FS_IN, DSP_FS);

    dsp_init(&dsp, DSP_MODE_KALP);
    pkt_q = xQueueCreate(PKT_QUEUE_LEN, sizeof(pkt_t));
    cmd_q = xQueueCreate(16, sizeof(char));

    ESP_ERROR_CHECK(uart_driver_install(STREAM_UART, 256, 8192, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_set_baudrate(STREAM_UART, STREAM_BAUD));
    usb_serial_jtag_driver_config_t ujc = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    ujc.tx_buffer_size = 8192;
    ujc.rx_buffer_size = 256;
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&ujc));

    i2s_rx_init();
#if USE_DAC
    interp_init();
    i2s_tx_init();
#endif

    /* Bundan sonra UART yalnızca ikili veri taşır; log satırları paketleri bozmasın */
    ESP_LOGI(TAG, "Akis basliyor (UART0 %d baud + USB-Serial/JTAG). Loglar kapatiliyor.", STREAM_BAUD);
    vTaskDelay(pdMS_TO_TICKS(50));
    esp_log_level_set("*", ESP_LOG_NONE);

    xTaskCreatePinnedToCore(dsp_task, "dsp", 6144, NULL, configMAX_PRIORITIES - 2, NULL, 1);
    xTaskCreatePinnedToCore(tx_task,  "tx",  4096, NULL, 5, NULL, 0);
}
