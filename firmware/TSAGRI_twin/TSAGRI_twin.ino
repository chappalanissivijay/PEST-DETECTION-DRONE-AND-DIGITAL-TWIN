/* Edge Impulse TSAGRI on MaTouch ESP32-S3 SPI IPS 2.8" (ST7789V) + OV3660
 * ---- Webots digital-twin edition ------------------------------------------
 *
 * Same live camera preview + FOMO inference + on-screen results as your
 * original sketch, plus a binary USB protocol so a Webots drone simulation can:
 *
 *   LIVE mode (default): the board streams the 96x96 RGB888 frame the model saw
 *                        and the detection result to the PC after every inference.
 *   HIL  mode          : the PC sends 96x96 frames from the simulated drone camera;
 *                        the board runs the real model on them and replies with the
 *                        result (hardware-in-the-loop). The frame is shown on the IPS.
 *
 * Packet format (both directions, little-endian):
 *   0xA5 0x5A | type:u8 | len:u32 | payload[len] | fletcher16(payload):u16
 *   ESP32->PC  0x01 FRAME  seq:u32 w:u16 h:u16 rgb888[]
 *              0x02 RESULT JSON {"seq","src","dsp","cls","od","dets":[{"l","v","x","y","w","h"}]}
 *              0x03 HELLO  JSON {"fw","w","h","od","mode","labels":[...]}
 *   PC->ESP32  0x10 HIL_FRAME seq:u32 w:u16 h:u16 rgb888[]
 *              0x11 SET_MODE  u8 (0 live, 1 hil)
 *              0x12 PING
 * Plain text printed on Serial is ignored by the PC parser, so debugging prints are safe.
 *
 * Arduino IDE settings (as before):
 *   Board "ESP32S3 Dev Module", PSRAM "OPI PSRAM", Flash 16MB,
 *   Partition "16M Flash (3MB APP/9.9MB FATFS)", ESP32 Arduino core 2.0.x
 *   USB CDC On Boot: "Enabled" if you plug into the ESP32-S3 native USB port
 *   (fast, baud rate ignored). If your cable goes through a USB-UART bridge,
 *   TWIN_BAUD below is used - keep it in sync with --baud in Webots.
 *
 * Libraries: TSAGRI_inferencing (your Edge Impulse export), GFX_Library_for_Arduino 1.3.1
 */

/* Includes ---------------------------------------------------------------- */
#include <TSAGRI_inferencing.h>
#include "edge-impulse-sdk/dsp/image/image.hpp"
#include "esp_camera.h"
#include <Arduino_GFX_Library.h>
#include "esp_heap_caps.h"

/* ---- Twin link settings ------------------------------------------------- */
#define TWIN_BAUD              2000000  // only matters through a USB-UART bridge
#define TWIN_SEND_FRAME_EVERY  1        // LIVE: send the 96x96 frame with every Nth result (0 = never)
#define TWIN_TEXT_LOG          0        // 1 = also print human-readable predictions
#define TWIN_FW_NAME           "tsagri-twin/1.0"

enum : uint8_t {
    PKT_FRAME = 0x01, PKT_RESULT = 0x02, PKT_HELLO = 0x03,
    PKT_HIL_FRAME = 0x10, PKT_SET_MODE = 0x11, PKT_PING = 0x12,
};
enum TwinMode : uint8_t { MODE_LIVE = 0, MODE_HIL = 1 };

/* -------------------------------------------------------------------------
 *  Route large Edge Impulse allocations to PSRAM (unchanged from your sketch).
 * ------------------------------------------------------------------------- */
#define EI_PSRAM_THRESHOLD 8192

void *ei_malloc(size_t size) {
    void *p = nullptr;
    if (size >= EI_PSRAM_THRESHOLD && psramFound()) {
        p = heap_caps_aligned_alloc(16, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (p == nullptr) {
        p = heap_caps_aligned_alloc(16, size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    return p;
}

void *ei_calloc(size_t nitems, size_t size) {
    size_t total = nitems * size;
    void *p = ei_malloc(total);
    if (p != nullptr) memset(p, 0, total);
    return p;
}

void ei_free(void *ptr) { heap_caps_free(ptr); }

/* ---- OV3660 camera pins (MaTouch ESP32-S3 SPI IPS 2.8") ----------------- */
#define PWDN_GPIO_NUM   -1
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM    9
#define SIOD_GPIO_NUM   39
#define SIOC_GPIO_NUM   38
#define Y9_GPIO_NUM     46
#define Y8_GPIO_NUM      3
#define Y7_GPIO_NUM      8
#define Y6_GPIO_NUM     16
#define Y5_GPIO_NUM      6
#define Y4_GPIO_NUM      4
#define Y3_GPIO_NUM      5
#define Y2_GPIO_NUM      7
#define VSYNC_GPIO_NUM  11
#define HREF_GPIO_NUM   10
#define PCLK_GPIO_NUM   17

/* ---- ST7789V IPS display pins ------------------------------------------- */
#define TFT_BLK   48
#define TFT_RES   -1
#define TFT_CS    15
#define TFT_MOSI  13
#define TFT_MISO  12
#define TFT_SCLK  14
#define TFT_DC    21

#define DISP_W    240
#define DISP_H    320
#define CAM_W     240
#define CAM_H     240
#define PANEL_Y   240
#define PANEL_H   (DISP_H - PANEL_Y)

Arduino_ESP32SPI *bus = new Arduino_ESP32SPI(TFT_DC, TFT_CS, TFT_SCLK, TFT_MOSI, TFT_MISO, HSPI, true);
Arduino_GFX      *gfx = new Arduino_ST7789(bus, TFT_RES, 0 /* rotation */, true /* IPS */);

static camera_config_t camera_config = {
    .pin_pwdn     = PWDN_GPIO_NUM,
    .pin_reset    = RESET_GPIO_NUM,
    .pin_xclk     = XCLK_GPIO_NUM,
    .pin_sscb_sda = SIOD_GPIO_NUM,
    .pin_sscb_scl = SIOC_GPIO_NUM,
    .pin_d7 = Y9_GPIO_NUM,
    .pin_d6 = Y8_GPIO_NUM,
    .pin_d5 = Y7_GPIO_NUM,
    .pin_d4 = Y6_GPIO_NUM,
    .pin_d3 = Y5_GPIO_NUM,
    .pin_d2 = Y4_GPIO_NUM,
    .pin_d1 = Y3_GPIO_NUM,
    .pin_d0 = Y2_GPIO_NUM,
    .pin_vsync = VSYNC_GPIO_NUM,
    .pin_href  = HREF_GPIO_NUM,
    .pin_pclk  = PCLK_GPIO_NUM,
    .xclk_freq_hz = 20000000,
    .ledc_timer   = LEDC_TIMER_0,
    .ledc_channel = LEDC_CHANNEL_0,
    .pixel_format = PIXFORMAT_RGB565,
    .frame_size   = FRAMESIZE_240X240,
    .jpeg_quality = 12,
    .fb_count     = 2,
    .fb_location  = CAMERA_FB_IN_PSRAM,
    .grab_mode    = CAMERA_GRAB_WHEN_EMPTY,
};

/* Private variables ------------------------------------------------------- */
static bool      debug_nn       = false;
static bool      is_initialised = false;
static uint8_t  *ei_buf         = nullptr;   // 96x96 RGB888 fed to the classifier
static uint16_t *hil_disp       = nullptr;   // 240x240 RGB565 for showing HIL frames
static TwinMode  g_mode         = MODE_LIVE;
static uint32_t  live_seq       = 0;

/* HIL receive state */
#define RX_MAX (8 + EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT * 3 + 64)
static uint8_t  *rx_payload  = nullptr;
static volatile bool hil_ready = false;
static uint32_t  hil_seq     = 0;
static uint32_t  hil_last_ms = 0;

static const float SCALE_X = (float)CAM_W / (float)EI_CLASSIFIER_INPUT_WIDTH;
static const float SCALE_Y = (float)CAM_H / (float)EI_CLASSIFIER_INPUT_HEIGHT;

/* Function prototypes ----------------------------------------------------- */
bool ei_camera_init(void);
void ei_camera_deinit(void);
bool ei_camera_capture_and_show(void);
static int  ei_camera_get_data(size_t offset, size_t length, float *out_ptr);
static void draw_panel(ei_impulse_result_t *result);
static void twin_poll(void);
static void twin_send_hello(void);
static void twin_send_frame(uint32_t seq);
static void twin_send_result(uint32_t seq, const char *src, ei_impulse_result_t *r);
static void show_hil_frame(void);
static void run_and_report(uint32_t seq, const char *src, bool send_frame);

/* =========================================================================
 *  Packet helpers
 * ========================================================================= */
struct Fletcher16 {
    uint32_t s1 = 0, s2 = 0;
    void add(const uint8_t *d, size_t n) {
        while (n) {
            size_t blk = n > 359 ? 359 : n;
            n -= blk;
            while (blk--) { s1 += *d++; s2 += s1; }
            s1 %= 255; s2 %= 255;
        }
    }
    uint16_t get() const { return (uint16_t)((s2 << 8) | s1); }
};

static void twin_write(const uint8_t *p, size_t n) {
    uint32_t t0 = millis();
    while (n) {
        size_t w = Serial.write(p, n);
        p += w; n -= w;
        if (w == 0) {
            if (millis() - t0 > 600) return;   // host not reading: drop the rest
            delay(1);
        }
    }
}

/* send header + up to two payload chunks (avoids copying big frames) */
static void twin_send(uint8_t type, const uint8_t *a, size_t na, const uint8_t *b = nullptr, size_t nb = 0) {
    uint8_t hdr[7] = { 0xA5, 0x5A, type };
    uint32_t len = na + nb;
    memcpy(hdr + 3, &len, 4);
    Fletcher16 f;
    if (na) f.add(a, na);
    if (nb) f.add(b, nb);
    uint16_t ck = f.get();
    twin_write(hdr, 7);
    if (na) twin_write(a, na);
    if (nb) twin_write(b, nb);
    twin_write((const uint8_t *)&ck, 2);
}

static void twin_send_hello(void) {
    static char buf[1536];
    int n = snprintf(buf, sizeof(buf),
                     "{\"fw\":\"%s\",\"w\":%d,\"h\":%d,\"od\":%d,\"mode\":\"%s\",\"labels\":[",
                     TWIN_FW_NAME, EI_CLASSIFIER_INPUT_WIDTH, EI_CLASSIFIER_INPUT_HEIGHT,
                     EI_CLASSIFIER_OBJECT_DETECTION, g_mode == MODE_HIL ? "hil" : "live");
    for (uint16_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT && n < (int)sizeof(buf) - 64; i++) {
        n += snprintf(buf + n, sizeof(buf) - n, "%s\"%s\"", i ? "," : "",
                      ei_classifier_inferencing_categories[i]);
    }
    n += snprintf(buf + n, sizeof(buf) - n, "]}");
    twin_send(PKT_HELLO, (const uint8_t *)buf, n);
}

static void twin_send_frame(uint32_t seq) {
    uint8_t h[8];
    uint16_t w = EI_CLASSIFIER_INPUT_WIDTH, hh = EI_CLASSIFIER_INPUT_HEIGHT;
    memcpy(h, &seq, 4); memcpy(h + 4, &w, 2); memcpy(h + 6, &hh, 2);
    twin_send(PKT_FRAME, h, 8, ei_buf, (size_t)w * hh * 3);
}

static void twin_send_result(uint32_t seq, const char *src, ei_impulse_result_t *r) {
    static char buf[2048];
    int n = snprintf(buf, sizeof(buf), "{\"seq\":%lu,\"src\":\"%s\",\"dsp\":%d,\"cls\":%d,\"od\":%d,\"dets\":[",
                     (unsigned long)seq, src, r->timing.dsp, r->timing.classification,
                     EI_CLASSIFIER_OBJECT_DETECTION);
    int k = 0;
#if EI_CLASSIFIER_OBJECT_DETECTION == 1
    for (uint32_t i = 0; i < r->bounding_boxes_count && n < (int)sizeof(buf) - 128; i++) {
        ei_impulse_result_bounding_box_t bb = r->bounding_boxes[i];
        if (bb.value == 0) continue;
        n += snprintf(buf + n, sizeof(buf) - n,
                      "%s{\"l\":\"%s\",\"v\":%.3f,\"x\":%u,\"y\":%u,\"w\":%u,\"h\":%u}",
                      k++ ? "," : "", bb.label, bb.value, bb.x, bb.y, bb.width, bb.height);
    }
#else
    // classification model: report the top-1 label as a full-frame box
    int top_ix = 0; float top_val = 0.f;
    for (uint16_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
        if (r->classification[i].value > top_val) { top_val = r->classification[i].value; top_ix = i; }
    }
    n += snprintf(buf + n, sizeof(buf) - n, "{\"l\":\"%s\",\"v\":%.3f,\"x\":0,\"y\":0,\"w\":%d,\"h\":%d}",
                  ei_classifier_inferencing_categories[top_ix], top_val,
                  EI_CLASSIFIER_INPUT_WIDTH, EI_CLASSIFIER_INPUT_HEIGHT);
#endif
    n += snprintf(buf + n, sizeof(buf) - n, "]}");
    twin_send(PKT_RESULT, (const uint8_t *)buf, n);
}

/* ---- incremental receiver ---------------------------------------------- */
static void twin_handle_packet(uint8_t type, const uint8_t *p, uint32_t len) {
    switch (type) {
    case PKT_PING:
        twin_send_hello();
        break;
    case PKT_SET_MODE:
        if (len >= 1) {
            g_mode = p[0] ? MODE_HIL : MODE_LIVE;
            gfx->fillScreen(BLACK);
            twin_send_hello();
        }
        break;
    case PKT_HIL_FRAME: {
        if (len < 8) break;
        uint32_t seq; uint16_t w, h;
        memcpy(&seq, p, 4); memcpy(&w, p + 4, 2); memcpy(&h, p + 6, 2);
        if (w == 0 || h == 0 || len != 8u + (uint32_t)w * h * 3) break;
        const uint8_t *src = p + 8;
        const int IW = EI_CLASSIFIER_INPUT_WIDTH, IH = EI_CLASSIFIER_INPUT_HEIGHT;
        if (w == IW && h == IH) {
            memcpy(ei_buf, src, (size_t)IW * IH * 3);
        } else {  // nearest-neighbour resample to the model size
            for (int oy = 0; oy < IH; oy++) {
                int sy = (oy * h) / IH;
                for (int ox = 0; ox < IW; ox++) {
                    int sx = (ox * w) / IW;
                    memcpy(ei_buf + (oy * IW + ox) * 3, src + (sy * w + sx) * 3, 3);
                }
            }
        }
        hil_seq = seq;
        hil_ready = true;
        g_mode = MODE_HIL;   // receiving frames implies HIL
        break;
    }
    default:
        break;
    }
}

static void twin_poll(void) {
    static uint8_t  state = 0, hdr[5], ck[2];
    static uint32_t got = 0, plen = 0;
    static uint8_t  ptype = 0;

    while (Serial.available() > 0) {
        if (state == 3) {  // bulk payload read
            size_t want = plen - got;
            size_t n = Serial.read(rx_payload + got, want);
            got += n;
            if (got >= plen) { state = 4; got = 0; }
            continue;
        }
        int c = Serial.read();
        if (c < 0) break;
        switch (state) {
        case 0: if (c == 0xA5) state = 1; break;
        case 1: state = (c == 0x5A) ? 2 : (c == 0xA5 ? 1 : 0); got = 0; break;
        case 2:
            hdr[got++] = (uint8_t)c;
            if (got == 5) {
                ptype = hdr[0];
                memcpy(&plen, hdr + 1, 4);
                got = 0;
                if (plen > RX_MAX) { state = 0; }
                else state = plen ? 3 : 4;
            }
            break;
        case 4:
            ck[got++] = (uint8_t)c;
            if (got == 2) {
                Fletcher16 f;
                f.add(rx_payload, plen);
                uint16_t want = (uint16_t)(ck[0] | (ck[1] << 8));
                if (f.get() == want) twin_handle_packet(ptype, rx_payload, plen);
                state = 0; got = 0;
            }
            break;
        }
    }
}

/* ------------------------------------------------------------------------- */
void setup()
{
    Serial.setRxBufferSize(32768);          // a whole HIL frame fits in the RX buffer
    Serial.begin(TWIN_BAUD);
    Serial.println("Edge Impulse - TSAGRI live inference on MaTouch ESP32-S3 (twin edition)");

    pinMode(TFT_BLK, OUTPUT);
    digitalWrite(TFT_BLK, HIGH);

    gfx->begin();
    gfx->fillScreen(BLACK);
    gfx->setTextColor(WHITE);
    gfx->setTextSize(2);
    gfx->setCursor(6, 100);
    gfx->println("TSAGRI twin");
    gfx->setTextSize(1);
    gfx->setCursor(6, 130);
    gfx->println("Starting camera...");

    ei_buf     = (uint8_t *)ei_malloc(EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT * 3);
    rx_payload = (uint8_t *)ei_malloc(RX_MAX);
    hil_disp   = (uint16_t *)ei_malloc(CAM_W * CAM_H * 2);
    if (ei_buf == nullptr || rx_payload == nullptr || hil_disp == nullptr) {
        Serial.println("ERR: buffer allocation failed (is OPI PSRAM enabled?)");
        gfx->setCursor(6, 150);
        gfx->setTextColor(RED);
        gfx->println("No PSRAM buffer!");
        while (true) { delay(1000); }
    }

    if (ei_camera_init() == false) {
        // camera failure is not fatal any more: HIL mode still works
        Serial.println("Failed to initialize Camera! (HIL mode still available)");
        gfx->fillScreen(BLACK);
        gfx->setCursor(6, 120);
        gfx->setTextColor(RED);
        gfx->setTextSize(2);
        gfx->println("Camera init\n failed!");
        gfx->setTextSize(1);
        gfx->println(" waiting for HIL frames");
        g_mode = MODE_HIL;
    }

    Serial.printf("PSRAM found: %s, free PSRAM %u, arena %u\n", psramFound() ? "yes" : "NO",
                  (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
                  (unsigned)EI_CLASSIFIER_TFLITE_LARGEST_ARENA_SIZE);

    if (g_mode == MODE_LIVE) gfx->fillScreen(BLACK);
    twin_send_hello();
}

/* ------------------------------------------------------------------------- */
void loop()
{
    if (ei_sleep(1) != EI_IMPULSE_OK) return;

    twin_poll();

    if (g_mode == MODE_HIL) {
        if (!hil_ready) {
            if (millis() - hil_last_ms > 1500) {   // idle hint on the panel
                hil_last_ms = millis();
                gfx->fillRect(0, PANEL_Y, DISP_W, PANEL_H, BLACK);
                gfx->setTextSize(1);
                gfx->setTextColor(YELLOW);
                gfx->setCursor(4, PANEL_Y + 8);
                gfx->println("HIL: waiting for sim frames");
            }
            return;
        }
        hil_ready = false;
        hil_last_ms = millis();
        show_hil_frame();
        run_and_report(hil_seq, "hil", false);
        return;
    }

    // LIVE: own camera
    if (!ei_camera_capture_and_show()) {
        Serial.println("Failed to capture image");
        delay(50);
        return;
    }
    live_seq++;
    bool send_frame = TWIN_SEND_FRAME_EVERY > 0 && (live_seq % TWIN_SEND_FRAME_EVERY) == 0;
    run_and_report(live_seq, "live", send_frame);
}

static void run_and_report(uint32_t seq, const char *src, bool send_frame)
{
    ei::signal_t signal;
    signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
    signal.get_data     = &ei_camera_get_data;

    ei_impulse_result_t result = { 0 };
    EI_IMPULSE_ERROR err = run_classifier(&signal, &result, debug_nn);
    if (err != EI_IMPULSE_OK) {
        Serial.printf("ERR: Failed to run classifier (%d)\n", err);
        return;
    }

    if (send_frame) twin_send_frame(seq);
    twin_send_result(seq, src, &result);

#if TWIN_TEXT_LOG
    Serial.printf("\n[%s %lu] DSP %d ms, NN %d ms\n", src, (unsigned long)seq,
                  result.timing.dsp, result.timing.classification);
  #if EI_CLASSIFIER_OBJECT_DETECTION == 1
    for (uint32_t i = 0; i < result.bounding_boxes_count; i++) {
        ei_impulse_result_bounding_box_t bb = result.bounding_boxes[i];
        if (bb.value == 0) continue;
        Serial.printf("  %s (%.2f) [ x:%u y:%u w:%u h:%u ]\n", bb.label, bb.value, bb.x, bb.y, bb.width, bb.height);
    }
  #endif
#endif

    draw_panel(&result);
    // mode badge
    gfx->setTextSize(1);
    gfx->setTextColor(g_mode == MODE_HIL ? YELLOW : CYAN);
    gfx->setCursor(DISP_W - 30, PANEL_Y + 4);
    gfx->print(g_mode == MODE_HIL ? "HIL" : "LIVE");
}

/* Draw the 96x96 RGB888 HIL frame upscaled to the 240x240 live-view area. */
static void show_hil_frame(void)
{
    const int IW = EI_CLASSIFIER_INPUT_WIDTH, IH = EI_CLASSIFIER_INPUT_HEIGHT;
    for (int y = 0; y < CAM_H; y++) {
        int sy = (y * IH) / CAM_H;
        for (int x = 0; x < CAM_W; x++) {
            int sx = (x * IW) / CAM_W;
            const uint8_t *px = ei_buf + (sy * IW + sx) * 3;
            hil_disp[y * CAM_W + x] = ((px[0] & 0xF8) << 8) | ((px[1] & 0xFC) << 3) | (px[2] >> 3);
        }
    }
    gfx->draw16bitRGBBitmap(0, 0, hil_disp, CAM_W, CAM_H);
}

/* =========================================================================
 *  On-screen rendering of the inference result (unchanged)
 * ========================================================================= */
static void draw_panel(ei_impulse_result_t *result)
{
    gfx->fillRect(0, PANEL_Y, DISP_W, PANEL_H, BLACK);
    gfx->drawFastHLine(0, PANEL_Y, DISP_W, gfx->color565(40, 40, 40));

#if EI_CLASSIFIER_OBJECT_DETECTION == 1
    uint16_t line_y   = PANEL_Y + 4;
    int      shown    = 0;
    int      detected = 0;

    for (uint32_t i = 0; i < result->bounding_boxes_count; i++) {
        ei_impulse_result_bounding_box_t bb = result->bounding_boxes[i];
        if (bb.value == 0) continue;
        detected++;

        int dx = (int)(bb.x * SCALE_X);
        int dy = (int)(bb.y * SCALE_Y);
        int dw = (int)(bb.width  * SCALE_X);
        int dh = (int)(bb.height * SCALE_Y);
        int cx = dx + dw / 2;
        int cy = dy + dh / 2;

        gfx->drawRect(dx, dy, dw, dh, GREEN);
        gfx->fillCircle(cx, cy, 4, RED);
        gfx->drawCircle(cx, cy, 6, YELLOW);

        if (shown < 5) {
            gfx->setTextSize(1);
            gfx->setTextColor(GREEN);
            gfx->setCursor(4, line_y);
            gfx->printf("%s  %d%%", bb.label, (int)(bb.value * 100.0f));
            line_y += 12;
            shown++;
        }
    }

    if (detected == 0) {
        gfx->setTextSize(2);
        gfx->setTextColor(gfx->color565(120, 120, 120));
        gfx->setCursor(6, PANEL_Y + 20);
        gfx->println("No detections");
    }

    gfx->setTextSize(1);
    gfx->setTextColor(gfx->color565(150, 150, 150));
    gfx->setCursor(4, DISP_H - 10);
    gfx->printf("%d obj  %d ms", detected, result->timing.dsp + result->timing.classification);

#else
    int   top_ix  = 0;
    float top_val = 0.0f;
    for (uint16_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
        if (result->classification[i].value > top_val) {
            top_val = result->classification[i].value;
            top_ix  = i;
        }
    }
    gfx->setTextSize(2);
    gfx->setTextColor(GREEN);
    gfx->setCursor(4, PANEL_Y + 4);
    gfx->println(ei_classifier_inferencing_categories[top_ix]);
    gfx->setTextSize(1);
    gfx->setTextColor(WHITE);
    gfx->setCursor(4, PANEL_Y + 26);
    gfx->printf("confidence: %d%%", (int)(top_val * 100.0f));
  #if EI_CLASSIFIER_HAS_ANOMALY
    gfx->setCursor(4, PANEL_Y + 40);
    gfx->setTextColor(YELLOW);
    gfx->printf("anomaly: %.2f", result->anomaly);
  #endif
    gfx->setTextColor(gfx->color565(150, 150, 150));
    gfx->setCursor(4, DISP_H - 10);
    gfx->printf("%d ms", result->timing.dsp + result->timing.classification);
#endif
}

/* =========================================================================
 *  Camera helpers (unchanged)
 * ========================================================================= */
bool ei_camera_init(void)
{
    if (is_initialised) return true;

    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK) {
        Serial.printf("Camera init failed with error 0x%x\n", err);
        return false;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s->id.PID == OV3660_PID) {
        s->set_vflip(s, 0);
        s->set_hmirror(s, 1);
        s->set_brightness(s, 1);
        s->set_saturation(s, 0);
    }

    is_initialised = true;
    return true;
}

void ei_camera_deinit(void)
{
    esp_err_t err = esp_camera_deinit();
    if (err != ESP_OK) {
        Serial.println("Camera deinit failed");
        return;
    }
    is_initialised = false;
}

bool ei_camera_capture_and_show(void)
{
    if (!is_initialised) return false;

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) return false;

    gfx->draw16bitBeRGBBitmap(0, 0, (uint16_t *)fb->buf, fb->width, fb->height);

    const int   IN_W = EI_CLASSIFIER_INPUT_WIDTH;
    const int   IN_H = EI_CLASSIFIER_INPUT_HEIGHT;
    const uint8_t *src = fb->buf;

    for (int oy = 0; oy < IN_H; oy++) {
        int sy = (oy * CAM_H) / IN_H;
        for (int ox = 0; ox < IN_W; ox++) {
            int sx = (ox * CAM_W) / IN_W;
            int sidx = (sy * CAM_W + sx) * 2;
            uint8_t  hi = src[sidx];
            uint8_t  lo = src[sidx + 1];
            uint16_t px = ((uint16_t)hi << 8) | lo;
            uint8_t r5 = (px >> 11) & 0x1F;
            uint8_t g6 = (px >> 5)  & 0x3F;
            uint8_t b5 =  px        & 0x1F;
            int didx = (oy * IN_W + ox) * 3;
            ei_buf[didx]     = (r5 * 255 + 15) / 31;
            ei_buf[didx + 1] = (g6 * 255 + 31) / 63;
            ei_buf[didx + 2] = (b5 * 255 + 15) / 31;
        }
    }

    esp_camera_fb_return(fb);
    return true;
}

static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr)
{
    size_t pixel_ix   = offset * 3;
    size_t out_ptr_ix = 0;
    size_t pixels_left = length;

    while (pixels_left != 0) {
        out_ptr[out_ptr_ix] = (ei_buf[pixel_ix] << 16)
                            + (ei_buf[pixel_ix + 1] << 8)
                            +  ei_buf[pixel_ix + 2];
        out_ptr_ix++;
        pixel_ix += 3;
        pixels_left--;
    }
    return 0;
}

#if !defined(EI_CLASSIFIER_SENSOR) || EI_CLASSIFIER_SENSOR != EI_CLASSIFIER_SENSOR_CAMERA
#error "Invalid model for current sensor"
#endif
