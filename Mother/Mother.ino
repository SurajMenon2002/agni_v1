/**
 * AGNI Project — Mother Firmware (AI-Thinker ESP32-CAM + Gemini Vision API)
 *
 * Architectural Responsibility (Strictly Enforced):
 *   1. Capture a camera frame (RGB565 + software JPEG fallback for non-JPEG sensors).
 *   2. Base64-encode the JPEG in PSRAM/DRAM and call Gemini generateContent with
 *      a strict JSON schema returning {"peopleCount": <int>}.
 *   3. Transmit ONLY the current-frame peopleCount to Child via ESP-NOW.
 *
 * NOTE: Cumulative aggregation and laptop HTTP forwarding belong exclusively
 *       to Child and the Laptop server.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "esp_camera.h"
#include "fb_gfx.h"
#include "mbedtls/base64.h"
#include "secrets.h"

// ============================================================================
// CONFIGURATION — Update before flashing
// ============================================================================

// Child ESP32-CAM STA MAC address (COM9)
uint8_t childMacAddress[] = { 0x54, 0x9D, 0xEA, 0xB6, 0xC2, 0xCC };

// Set to 1 to bypass camera/API calls and send synthetic test counts (0..2)
#define SIMULATION_MODE         0

// Delay between API detection cycles (ms) — 1500 ms keeps request rate steady
#define INFERENCE_INTERVAL_MS   1500

// Buffer capacities for Base64 JPEG and outgoing JSON payload
#define MAX_B64_BUFFER_BYTES    131072  // 128 KB (handles JPEGs up to ~95 KB)
#define MAX_JSON_BUFFER_BYTES   135168  // 132 KB

// ============================================================================
// AI-THINKER ESP32-CAM PIN MAPPING
// ============================================================================
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// ============================================================================
// SHARED DATA CONTRACT (Mother -> Child over ESP-NOW)
// ============================================================================
typedef struct {
    int peopleCount;
} DetectionData;

DetectionData outgoingData;

// ============================================================================
// GLOBALS
// ============================================================================
static char *b64Buffer  = nullptr;
static char *jsonBuffer = nullptr;
static bool cameraReady = false;
static bool espNowReady = false;

// ============================================================================
// ESP-NOW SEND CALLBACK (Compatible with ESP32 Arduino Core 2.x and 3.x)
// ============================================================================
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void onDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
    Serial.printf("[ESP-NOW] Delivery status: %s\n",
                  status == ESP_NOW_SEND_SUCCESS ? "SUCCESS" : "FAILED");
}
#else
void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
    Serial.printf("[ESP-NOW] Delivery status: %s\n",
                  status == ESP_NOW_SEND_SUCCESS ? "SUCCESS" : "FAILED");
}
#endif

// ============================================================================
// CAMERA & BUFFER INITIALIZATION (RGB565 + Software JPEG Fallback)
// ============================================================================
bool initCameraAndBuffers() {
    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;

    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;

    config.pin_xclk     = XCLK_GPIO_NUM;
    config.pin_pclk     = PCLK_GPIO_NUM;
    config.pin_vsync    = VSYNC_GPIO_NUM;
    config.pin_href     = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;

    config.pin_pwdn  = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;

    config.xclk_freq_hz = 10000000;
    config.pixel_format = PIXFORMAT_RGB565;
    config.frame_size   = FRAMESIZE_QVGA;
    config.jpeg_quality = 15;
    config.fb_count     = 1;

    if (psramFound()) {
        config.fb_location = CAMERA_FB_IN_PSRAM;
        config.grab_mode   = CAMERA_GRAB_LATEST;
    } else {
        Serial.println("[WARN] PSRAM not detected; lowering resolution to QQVGA in DRAM.");
        config.frame_size  = FRAMESIZE_QQVGA;
        config.fb_location = CAMERA_FB_IN_DRAM;
        config.grab_mode   = CAMERA_GRAB_WHEN_EMPTY;
    }

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        Serial.printf("[ERR] Camera init failed: 0x%x\n", err);
        return false;
    }

    if (psramFound()) {
        b64Buffer  = (char *)ps_malloc(MAX_B64_BUFFER_BYTES);
        jsonBuffer = (char *)ps_malloc(MAX_JSON_BUFFER_BYTES);
    }
    if (!b64Buffer)  b64Buffer  = (char *)malloc(MAX_B64_BUFFER_BYTES);
    if (!jsonBuffer) jsonBuffer = (char *)malloc(MAX_JSON_BUFFER_BYTES);

    if (!b64Buffer || !jsonBuffer) {
        Serial.println("[ERR] Failed to allocate Base64 / JSON buffers.");
        return false;
    }

    return true;
}

// ============================================================================
// WI-FI & ESP-NOW INITIALIZATION
// ============================================================================
bool initWifiAndEspNow() {
    WiFi.mode(WIFI_STA);
    esp_wifi_set_ps(WIFI_PS_NONE); // Prevent modem sleep from dropping ESP-NOW ACKs
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    Serial.print("[WI-FI] Connecting");
    unsigned long startMs = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - startMs < 15000) {
        delay(500);
        Serial.print(".");
    }
    Serial.println();

    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("[ERR] Wi-Fi connection timed out.");
        return false;
    }

    uint8_t activeChannel = WiFi.channel();
    Serial.printf("[OK] Wi-Fi connected | IP: %s | Channel: %d\n",
                  WiFi.localIP().toString().c_str(), activeChannel);

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ERR] ESP-NOW init failed.");
        return false;
    }

    esp_now_register_send_cb(onDataSent);

    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, childMacAddress, 6);
    peerInfo.channel = activeChannel; // Matches router and Child automatically
    peerInfo.encrypt = false;

    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        Serial.println("[ERR] Failed to register Child peer.");
        return false;
    }

    return true;
}

// ============================================================================
// PARSE STRUCTURED JSON OUTPUT FROM GEMINI RESPONSE
// ============================================================================
bool parsePeopleCountFromResponse(const String &responseBody, int &outCount) {
    // Locate the candidate's "text" field containing "{\"peopleCount\": N}"
    int textIdx = responseBody.indexOf("\"text\"");
    const char *searchStart = responseBody.c_str() + (textIdx >= 0 ? textIdx : 0);

    const char *keyPos = strstr(searchStart, "peopleCount");
    if (!keyPos) {
        return false;
    }

    const char *p = keyPos + strlen("peopleCount");
    int scanned = 0;
    while (*p && scanned < 24) {
        if (*p >= '0' && *p <= '9') {
            outCount = atoi(p);
            return true;
        }
        p++;
        scanned++;
    }
    return false;
}

// ============================================================================
// CAPTURE FRAME & CALL GEMINI API (Software JPEG Encoding)
// ============================================================================
int detectPeopleWithGemini() {
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("[WARN] Wi-Fi disconnected; reconnecting...");
        WiFi.reconnect();
        return -1;
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        Serial.println("[ERR] Camera capture failed.");
        return -1;
    }

    uint8_t *jpgBuf = nullptr;
    size_t jpgLen   = 0;
    bool converted  = frame2jpg(fb, 80, &jpgBuf, &jpgLen);
    esp_camera_fb_return(fb);

    if (!converted || !jpgBuf) {
        Serial.println("[ERR] Software JPEG conversion failed.");
        if (jpgBuf) free(jpgBuf);
        return -1;
    }

    size_t b64Len = 0;
    int b64Ret = mbedtls_base64_encode(
        (unsigned char *)b64Buffer,
        MAX_B64_BUFFER_BYTES - 1,
        &b64Len,
        jpgBuf,
        jpgLen
    );
    free(jpgBuf);

    if (b64Ret != 0) {
        Serial.printf("[ERR] Base64 encoding failed (%d); JPEG size=%u bytes\n",
                      b64Ret, (unsigned int)jpgLen);
        return -1;
    }
    b64Buffer[b64Len] = '\0';

    // Build Gemini generateContent JSON request with strict responseSchema
    static const char *JSON_PREFIX =
        "{\"contents\":[{\"parts\":["
        "{\"inline_data\":{\"mime_type\":\"image/jpeg\",\"data\":\"";

    static const char *JSON_SUFFIX =
        "\"}},{\"text\":\"Count how many humans or people are visible in this frame. "
        "Return 0 if none are visible.\"}]}],"
        "\"generationConfig\":{"
        "\"temperature\":0.0,"
        "\"maxOutputTokens\":64,"
        "\"responseMimeType\":\"application/json\","
        "\"responseSchema\":{\"type\":\"OBJECT\",\"properties\":{\"peopleCount\":{\"type\":\"INTEGER\"}},\"required\":[\"peopleCount\"]},"
        "\"thinkingConfig\":{\"thinkingLevel\":\"MINIMAL\"}"
        "}}";

    size_t prefixLen = strlen(JSON_PREFIX);
    size_t suffixLen = strlen(JSON_SUFFIX);
    size_t totalLen  = prefixLen + b64Len + suffixLen;

    if (totalLen + 1 > MAX_JSON_BUFFER_BYTES) {
        Serial.println("[ERR] JSON payload exceeds pre-allocated buffer.");
        return -1;
    }

    memcpy(jsonBuffer, JSON_PREFIX, prefixLen);
    memcpy(jsonBuffer + prefixLen, b64Buffer, b64Len);
    memcpy(jsonBuffer + prefixLen + b64Len, JSON_SUFFIX, suffixLen);
    jsonBuffer[totalLen] = '\0';

    String endpoint = String("https://generativelanguage.googleapis.com/v1beta/models/") +
                      GEMINI_MODEL + ":generateContent";

    WiFiClientSecure client;
    client.setInsecure(); // Prototype bench TLS mode (skips root CA bundle allocation)

    HTTPClient http;
    http.setTimeout(10000);
    if (!http.begin(client, endpoint)) {
        Serial.println("[ERR] HTTPClient begin failed.");
        return -1;
    }

    http.addHeader("Content-Type", "application/json");
    http.addHeader("x-goog-api-key", GEMINI_API_KEY);

    unsigned long t0 = millis();
    int httpCode = http.POST((uint8_t *)jsonBuffer, totalLen);
    unsigned long latencyMs = millis() - t0;

    if (httpCode <= 0) {
        Serial.printf("[ERR] Gemini HTTP request failed: %s\n",
                      http.errorToString(httpCode).c_str());
        http.end();
        return -1;
    }

    String response = http.getString();
    http.end();

    if (httpCode != 200) {
        Serial.printf("[ERR] Gemini API HTTP %d (%lu ms): %s\n",
                      httpCode, latencyMs, response.c_str());
        return -1;
    }

    int count = 0;
    if (!parsePeopleCountFromResponse(response, count)) {
        Serial.printf("[ERR] Failed to parse peopleCount from response: %s\n",
                      response.c_str());
        return -1;
    }

    Serial.printf("[GEMINI] JPEG: %u B | Latency: %lu ms | Frame Count: %d\n",
                  (unsigned int)jpgLen, latencyMs, count);
    return count;
}

// ============================================================================
// ARDUINO SETUP & MAIN LOOP
// ============================================================================
void setup() {
    Serial.begin(115200);
    delay(500);

    Serial.println("\n========================================");
    Serial.println("AGNI Mother (ESP32-CAM + Gemini API)");
    Serial.println("========================================");

#if SIMULATION_MODE == 0
    cameraReady = initCameraAndBuffers();
    if (!cameraReady) {
        Serial.println("[FATAL] Camera or PSRAM buffer setup failed. Halting.");
        while (true) { delay(1000); }
    }
    Serial.println("[OK] Camera & buffers ready.");
#else
    Serial.println("[WARN] SIMULATION_MODE enabled — sending synthetic counts.");
#endif

    espNowReady = initWifiAndEspNow();
    if (!espNowReady) {
        Serial.println("[FATAL] Wi-Fi / ESP-NOW setup failed. Halting.");
        while (true) { delay(1000); }
    }
    Serial.println("[OK] Mother ready.");
}

void loop() {
    int frameCount = 0;

#if SIMULATION_MODE == 1
    static int simSequence[] = { 0, 1, 1, 2, 2, 1, 0 };
    static size_t simIdx = 0;
    frameCount = simSequence[simIdx];
    simIdx = (simIdx + 1) % (sizeof(simSequence) / sizeof(simSequence[0]));
    Serial.printf("[SIMULATED] Sending test frame count: %d\n", frameCount);
#else
    frameCount = detectPeopleWithGemini();
    if (frameCount < 0) {
        delay(INFERENCE_INTERVAL_MS);
        return;
    }
#endif

    outgoingData.peopleCount = frameCount;
    esp_now_send(childMacAddress, (uint8_t *)&outgoingData, sizeof(outgoingData));

    delay(INFERENCE_INTERVAL_MS);
}