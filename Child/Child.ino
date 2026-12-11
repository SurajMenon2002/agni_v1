/**
 * AGNI Project — Child Firmware (AI-Thinker ESP32-CAM)
 *
 * Architectural Responsibility (Strictly Enforced):
 *   1. Receive current-frame person count from Mother via ESP-NOW.
 *   2. Buffer incoming packets safely so frames are never dropped during HTTP calls.
 *   3. Perform the project's aggregation / cumulative mathematics.
 *   4. Forward the processed count to the Windows laptop receiver over Wi-Fi / HTTP.
 *
 * Serial Monitor Commands (115200 baud):
 *   RESET  -> Zero out accumulated/peak counters for a fresh test run
 *   STATUS -> Print Child MAC, Wi-Fi channel, IP address, and current counters
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <HTTPClient.h>
#include "secrets.h"

// ============================================================================
// AGGREGATION CONFIGURATION
// ============================================================================
// Choose how Child aggregates per-frame counts before forwarding to the laptop:
//   1 = PEAK_OCCUPANCY     : Reports max simultaneous people seen in a single frame
//                            since boot or last RESET (prevents double-counting
//                            stationary people across consecutive frames).
//   2 = CONFIRMED_ENTRIES  : Uses N-frame temporal debounce to filter single-frame
//                            false positives, then accumulates net new entries.
//   3 = LATEST_FRAME       : Forwards the raw latest frame count (useful for
//                            bench-testing live frame-by-frame responsiveness).
#define AGGREGATION_MODE          1

// Number of consecutive matching frames required to confirm a count change in Mode 2
#define CONFIRM_FRAMES_REQUIRED   3

// Maximum plausible people in a single frame (sanity guard)
#define MAX_VALID_FRAME_COUNT     50

// ============================================================================
// SHARED DATA CONTRACT (Mother -> Child over ESP-NOW)
// ============================================================================
typedef struct {
    int peopleCount;
} DetectionData;

// ============================================================================
// THREAD-SAFE RING BUFFER FOR INCOMING ESP-NOW PACKETS
// ============================================================================
#define RX_QUEUE_SIZE 16

static volatile int rxQueue[RX_QUEUE_SIZE];
static volatile uint8_t rxHead = 0;
static volatile uint8_t rxTail = 0;
static volatile uint32_t droppedPackets = 0;
static portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;

bool enqueueFrameCount(int count) {
    bool pushed = false;
    portENTER_CRITICAL_ISR(&rxMux);
    uint8_t nextHead = (rxHead + 1) % RX_QUEUE_SIZE;
    if (nextHead != rxTail) {
        rxQueue[rxHead] = count;
        rxHead = nextHead;
        pushed = true;
    } else {
        droppedPackets++;
    }
    portEXIT_CRITICAL_ISR(&rxMux);
    return pushed;
}

bool dequeueFrameCount(int &outCount) {
    bool popped = false;
    portENTER_CRITICAL(&rxMux);
    if (rxTail != rxHead) {
        outCount = rxQueue[rxTail];
        rxTail = (rxTail + 1) % RX_QUEUE_SIZE;
        popped = true;
    }
    portEXIT_CRITICAL(&rxMux);
    return popped;
}

// ============================================================================
// AGGREGATION STATE
// ============================================================================
static int latestFrameCount         = 0;
static int peakOccupancyCount       = 0;
static int confirmedCumulativeCount = 0;
static int stablePresentCount       = 0;
static int candidateCount           = 0;
static int candidateStreak          = 0;
static uint32_t totalFramesReceived = 0;
static int lastSentToLaptop         = -1;

void resetAggregationState() {
    latestFrameCount         = 0;
    peakOccupancyCount       = 0;
    confirmedCumulativeCount = 0;
    stablePresentCount       = 0;
    candidateCount           = 0;
    candidateStreak          = 0;
    totalFramesReceived      = 0;
    lastSentToLaptop         = -1;
    Serial.println("[AGGREGATION] All counters reset to 0.");
}

int applyAggregationMath(int frameCount) {
    if (frameCount < 0 || frameCount > MAX_VALID_FRAME_COUNT) {
        Serial.printf("[WARN] Ignoring out-of-range frame count: %d\n", frameCount);
        return (lastSentToLaptop >= 0) ? lastSentToLaptop : 0;
    }

    totalFramesReceived++;
    latestFrameCount = frameCount;

    // Track peak simultaneous occupancy
    if (frameCount > peakOccupancyCount) {
        peakOccupancyCount = frameCount;
    }

    // Temporal debounce for confirmed entries
    if (frameCount == candidateCount) {
        candidateStreak++;
    } else {
        candidateCount = frameCount;
        candidateStreak = 1;
    }

    if (candidateStreak >= CONFIRM_FRAMES_REQUIRED && candidateCount != stablePresentCount) {
        if (candidateCount > stablePresentCount) {
            confirmedCumulativeCount += (candidateCount - stablePresentCount);
        }
        stablePresentCount = candidateCount;
    }

#if AGGREGATION_MODE == 1
    return peakOccupancyCount;
#elif AGGREGATION_MODE == 2
    return confirmedCumulativeCount;
#else
    return latestFrameCount;
#endif
}

// ============================================================================
// ESP-NOW RECEIVE CALLBACK (Compatible with ESP32 Arduino Core 2.x and 3.x)
// ============================================================================
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void onDataReceive(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
    if (len != sizeof(DetectionData)) {
        return;
    }
    DetectionData packet;
    memcpy(&packet, incomingData, sizeof(packet));
    enqueueFrameCount(packet.peopleCount);
}
#else
void onDataReceive(const uint8_t *mac_addr, const uint8_t *incomingData, int len) {
    if (len != sizeof(DetectionData)) {
        return;
    }
    DetectionData packet;
    memcpy(&packet, incomingData, sizeof(packet));
    enqueueFrameCount(packet.peopleCount);
}
#endif

// ============================================================================
// WI-FI & HTTP FORWARDING TO LAPTOP
// ============================================================================
unsigned long lastWifiAttemptMs = 0;
const unsigned long WIFI_RETRY_INTERVAL_MS = 5000;

void ensureWifiConnected() {
    if (WiFi.status() == WL_CONNECTED) {
        return;
    }
    unsigned long now = millis();
    if (now - lastWifiAttemptMs >= WIFI_RETRY_INTERVAL_MS) {
        lastWifiAttemptMs = now;
        Serial.println("[WI-FI] Connection lost. Attempting reconnect...");
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
}

bool sendToLaptop(int processedCount) {
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("[HTTP] Wi-Fi disconnected — cannot forward to laptop.");
        return false;
    }

    HTTPClient http;
    http.setTimeout(3000); // Avoid long stalls if laptop server is offline
    http.begin(LAPTOP_SERVER_URL);
    http.addHeader("Content-Type", "application/json");

    String jsonPayload = "{\"peopleCount\":" + String(processedCount) + "}";
    int httpCode = http.POST(jsonPayload);

    bool ok = false;
    if (httpCode > 0) {
        Serial.printf("[HTTP] POST %s -> %d | Payload: %s\n",
                      LAPTOP_SERVER_URL, httpCode, jsonPayload.c_str());
        ok = (httpCode >= 200 && httpCode < 300);
    } else {
        Serial.printf("[HTTP] POST failed: %s\n", http.errorToString(httpCode).c_str());
    }

    http.end();
    return ok;
}

void printDiagnostics() {
    Serial.println("----------------------------------------");
    Serial.print("Child STA MAC Address : ");
    Serial.println(WiFi.macAddress());
    Serial.printf("Active Wi-Fi Channel  : %d  <-- Set ESPNOW_WIFI_CHANNEL to this on Mother!\n", WiFi.channel());
    Serial.print("Child Local IP        : ");
    Serial.println(WiFi.localIP());
    Serial.print("Laptop Target URL     : ");
    Serial.println(LAPTOP_SERVER_URL);
    Serial.printf("Frames Rx: %lu | Dropped: %lu | Latest: %d | Peak: %d | ConfirmedCumul: %d\n",
                  (unsigned long)totalFramesReceived,
                  (unsigned long)droppedPackets,
                  latestFrameCount,
                  peakOccupancyCount,
                  confirmedCumulativeCount);
    Serial.println("----------------------------------------");
}

void handleSerialCommands() {
    if (!Serial.available()) {
        return;
    }
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toUpperCase();

    if (cmd == "RESET") {
        resetAggregationState();
        sendToLaptop(0);
    } else if (cmd == "STATUS") {
        printDiagnostics();
    }
}

// ============================================================================
// ARDUINO SETUP & MAIN LOOP
// ============================================================================
void setup() {
    Serial.begin(115200);
    delay(500);

    Serial.println("\n========================================");
    Serial.println("AGNI Child (AI-Thinker ESP32-CAM) Boot");
    Serial.println("========================================");

    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    Serial.print("[WI-FI] Connecting");
    unsigned long startAttempt = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 15000) {
        delay(500);
        Serial.print(".");
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED) {
        Serial.println("[OK] Wi-Fi connected.");
    } else {
        Serial.println("[WARN] Initial Wi-Fi connection timed out; will retry in loop.");
    }

    if (esp_now_init() != ESP_OK) {
        Serial.println("[FATAL] ESP-NOW initialization failed. Halting.");
        while (true) { delay(1000); }
    }

    esp_now_register_recv_cb(onDataReceive);
    Serial.println("[OK] ESP-NOW receiver registered.");

    printDiagnostics();
    Serial.println("AGNI Child ready. Waiting for Mother packets...");
}

void loop() {
    handleSerialCommands();
    ensureWifiConnected();

    int frameCount = 0;
    while (dequeueFrameCount(frameCount)) {
        int processedCount = applyAggregationMath(frameCount);

        Serial.printf("[RX] Frame=%d | Processed=%d (Mode %d)\n",
                      frameCount, processedCount, AGGREGATION_MODE);

        // Forward whenever the aggregated value changes (or on first packet)
        if (processedCount != lastSentToLaptop) {
            if (sendToLaptop(processedCount)) {
                lastSentToLaptop = processedCount;
            }
        }
    }

    delay(10);
}
