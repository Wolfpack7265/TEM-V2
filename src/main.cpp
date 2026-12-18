#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <TRGBSuppport.h>
#include <lvgl.h>
#include "draw/lv_draw_mask.h"
#include "ui/ui.h"
#include "FS.h"
#include "SD.h"

float baro_pressure, manifold_abs_pressure, fuelLevel, boost;

const char* batchPid = "010B332F"; // Batch PID for manifold absolute pressure (010B), baro pressure (0133) and fuel level (012F)

float max_main_value = 12.0f;
float min_main_value = -15.0f;
int segments = 15;
float increment_per_segment = max_main_value / (float)segments;
float main_gauge_yellow = 9.0f * increment_per_segment;
float main_gauge_red = 12.0f * increment_per_segment;


bool map_ready = false;
bool baro_ready = false;

static lv_style_t style_orange;
static lv_style_t style_red;
static lv_style_t style_grey;

lv_color_t target_color;
int main_arc;
int secondary_arc;
char center_text[12] = "";

static int last_main_arc = 0;
static int last_secondary_arc = 0;
static char last_fuel_text[8] = "0%";
static lv_color_t last_main_color = lv_color_hex(0xD9D9D9);

TRGBSuppport trgb;

// ===== Protocol Configuration =====
#define OBD_PROTOCOL "ATSP6"
#define PROTOCOL_NAME "ISO 15765-4"

// ===== BLE UUIDs =====
#define SERVICE_UUID           "0000fff0-0000-1000-8000-00805f9b34fb"
#define CHARACTERISTIC_UUID_TX "0000fff1-0000-1000-8000-00805f9b34fb"
#define CHARACTERISTIC_UUID_RX "0000fff2-0000-1000-8000-00805f9b34fb"

// ===== Global Variables =====
static BLEAdvertisedDevice* elmDevice = nullptr;
static BLEClient* pClient = nullptr;
static BLERemoteCharacteristic* pTxCharacteristic = nullptr;
static BLERemoteCharacteristic* pRxCharacteristic = nullptr;
static bool deviceConnected = false;
static bool doConnect = false;
static String receivedData = "";
static portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
static unsigned long lastScanStart = 0;
static unsigned long lastConnectAttempt = 0;

static void clearRxBuffer() {
    portENTER_CRITICAL(&rxMux);
    receivedData = "";
    portEXIT_CRITICAL(&rxMux);
}

static bool hasPromptChar() {
    portENTER_CRITICAL(&rxMux);
    bool found = (receivedData.indexOf('>') != -1);
    portEXIT_CRITICAL(&rxMux);
    return found;
}

static String takeRxBuffer() {
    portENTER_CRITICAL(&rxMux);
    String copy = receivedData;
    receivedData = "";
    portEXIT_CRITICAL(&rxMux);
    return copy;
}

static void startOBDScan() {
    lastScanStart = millis();
    BLEScan* pBLEScan = BLEDevice::getScan();
    pBLEScan->stop();
    pBLEScan->start(10, false);
}

// ===== Callbacks =====
class MyAdvertisedDeviceCallbacks: public BLEAdvertisedDeviceCallbacks {
    void onResult(BLEAdvertisedDevice advertisedDevice) {
        String deviceName = String(advertisedDevice.getName().c_str());
        if (deviceName.indexOf("OBD") != -1 || deviceName.indexOf("ELM") != -1) {
            BLEDevice::getScan()->stop();
            elmDevice = new BLEAdvertisedDevice(advertisedDevice);
            doConnect = true;
        }
    }
};

static void notifyCallback(BLERemoteCharacteristic* pBLERemoteCharacteristic, uint8_t* pData, size_t length, bool isNotify) {
    portENTER_CRITICAL(&rxMux);
    for (size_t i = 0; i < length; i++) receivedData += (char)pData[i];
    portEXIT_CRITICAL(&rxMux);
}

class MyClientCallback : public BLEClientCallbacks {
    void onConnect(BLEClient* pclient) { deviceConnected = true; }
    void onDisconnect(BLEClient* pclient) { deviceConnected = false; }
};

// ===== Core OBD2 Functions =====
bool connectToELM327() {
    if (!elmDevice) return false;
    pClient = BLEDevice::createClient();
    pClient->setClientCallbacks(new MyClientCallback());
    if (!pClient->connect(elmDevice)) return false;

    BLERemoteService* pRemoteService = pClient->getService(SERVICE_UUID);
    if (!pRemoteService) return false;

    pTxCharacteristic = pRemoteService->getCharacteristic(CHARACTERISTIC_UUID_TX);
    pRxCharacteristic = pRemoteService->getCharacteristic(CHARACTERISTIC_UUID_RX);

    if (pTxCharacteristic && pTxCharacteristic->canNotify()) {
        pTxCharacteristic->registerForNotify(notifyCallback);
    }
    return true;
}

void sendOBDCommand(String command) {
    if (!deviceConnected || !pRxCharacteristic) return;
    clearRxBuffer();
    command += "\r";
    pRxCharacteristic->writeValue(command.c_str(), command.length());
}

unsigned long lastValidDataTime = 0;

bool initializeELM327() {
    sendOBDCommand("ATZ");  delay(1200);
    sendOBDCommand("ATE0"); delay(150); // Echo off
    sendOBDCommand("ATS0"); delay(150); // Spaces off for smaller BLE payloads
    sendOBDCommand("ATL0"); delay(150); // Linefeeds off
    sendOBDCommand("ATH0"); delay(150); // Headers off
    sendOBDCommand("ATAT2"); delay(150); // adaptive timing
    sendOBDCommand("ATST20"); delay(150); // ~128ms max timeout ceiling (hex x 4)
    sendOBDCommand(OBD_PROTOCOL); delay(500); // ATSP6 (ISO 15765-4 CAN)
    lastValidDataTime = millis();
    Serial.println("ELM327 Initialized");
    return true;
}

static int hexPairVal(const String& s, int idx) {
    if (idx < 0 || idx + 1 >= (int)s.length()) return -1;
    char buf[3] = { s.charAt(idx), s.charAt(idx + 1), '\0' };
    char* endPtr = nullptr;
    long v = strtol(buf, &endPtr, 16);
    if (endPtr != buf + 2 || v < 0 || v > 255) return -1;
    return (int)v;
}

void parseResponse(const char* pid) {
    (void)pid;

    String frame = takeRxBuffer();
    Serial.print("[OBD RX RAW] ");
    Serial.println(frame);

    frame.replace(" ", "");
    frame.replace("\r", "");
    frame.replace("\n", "");
    frame.replace(">", "");

    int pos = frame.indexOf("41");
    if (pos == -1) {
        Serial.printf("[PARSE MISS] raw=%s\n", frame.c_str());
        return;
    }

    // Start right after "41" and read (PID, VALUE) byte pairs (4 hex chars each)
    for (int i = pos + 2; i + 3 < (int)frame.length(); ) {
        int respPid = hexPairVal(frame, i);
        int val     = hexPairVal(frame, i + 2);

        if (respPid < 0 || val < 0) {
            i += 2;
            continue;
        }

        if (respPid == 0x0B) {
            manifold_abs_pressure = (float)val;
            map_ready = true;
            i += 4;
        } else if (respPid == 0x33) {
            baro_pressure = (float)val;
            baro_ready = true;
            i += 4;
        } else if (respPid == 0x2F) {
            fuelLevel = (float)val * (100.0f / 255.0f);
            last_secondary_arc = (int)roundf(fuelLevel);
            snprintf(last_fuel_text, sizeof(last_fuel_text), "%d%%", last_secondary_arc);
            i += 4;
        } else {
            // Unknown byte/PID: advance by 1 byte (2 hex chars) to resync
            i += 2;
        }
    }

    lastValidDataTime = millis();
}

float calculateBoost(float mapKpa, float baroKpa) {
    float gaugePressureKpa = mapKpa - baroKpa;
    float boostPsi = gaugePressureKpa * 0.1450377;
    return roundf(boostPsi * 100.0f) / 100.0f;
}

enum State { SENDING, WAITING, PARSING };
State currentState = SENDING;

int currentPIDIndex = 0;
const char* pids[] = {"0133", "010B", "012F"};
unsigned long lastActionTime = 0;
const unsigned long timeout = 400;

struct UIUpdateData {
    int neg_arc;
    int pos_arc;
    lv_color_t color;
    lv_color_t neg_color;
    int secondary_arc;
    char fuel_text[8];
    char center_text[12];

    UIUpdateData(int n, int p, lv_color_t c, lv_color_t nc, int s, const char* f, const char* g)
        : neg_arc(n), pos_arc(p), color(c), neg_color(nc), secondary_arc(s) {
        strncpy(fuel_text, f, sizeof(fuel_text) - 1);
        fuel_text[sizeof(fuel_text) - 1] = '\0';
        strncpy(center_text, g, sizeof(center_text) - 1);
        center_text[sizeof(center_text) - 1] = '\0';
    }
};

static int32_t neg_seg_to_arc(int32_t seg) {
    seg = constrain(seg, 0, 3);
    if (seg == 3) return 100;
    return (int32_t)round(seg * 33.33f);
}

static int32_t pos_seg_to_arc(int32_t seg) {
    seg = constrain(seg, 0, 15);
    if (seg == 15) return 100;
    return (int32_t)round(seg * 6.67f);
}

static int32_t arc_to_neg_seg(int32_t arc_val) {
    return constrain((int32_t)round((constrain(arc_val, 0, 100) / 100.0f) * 3.0f), 0, 3);
}

static int32_t arc_to_pos_seg(int32_t arc_val) {
    return constrain((int32_t)round((constrain(arc_val, 0, 100) / 100.0f) * 15.0f), 0, 15);
}

static int32_t applied_secondary_arc = -1;
static char applied_fuel_text[8] = "";

#define COLOR_WHITE     lv_color_hex(0xD9D9D9)
#define COLOR_YELLOW    lv_color_hex(0xFFAE00)
#define COLOR_RED       lv_color_hex(0xFF0000)
#define COLOR_GREEN     lv_color_hex(0x05A501)
#define COLOR_GREY      lv_color_hex(0x374a80)

static uint32_t applied_secondary_color = 0xFFFFFFFF; //default white to trigger first color update
static uint32_t applied_main_color = 0xFFFFFFFF;
static uint32_t applied_main_neg_color = 0xFFFFFFFF;

static lv_color_t get_main_gauge_color(float boost_psi) {
    if (boost_psi > main_gauge_red) {
        return COLOR_RED;
    } else if (boost_psi > main_gauge_yellow) {
        return COLOR_YELLOW;
    } else {
        return COLOR_WHITE;
    }
}
static lv_color_t get_secondary_gauge_color(int fuel_pct) {
    if (fuel_pct == 100) {
        return COLOR_GREEN;
    } else if (fuel_pct > 25 && fuel_pct < 100) {
        return COLOR_WHITE;
    } else if (fuel_pct > 15) {
        return COLOR_YELLOW;
    } else {
        return COLOR_RED;
    }
}

static inline void set_arc_color_if_changed(lv_obj_t* obj, lv_color_t color, uint32_t& applied) {
    uint32_t c32 = lv_color_to32(color);
    if (c32 != applied) {
        applied = c32;
        lv_obj_set_style_arc_color(obj, color, LV_PART_INDICATOR | LV_STATE_DEFAULT);
    }
}

void handleOBDStateMachine() {
    if (millis() - lastValidDataTime > 5000) {
        currentState = SENDING;
        currentPIDIndex = 0;
        clearRxBuffer();
        applied_main_color = 0xFFFFFFFF;
        applied_main_neg_color = 0xFFFFFFFF; // resets colors to run color matching again
        lastValidDataTime = millis();
        return;
    }

    switch (currentState) {
        case SENDING:
            sendOBDCommand(batchPid);
            lastActionTime = millis();
            currentState = WAITING;
            break;

        case WAITING:
            if (hasPromptChar() || (millis() - lastActionTime > timeout)) {
                currentState = PARSING;
            }
            break;

        case PARSING: {
            parseResponse(batchPid);

            int neg_arc = 0;
            int pos_arc = 0;
            lv_color_t neg_color = COLOR_GREY;

            if (map_ready && baro_ready) {
                boost = calculateBoost(manifold_abs_pressure, baro_pressure);
                last_main_color = get_main_gauge_color(boost);
                neg_color = (boost > 0.0f) ? last_main_color : COLOR_GREY;
                snprintf(center_text, sizeof(center_text), "%.2f", boost);

                if (boost < 0.0f) {
                    float min_vac = fabsf(min_main_value);
                    float vacuum_val = fabsf(constrain(boost, min_main_value, 0.0f));
                    float segment_index = 0.0f;
                    if (min_vac > 0.0f) {
                        segment_index = ((min_vac - vacuum_val) / min_vac) * 3.0f;
                    }
                    int snapped_segment = (int)roundf(segment_index);
                    neg_arc = (int)(snapped_segment * 33.33f);
                    pos_arc = 0;
                } else {
                    neg_arc = 100;
                    float segment_index = 0.0f;
                    if (max_main_value > 0.0f) {
                        segment_index = (constrain(boost, 0.0f, max_main_value) / max_main_value) * (float)segments;
                    }
                    int snapped_segment = (int)roundf(segment_index);
                    pos_arc = (int)(snapped_segment * (100.0f / (float)segments));
                }
            }

            UIUpdateData* data = new UIUpdateData(neg_arc, pos_arc, last_main_color, neg_color, last_secondary_arc, last_fuel_text, center_text);

            lv_async_call([](void* arg) {
                UIUpdateData* d = (UIUpdateData*)arg;
                if (ui_Main_Gauge_Negative) {
                    set_arc_color_if_changed(ui_Main_Gauge_Negative, d->neg_color, applied_main_neg_color);
                    lv_arc_set_value(ui_Main_Gauge_Negative, d->neg_arc);
                    lv_obj_invalidate(ui_Main_Gauge_Negative);
                }

                if (ui_Main_Gauge) {
                    set_arc_color_if_changed(ui_Main_Gauge, d->color, applied_main_color);
                    lv_arc_set_value(ui_Main_Gauge, d->pos_arc);
                    lv_obj_invalidate(ui_Main_Gauge);
                }

                if (ui_Secondary_Gauge && d->secondary_arc != applied_secondary_arc) {
                    applied_secondary_arc = d->secondary_arc;
                    set_arc_color_if_changed(ui_Secondary_Gauge, get_secondary_gauge_color(d->secondary_arc), applied_secondary_color);
                    lv_arc_set_value(ui_Secondary_Gauge, d->secondary_arc);
                    lv_obj_invalidate(ui_Secondary_Gauge);
                }

                if (ui_Center_Label) {
                    lv_label_set_text(ui_Center_Label, d->center_text);
                    lv_obj_invalidate(ui_Center_Label);
                }

                if (ui_Secondary_Label) {
                    lv_label_set_text(ui_Secondary_Label, d->fuel_text);
                    lv_obj_invalidate(ui_Secondary_Label);
                }

                delete d;
            }, data);

            currentState = SENDING;
            break;
        }
    }
}

void setup_gauge_styles() {
    lv_style_init(&style_grey);
    lv_style_set_arc_color(&style_grey, lv_color_hex(0xD9D9D9));

    lv_style_init(&style_orange);
    lv_style_set_arc_color(&style_orange, lv_color_hex(0xFF8800));

    lv_style_init(&style_red);
    lv_style_set_arc_color(&style_red, lv_color_hex(0xFF0000));
}

static void arc_anim_set_value(void * var, int32_t v) {
    lv_obj_t * obj = (lv_obj_t *)var;
    if (obj) {
        lv_arc_set_value(obj, v);
        lv_obj_invalidate(obj);
    }
}

void start_gauge_sweep() {
    if (!ui_Main_Gauge || !ui_Main_Gauge_Negative) return;
    lv_arc_set_value(ui_Main_Gauge_Negative, neg_seg_to_arc(0));
    lv_arc_set_value(ui_Main_Gauge, pos_seg_to_arc(0));
    lv_obj_invalidate(ui_Main_Gauge);
    lv_obj_invalidate(ui_Main_Gauge_Negative);
    lv_obj_invalidate(ui_Center_Label);
    lv_timer_handler();

    for (int seg = 0; seg <= 3; seg++) {
        lv_arc_set_value(ui_Main_Gauge_Negative, neg_seg_to_arc(seg));
        lv_obj_invalidate(ui_Main_Gauge_Negative);
        lv_timer_handler();
    }

    for (int seg = 0; seg <= 15; seg++) {
        lv_arc_set_value(ui_Main_Gauge, pos_seg_to_arc(seg));
        lv_obj_invalidate(ui_Main_Gauge);
        lv_timer_handler();
    }

    for (int seg = 15; seg >= 0; seg--) {
        lv_arc_set_value(ui_Main_Gauge, pos_seg_to_arc(seg));
        lv_obj_invalidate(ui_Main_Gauge);
        lv_timer_handler();
    }

    for (int seg = 3; seg >= 0; seg--) {
        lv_arc_set_value(ui_Main_Gauge_Negative, neg_seg_to_arc(seg));
        lv_obj_invalidate(ui_Main_Gauge_Negative);
        lv_timer_handler();
    }
}

void setup() {
    Serial.begin(460800);
    trgb.init();
    ui_init();
    setup_gauge_styles();
    delay(500);
    Serial.println("UI Initialized, starting BLE...");

    BLEDevice::init("ESP32_OBD_Reader");
    BLEScan* pBLEScan = BLEDevice::getScan();
    pBLEScan->setAdvertisedDeviceCallbacks(new MyAdvertisedDeviceCallbacks());
    pBLEScan->setActiveScan(true);
    startOBDScan();
}

void loop() {
    if (doConnect && (millis() - lastConnectAttempt > 1000)) {
        lastConnectAttempt = millis();
        if (connectToELM327() && initializeELM327()) {
            doConnect = false;
            start_gauge_sweep();
        } else {
            doConnect = false;
            delete elmDevice;
            elmDevice = nullptr;
            startOBDScan();
        }
    } else if (!deviceConnected && elmDevice == nullptr) {
        if (millis() - lastScanStart > 10500) {
            startOBDScan();
        }
        lv_label_set_text(ui_Center_Label, "N/A");
        lv_label_set_text(ui_Secondary_Label, "0%");
        lv_arc_set_value(ui_Main_Gauge, 0);
        lv_arc_set_value(ui_Main_Gauge_Negative, 0);
        lv_arc_set_value(ui_Secondary_Gauge, 0);
        applied_main_color = 0xFFFFFFFF;
        applied_main_neg_color = 0xFFFFFFFF;
    }

    if (deviceConnected) {
        //lv_label_set_text(ui_Center_Label, "");
        handleOBDStateMachine();
    }

    lv_timer_handler();
    delay(5);
}