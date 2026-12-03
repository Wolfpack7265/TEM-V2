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

int max_main_value = 12;
int min_main_value = -10;
int segments = 15;
int increment_per_segment = max_main_value/segments;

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
#define SERVICE_UUID          "0000fff0-0000-1000-8000-00805f9b34fb"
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
    for (int i = 0; i < length; i++) receivedData += (char)pData[i];
}

class MyClientCallback : public BLEClientCallbacks {
    void onConnect(BLEClient* pclient) { deviceConnected = true; }
    void onDisconnect(BLEClient* pclient) { deviceConnected = false; }
};

// ===== Core OBD2 Functions =====
bool connectToELM327() {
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
    if (!deviceConnected) return;
    receivedData = "";
    command += "\r";
    pRxCharacteristic->writeValue(command.c_str(), command.length());
}

bool initializeELM327() {
    sendOBDCommand("ATZ");  delay(1200);
    sendOBDCommand("ATE0"); delay(150); // Echo off
    sendOBDCommand("ATS0"); delay(150); // Spaces off for smaller BLE payloads
    sendOBDCommand("ATL0"); delay(150); // Linefeeds off
    sendOBDCommand("ATH0"); delay(150); // Headers off
    sendOBDCommand("ATAT2"); delay(150); // Aggressive adaptive timing
    sendOBDCommand("ATST20"); delay(150); // ~128ms max timeout ceiling (hex x 4)
    sendOBDCommand(OBD_PROTOCOL); delay(500); // ATSP6 (ISO 15765-4 CAN)
    Serial.println("ELM327 Initialized");
    return true;
}

unsigned long lastValidDataTime = 0;

static bool isHexPair(const String& s, int idx) {
    if (idx < 0 || idx + 1 >= (int)s.length()) return false;
    for (int k = 0; k < 2; k++) {
        char c = s.charAt(idx + k);
        bool ok = (c >= '0' && c <= '9') ||
                  (c >= 'A' && c <= 'F') ||
                  (c >= 'a' && c <= 'f');
        if (!ok) return false;
    }
    return true;
}

static int readHexByte(const String& s, int idx) {
    char buf[3] = { s.charAt(idx), s.charAt(idx + 1), '\0' };
    return (int)strtol(buf, NULL, 16);
}

void parseResponse(const char* pid) {
    (void)pid;

    receivedData.replace(" ", "");
    receivedData.replace("\r", "");
    receivedData.replace("\n", "");
    receivedData.replace(">", "");

    int len = (int)receivedData.length();
    for (int i = 0; i + 1 < len; i += 2) {
        if (!isHexPair(receivedData, i)) continue;

        if (readHexByte(receivedData, i) == 0x41) {
            if (i + 3 >= len || !isHexPair(receivedData, i + 2)) break;
            int respPid = readHexByte(receivedData, i + 2);

            if (i + 5 < len && isHexPair(receivedData, i + 4)) {
                int val = readHexByte(receivedData, i + 4);

                if (respPid == 0x0B) {
                    manifold_abs_pressure = (float)val;
                    map_ready = true;
                } else if (respPid == 0x33) {
                    baro_pressure = (float)val;
                    baro_ready = true;
                } else if (respPid == 0x2F) {
                    fuelLevel = (float)val * (100.0f / 255.0f);
                    last_secondary_arc = (int)roundf(fuelLevel);
                    snprintf(last_fuel_text, sizeof(last_fuel_text), "%d%%", last_secondary_arc);
                }

                // Jump past mode (41), PID, and 1 data byte (3 bytes = 6 hex chars)
                i += 4; // loop increment adds +2 -> total +6 chars
            }
        }
    }

    lastValidDataTime = millis();
    receivedData = "";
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
    int secondary_arc;
    char fuel_text[8];

    UIUpdateData(int n, int p, lv_color_t c, int s, const char* f, const char* g) 
        : neg_arc(n), pos_arc(p), color(c), secondary_arc(s) { 
        strncpy(fuel_text, f, sizeof(fuel_text)); 
        strncpy(center_text, g, sizeof(fuel_text)); 
    }
};

static int32_t neg_seg_to_arc(int32_t seg) { //important 
    seg = constrain(seg, 0, 3);
    if (seg == 3) return 100;
    return (int32_t)round(seg * 33.33f); // 0, 33, 67, 100
}

static int32_t pos_seg_to_arc(int32_t seg) { //important
    seg = constrain(seg, 0, 15);
    if (seg == 15) return 100;
    return (int32_t)round(seg * 6.67f);  // 0, 7, 13, 20 ... 100
}

static int32_t arc_to_neg_seg(int32_t arc_val) {
    return constrain((int32_t)round((constrain(arc_val, 0, 100) / 100.0f) * 3.0f), 0, 3);
}

static int32_t arc_to_pos_seg(int32_t arc_val) {
    return constrain((int32_t)round((constrain(arc_val, 0, 100) / 100.0f) * 15.0f), 0, 15);
}


// Track last applied UI state for secondary gauge & label
static int32_t applied_secondary_arc = -1;
static uint32_t applied_secondary_color = 0xFFFFFFFF;
static char applied_fuel_text[8] = "";

// Placeholders for secondary gauge color thresholds
#define FUEL_COLOR_WHITE    lv_color_hex(0xD9D9D9) //  > 25% && < 100%
#define FUEL_COLOR_YELLOW   lv_color_hex(0xFFAE00) //  16% to 25%
#define FUEL_COLOR_RED      lv_color_hex(0xFF0000) //  <= 15%
#define FUEL_COLOR_GREEN    lv_color_hex(0x05A501) // fuel = 100%

static lv_color_t get_secondary_gauge_color(int fuel_pct) {
    if (fuel_pct == 100){
        return FUEL_COLOR_GREEN;
    } else if (fuel_pct > 25 && fuel_pct < 100) {
        return FUEL_COLOR_WHITE;
    } else if (fuel_pct > 15) {
        return FUEL_COLOR_YELLOW;
    } else {
        return FUEL_COLOR_RED;
    }
}

void handleOBDStateMachine() {
    if (millis() - lastValidDataTime > 5000) {
        currentState = SENDING;
        currentPIDIndex = 0;
        receivedData = "";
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
            if (receivedData.indexOf('>') != -1 || (millis() - lastActionTime > timeout)) {
                currentState = PARSING;
            }
            break;

        case PARSING: {
            parseResponse(batchPid);

            int neg_arc = 0;
            int pos_arc = 0;

            if (map_ready && baro_ready) {
                float boost = calculateBoost(manifold_abs_pressure, baro_pressure);

                if (boost < 0) {
                    float vacuum_val = abs(constrain(boost, -10.0, 0.0));
                    float segment_index = ((10.0 - vacuum_val) / 10.0) * 3.0;
                    int snapped_segment = round(segment_index);
                    neg_arc = (int)(snapped_segment * 33.33);
                    pos_arc = 0;
                } else {
                    neg_arc = 100;
                    float segment_index = (constrain(boost, 0.0, 12.0) / 12.0) * 15.0;
                    int snapped_segment = round(segment_index);
                    pos_arc = (int)(snapped_segment * 6.67);
                }
            }

            UIUpdateData* data = new UIUpdateData(neg_arc, pos_arc, last_main_color, last_secondary_arc, last_fuel_text, center_text);

            lv_async_call([](void* arg) {
                UIUpdateData* d = (UIUpdateData*)arg;
                if (ui_Main_Gauge_Negative) {
                    lv_arc_set_value(ui_Main_Gauge_Negative, d->neg_arc);
                    lv_obj_invalidate(ui_Main_Gauge_Negative);
                }

                if (ui_Main_Gauge) {
                    lv_obj_set_style_arc_color(ui_Main_Gauge, d->color, LV_PART_INDICATOR | LV_STATE_DEFAULT);
                    lv_arc_set_value(ui_Main_Gauge, d->pos_arc);
                    lv_obj_invalidate(ui_Main_Gauge);
                }

                if (ui_Secondary_Gauge && d->secondary_arc != applied_secondary_arc) {
                    applied_secondary_arc = d->secondary_arc;

                    lv_color_t next_color = get_secondary_gauge_color(d->secondary_arc);
                    if (next_color.full != applied_secondary_color) {
                        applied_secondary_color = next_color.full;
                        lv_obj_set_style_arc_color(ui_Secondary_Gauge, next_color, LV_PART_INDICATOR | LV_STATE_DEFAULT);
                    }

                    lv_arc_set_value(ui_Secondary_Gauge, d->secondary_arc);
                    lv_obj_invalidate(ui_Secondary_Gauge);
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
        lv_obj_invalidate(ui_Main_Gauge_Negative);
        lv_timer_handler();

    // 1. Negative gauge up (0 -> 3 segments)
    for (int seg = 0; seg <= 3; seg++) {
        lv_arc_set_value(ui_Main_Gauge_Negative, neg_seg_to_arc(seg));
        lv_obj_invalidate(ui_Main_Gauge_Negative);
        lv_timer_handler();
        //delay(25);
    }

    // 2. Main positive gauge up (0 -> 15 segments)
    for (int seg = 0; seg <= 15; seg++) {
        lv_arc_set_value(ui_Main_Gauge, pos_seg_to_arc(seg));
        lv_obj_invalidate(ui_Main_Gauge);
        lv_timer_handler();
        //delay(25);
    }

    // 3. Main positive gauge down (15 -> 0 segments)
    for (int seg = 15; seg >= 0; seg--) {
        lv_arc_set_value(ui_Main_Gauge, pos_seg_to_arc(seg));
        lv_obj_invalidate(ui_Main_Gauge);
        lv_timer_handler();
        //delay(25);
    }

    // 4. Negative gauge down (3 -> 0 segments)
    for (int seg = 3; seg >= 0; seg--) {
        lv_arc_set_value(ui_Main_Gauge_Negative, neg_seg_to_arc(seg));
        lv_obj_invalidate(ui_Main_Gauge_Negative);
        lv_timer_handler();
        //delay(25);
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
    pBLEScan->start(10, false);
}

void loop() {
    if (doConnect) {
        if (connectToELM327() && initializeELM327()) {
            doConnect = false;
            start_gauge_sweep();
        }
    } else if (elmDevice == nullptr) {
        lv_label_set_text(ui_Center_Label, "N/A");
        lv_label_set_text(ui_Secondary_Label, "0%");
        lv_arc_set_value(ui_Main_Gauge, 0);
        lv_arc_set_value(ui_Main_Gauge_Negative, 0);
        lv_arc_set_value(ui_Secondary_Gauge, 0);
    }

    if (deviceConnected) {
        lv_label_set_text(ui_Center_Label, "");
        handleOBDStateMachine();
    }
    
   
    lv_timer_handler();
    
    delay(5); // Small delay to let FreeRTOS context-switch cleanly
}