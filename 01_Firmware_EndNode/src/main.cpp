#include "tinyml_microclimate_model.h"
#include <Arduino.h>
#include <ArduinoOTA.h>
#include <DHT20.h>
#include <LiquidCrystal_I2C.h>
#include <NimBLEDevice.h>
#include <WiFi.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

#define BLE_DEVICE_NAME "YoloUNO_Microclimate"
#define SERVICE_UUID "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHAR_TELEMETRY_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define CHAR_COMMAND_UUID "1c95d5e3-d8f7-413a-bf3d-7a2e5d7be87e"

#ifndef FIRMWARE_VERSION
#define FIRMWARE_VERSION "1.0.1"
#endif
#define IS_OTA_BLINK_DEMO (strcmp(FIRMWARE_VERSION, "1.0.2") == 0)

namespace {
// YoloUNO ESP32-S3 I2C bus mapping
constexpr uint8_t I2C_SDA_PIN = 11;
constexpr uint8_t I2C_SCL_PIN = 12;
constexpr uint32_t I2C_FREQ_HZ = 100000;
constexpr uint8_t LCD_I2C_ADDR = 0x21;
constexpr uint8_t FAN_I2C_ADDR = 0x20;
constexpr uint8_t FAN_REG_SPEED = 0x01;

// Thresholds & timing (ms)
constexpr float TEMP_WARN_THRESHOLD_C = 33.0f;
constexpr float TEMP_CLEAR_THRESHOLD_C = 32.0f;
constexpr float DEW_SPREAD_WARN_C = 2.5f;
constexpr float DEW_SPREAD_CLEAR_C = 3.5f;
constexpr uint32_t SENSOR_SAMPLE_INTERVAL_MS = 2000;
constexpr uint32_t SERIAL_REPORT_INTERVAL_MS = 2000;
constexpr uint32_t BLE_REPORT_INTERVAL_MS = 500;
constexpr uint32_t MANUAL_OVERRIDE_DURATION_MS = 10000;

DHT20 dht;
LiquidCrystal_I2C lcd(LCD_I2C_ADDR, 16, 2);

float temperatureC = NAN;
float humidityPercent = NAN;
float dewPointC = NAN;
float dewSpreadC = NAN;
float aiRisk = 0.0f;
uint8_t fanSpeedPercent = 0; // 0 - 100%
bool microclimateAlertActive = false;
bool manualFanOverride = false;
uint32_t manualOverrideUntil = 0;

uint32_t lastSensorSample = 0;
uint32_t lastSerialReport = 0;

char cmdBuffer[160];
size_t cmdIndex = 0;

NimBLEServer *pBleServer = nullptr;
NimBLECharacteristic *pTelemetryCharacteristic = nullptr;
NimBLECharacteristic *pCommandCharacteristic = nullptr;
bool bleClientConnected = false;
bool oldBleClientConnected = false;
uint32_t lastBleReport = 0;

float calcDewPointC(float tempC, float rh) {
  if (isnan(tempC) || isnan(rh)) {
    return NAN;
  }
  const float a = 17.625f;
  const float b = 243.04f;
  const float rhSafe = rh < 1.0f ? 1.0f : (rh > 100.0f ? 100.0f : rh);
  const float alpha = logf(rhSafe / 100.0f) + (a * tempC) / (b + tempC);
  return (b * alpha) / (a - alpha);
}

void setFanSpeedI2C(uint8_t speedPercent) {
  if (speedPercent > 100) {
    speedPercent = 100;
  }
  fanSpeedPercent = speedPercent;
  const uint8_t rawByte = static_cast<uint8_t>((speedPercent * 255U) / 100U);

  Wire.beginTransmission(FAN_I2C_ADDR);
  Wire.write(FAN_REG_SPEED);
  Wire.write(rawByte);
  Wire.endTransmission();
}

void updateLcdDisplay() {
  lcd.setCursor(0, 0);
  if (isnan(temperatureC) || isnan(humidityPercent)) {
    lcd.print("T:--.-C  H:--%  ");
  } else {
    char line0[17];
    snprintf(line0, sizeof(line0), "T:%4.1fC H:%4.1f%%", temperatureC,
             humidityPercent);
    lcd.print(line0);
  }

  lcd.setCursor(0, 1);
  char line1[17];
  if (isnan(dewPointC)) {
    snprintf(line1, sizeof(line1), "Td:--.-C F:%3u%% ", fanSpeedPercent);
  } else {
    snprintf(line1, sizeof(line1), "Td:%4.1fC F:%3u%%", dewPointC,
             fanSpeedPercent);
  }
  lcd.print(line1);
}

void handleCommand(const char *cmd) {
  // Hỗ trợ {"fan_speed": 80}, {"speed": 80}, hoặc {"method": "setFanSpeed", "params": 80}
  const char *pKey = strstr(cmd, "fan_speed");
  if (!pKey) {
    pKey = strstr(cmd, "speed");
  }
  if (!pKey) {
    pKey = strstr(cmd, "params");
  }

  if (pKey) {
    const char *colon = strchr(pKey, ':');
    if (colon) {
      int val = atoi(colon + 1);
      if (val < 0) {
        manualFanOverride = false;
        manualOverrideUntil = 0;
        Serial.println(F("[ACK] Fan mode returned to AUTO"));
      } else {
        if (val > 100) val = 100;
        manualFanOverride = true;
        manualOverrideUntil = millis() + MANUAL_OVERRIDE_DURATION_MS;
        setFanSpeedI2C(static_cast<uint8_t>(val));
        updateLcdDisplay();
        Serial.printf("[ACK] I2C Fan set to %d%% (manual)\n", val);
      }
      return;
    }
  }

  if (strstr(cmd, "auto") != nullptr) {
    manualFanOverride = false;
    manualOverrideUntil = 0;
    Serial.println(F("[ACK] Fan mode set to AUTO"));
  }
}

void processSerialCommands() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      if (cmdIndex > 0) {
        cmdBuffer[cmdIndex] = '\0';
        handleCommand(cmdBuffer);
        cmdIndex = 0;
      }
    } else if (cmdIndex < sizeof(cmdBuffer) - 1) {
      cmdBuffer[cmdIndex++] = c;
    }
  }
}

class BleServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *pServer, NimBLEConnInfo &connInfo) override {
    bleClientConnected = true;
    Serial.println(F("[BLE] Client connected"));
  }
  void onDisconnect(NimBLEServer *pServer, NimBLEConnInfo &connInfo,
                    int reason) override {
    bleClientConnected = false;
    Serial.println(F("[BLE] Client disconnected. Restarting advertising..."));
    NimBLEDevice::startAdvertising();
  }
};

class BleCommandCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *pCharacteristic,
               NimBLEConnInfo &connInfo) override {
    std::string rxValue = pCharacteristic->getValue();
    if (rxValue.length() > 0) {
      Serial.printf("[BLE RX Command] %s\n", rxValue.c_str());
      handleCommand(rxValue.c_str());
    }
  }
};

void initBle() {
  NimBLEDevice::init(BLE_DEVICE_NAME);
  NimBLEDevice::setMTU(256);
  pBleServer = NimBLEDevice::createServer();
  pBleServer->setCallbacks(new BleServerCallbacks());

  NimBLEService *pService = pBleServer->createService(SERVICE_UUID);

  pTelemetryCharacteristic = pService->createCharacteristic(
      CHAR_TELEMETRY_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);

  pCommandCharacteristic = pService->createCharacteristic(
      CHAR_COMMAND_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  pCommandCharacteristic->setCallbacks(new BleCommandCallbacks());

  NimBLEAdvertising *pAdvertising = NimBLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->start();
  Serial.println(F("[BLE] Server advertising as YoloUNO_Microclimate"));
}

#ifndef WIFI_SSID
#define WIFI_SSID "NHCD."
#endif

#ifndef WIFI_PASS
#define WIFI_PASS "dinh12345"
#endif

bool otaUpdating = false;
bool wifiWasConnected = false;

void initWiFiAndOTA() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("[WiFi] Connecting to AP: %s\n", WIFI_SSID);

  ArduinoOTA.setHostname("YoloUNO_Microclimate");

  ArduinoOTA.onStart([]() {
    otaUpdating = true;
    Serial.println(F("[OTA] Starting OTA update..."));
    if (NimBLEDevice::getAdvertising()) {
      NimBLEDevice::getAdvertising()->stop();
    }
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("OTA UPDATING...");
  });

  ArduinoOTA.onEnd([]() {
    otaUpdating = false;
    Serial.println(F("\n[OTA] Update SUCCESS. Rebooting..."));
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("OTA SUCCESS!");
  });

  ArduinoOTA.onError([](ota_error_t error) {
    otaUpdating = false;
    Serial.printf("[OTA] Error[%u]\n", error);
    if (NimBLEDevice::getAdvertising()) {
      NimBLEDevice::getAdvertising()->start();
    }
  });

  ArduinoOTA.begin();
  Serial.println(F("[OTA] ArduinoOTA initialized"));
}
} // namespace

void setup() {
  Serial.begin(115200);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_FREQ_HZ);

  dht.begin();
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Microclimate IoT");
  lcd.setCursor(0, 1);
  lcd.print("Init I2C Bus...");

  setFanSpeedI2C(0);
  initBle();
  initWiFiAndOTA();

  Serial.println(F("[INIT] YoloUNO Microclimate Node Started (I2C SDA=11, SCL=12)."));
}

void loop() {
  ArduinoOTA.handle();
  if (otaUpdating) {
    return;
  }

  if (WiFi.status() == WL_CONNECTED && !wifiWasConnected) {
    wifiWasConnected = true;
    Serial.printf("[WiFi] Connected! IP: %s\n", WiFi.localIP().toString().c_str());
  } else if (WiFi.status() != WL_CONNECTED && wifiWasConnected) {
    wifiWasConnected = false;
    Serial.println(F("[WiFi] Disconnected"));
  }

  processSerialCommands();

  if (manualFanOverride && static_cast<int32_t>(millis() - manualOverrideUntil) >= 0) {
    manualFanOverride = false;
    Serial.println(F("[INFO] Manual override expired -> AUTO mode"));
  }

  if (!bleClientConnected && oldBleClientConnected) {
    delay(150);
    NimBLEDevice::startAdvertising();
    oldBleClientConnected = bleClientConnected;
  } else if (bleClientConnected != oldBleClientConnected) {
    oldBleClientConnected = bleClientConnected;
  }

  const uint32_t now = millis();
  if (static_cast<uint32_t>(now - lastSensorSample) >= SENSOR_SAMPLE_INTERVAL_MS) {
    lastSensorSample = now;

    const int status = dht.read();
    if (status == DHT20_OK) {
      temperatureC = dht.getTemperature();
      humidityPercent = dht.getHumidity();
      dewPointC = calcDewPointC(temperatureC, humidityPercent);
      dewSpreadC = temperatureC - dewPointC;
      aiRisk = tinyml_predict_condensation_risk(temperatureC, humidityPercent);

      const bool condDanger = (!isnan(dewSpreadC) && dewSpreadC <= DEW_SPREAD_WARN_C) ||
                              (temperatureC >= TEMP_WARN_THRESHOLD_C);
      const bool condSafe = (!isnan(dewSpreadC) && dewSpreadC >= DEW_SPREAD_CLEAR_C) &&
                            (temperatureC <= TEMP_CLEAR_THRESHOLD_C) &&
                            (aiRisk < 0.50f);

      if (!microclimateAlertActive && (condDanger || aiRisk >= 0.70f)) {
        microclimateAlertActive = true;
      } else if (microclimateAlertActive && condSafe) {
        microclimateAlertActive = false;
      }

      if (!manualFanOverride) {
        if (microclimateAlertActive) {
          setFanSpeedI2C(100);
        } else if (temperatureC >= 30.0f || aiRisk >= 0.45f) {
          setFanSpeedI2C(50);
        } else {
          setFanSpeedI2C(0);
        }
      }
    } else {
      Serial.printf("[WARN] DHT20 read status=%d (check I2C SDA=11, SCL=12)\n", status);
    }

    updateLcdDisplay();
  }

  if (static_cast<uint32_t>(now - lastSerialReport) >= SERIAL_REPORT_INTERVAL_MS) {
    lastSerialReport = now;
    const float tVal = isnan(temperatureC) ? 0.0f : temperatureC;
    const float hVal = isnan(humidityPercent) ? 0.0f : humidityPercent;
    const float tdVal = isnan(dewPointC) ? 0.0f : dewPointC;
    const float spVal = isnan(dewSpreadC) ? 0.0f : dewSpreadC;

    Serial.printf("{\"temp\":%.2f,\"humi\":%.2f,\"dew_point\":%.2f,\"dew_spread\":%.2f,"
                  "\"fan_speed\":%u,\"tinyml_risk\":%.3f,\"risk_label\":\"%s\","
                  "\"alert\":%d,\"fw_version\":\"%s\"%s}\n",
                  tVal, hVal, tdVal, spVal, fanSpeedPercent, aiRisk,
                  tinyml_get_risk_label(aiRisk),
                  microclimateAlertActive ? 1 : 0, FIRMWARE_VERSION,
                  IS_OTA_BLINK_DEMO ? ",\"ota_blink\":1" : "");
  }

  if (bleClientConnected && pTelemetryCharacteristic &&
      static_cast<uint32_t>(now - lastBleReport) >= BLE_REPORT_INTERVAL_MS) {
    lastBleReport = now;
    const float tVal = isnan(temperatureC) ? 0.0f : temperatureC;
    const float hVal = isnan(humidityPercent) ? 0.0f : humidityPercent;
    const float tdVal = isnan(dewPointC) ? 0.0f : dewPointC;

    char bleJson[200];
    snprintf(bleJson, sizeof(bleJson),
             "{\"temp\":%.1f,\"humi\":%.1f,\"dew_point\":%.1f,"
             "\"fan_speed\":%u,\"tinyml_risk\":%.2f,\"fw\":\"%s\"}",
             tVal, hVal, tdVal, fanSpeedPercent, aiRisk, FIRMWARE_VERSION);
    pTelemetryCharacteristic->setValue(bleJson);
    pTelemetryCharacteristic->notify();
  }
}