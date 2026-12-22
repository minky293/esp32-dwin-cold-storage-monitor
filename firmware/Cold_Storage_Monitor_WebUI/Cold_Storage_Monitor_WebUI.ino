#include <WiFi.h>
#include <ESPmDNS.h>
#include <WebServer.h>
#include <Preferences.h>
#include <WiFiManager.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <math.h>
#include <string.h>

// =====================================================
// 1. NVS (PREFERENCES), WEBSERVER & AP CONFIGURATION
// =====================================================
Preferences preferences;
WebServer server(80);
WiFiManager wm;

const char* AP_NAME     = "ColdStorage_Setup";
const char* AP_PASSWORD = ""; // Open AP for easy mobile setup (or set >=8 chars)

// Runtime Wi-Fi credentials loaded from NVS (Preferences)
String storedSSID = "";
String storedPass = "";

// Fallback default credentials (used only if NVS is empty on very first boot)
const char* DEFAULT_SSID = "DET";
const char* DEFAULT_PASS = ""; // Configure Wi-Fi through the portal or Web UI

// =====================================================
// 2. MQTT CONFIGURATION
// =====================================================
const char* MQTT_BROKER = "broker.emqx.io";
const uint16_t MQTT_PORT = 1883;

const char* TOPIC_TELEMETRY = "coldstorage/room1/telemetry";
const char* TOPIC_COMMAND   = "coldstorage/room1/command";
const char* TOPIC_STATUS    = "coldstorage/room1/status";
const char* TOPIC_ACK       = "coldstorage/room1/command/ack";

WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);
String mqttClientId;

const unsigned long WIFI_RETRY_MS         = 10000UL;
const unsigned long MQTT_RETRY_MS         = 5000UL;
const unsigned long TELEMETRY_INTERVAL_MS = 5000UL;

unsigned long lastWiFiAttempt      = 0;
unsigned long lastMQTTAttempt      = 0;
unsigned long lastTelemetryPublish = 0;

// =====================================================
// 3. HARDWARE PINS
// =====================================================
#define ONE_WIRE_PIN 4
OneWire oneWire(ONE_WIRE_PIN);
DallasTemperature sensors(&oneWire);

#define DOOR_SENSOR_PIN 15

#define DWIN_RX_PIN 16
#define DWIN_TX_PIN 17
HardwareSerial dwinSerial(2);

// =====================================================
// 4. DWIN VP ADDRESSES
// =====================================================
const uint16_t VP_ACTUAL_TEMP   = 0x1000;
const uint16_t VP_APPLIED_SP    = 0x1100;
const uint16_t VP_MQTT_ICON     = 0x1200;
const uint16_t VP_DOOR_TEXT     = 0x1400;
const uint16_t VP_ALARM_TEXT    = 0x2900;
const uint16_t VP_ACK_TOUCH     = 0x3000;
const uint16_t VP_REQUESTED_SP  = 0x3100;
const uint16_t VP_MODE_SELECTED = 0x2000; // DGUS selection: 1=Auto, 2=Standby
const uint16_t VP_MODE_ACTIVE   = 0x2200; // ESP32 applied mode icon
const uint16_t VP_MODE_APPLY    = 0x2400; // DGUS Apply touch event
const uint16_t VP_APPLY_TOUCH   = 0x3200; // Existing setpoint Apply touch

// =====================================================
// 5. TEMPERATURE & DOOR SETTINGS
// =====================================================
float actualTemperature = NAN;
float requestedSetpoint = 25.4;
float appliedSetpoint   = 25.4;

const float ALARM_OFFSET       = 0.5;
const float SETPOINT_TOLERANCE = 0.5;

const unsigned long ALARM_DELAY_MS     = 30000UL;
const unsigned long ACK_TIMEOUT_MS     = 20000UL; // 20 seconds after temperature alarm ACK
const unsigned long SENSOR_STALE_MS    = 15000UL;
const unsigned long UPDATE_MESSAGE_MS  = 3000UL;

const unsigned long DOOR_DEBOUNCE_MS   = 50UL;
const unsigned long DOOR_OPEN_ALARM_MS = 60000UL; // 1 minute open alarm

// =====================================================
// 6. SENSOR STATUS
// =====================================================
bool sensorValid          = false;
bool hasGoodSensorReading = false;
unsigned long lastSensorGoodTime = 0;

bool conversionPending            = false;
unsigned long conversionStartTime = 0;
const unsigned long CONVERSION_TIME_MS = 750UL;

// =====================================================
// 7. DOOR SENSOR STATE & VARIABLES
// =====================================================
enum DoorState {
  DOOR_CLOSE,
  DOOR_OPEN,
  DOOR_ERROR
};

DoorState doorState         = DOOR_CLOSE;
DoorState lastDisplayedDoor = (DoorState)-1;

int rawTouchReading          = LOW;
int debouncedTouchReading    = LOW;
unsigned long lastDebounceMs = 0;
bool touchArmed              = false;

bool doorOpenTimerActive        = false;
unsigned long doorOpenStartTime = 0;
bool doorAlarmActive            = false;
bool doorAlarmAcknowledged      = false; // Temporarily suppresses door alarm after ACK
unsigned long doorAckStartTime  = 0;

// =====================================================
// 8. ALARM STATES
// =====================================================
enum AlarmState {
  NORMAL,
  HIGH_PENDING,
  LOW_PENDING,
  TEMPERATURE_ISSUE,
  SENSOR_FAULT,
  SENSOR_STALE,
  FIX_SETPOINT
};

AlarmState alarmState = NORMAL;
bool fixSetpointLatched = false;
bool alarmTimerActive = false;
bool ackTimerActive   = false;
unsigned long alarmStartTime = 0;
unsigned long ackStartTime   = 0;
int alarmDirection = 0; // 1=HIGH, -1=LOW, 0=NORMAL

bool alarmTextDirty = true;
String lastSentAlarmText = "";
bool updateSetpointMessage       = false;
unsigned long updateMessageStart = 0;

// =====================================================
// 9. DWIN RECEIVE VARIABLES
// =====================================================
uint8_t dwinBuffer[64];
uint8_t dwinBufferIndex = 0;

bool waitingForSetpointRead = false;
bool waitingForModeRead = false;
unsigned long modeReadRequestMs = 0;
const unsigned long DWIN_READ_TIMEOUT_MS = 1500UL;

uint16_t activeCoolingMode = 1; // 1=Auto, 2=Standby
int lastDisplayedMQTTState = -1;

// =====================================================
// 10. NVS (PREFERENCES) HELPERS
// =====================================================
void loadSettingsFromNVS() {
  preferences.begin("coldstorage", true); // read-only
  storedSSID        = preferences.getString("wifi_ssid", DEFAULT_SSID);
  storedPass        = preferences.getString("wifi_pass", DEFAULT_PASS);
  appliedSetpoint   = preferences.getFloat("setpoint", 25.4);
  requestedSetpoint = appliedSetpoint;
  activeCoolingMode = preferences.getUShort("mode", 1);
  preferences.end();

  Serial.println("[NVS] Settings loaded:");
  Serial.print("  SSID: "); Serial.println(storedSSID);
  Serial.print("  Setpoint: "); Serial.println(appliedSetpoint, 1);
  Serial.print("  Mode: "); Serial.println(activeCoolingMode);
}

void saveWiFiToNVS(const String& ssid, const String& pass) {
  preferences.begin("coldstorage", false); // read-write
  preferences.putString("wifi_ssid", ssid);
  preferences.putString("wifi_pass", pass);
  preferences.end();
  storedSSID = ssid;
  storedPass = pass;
  Serial.println("[NVS] Wi-Fi credentials saved.");
}

void saveSetpointToNVS(float sp) {
  preferences.begin("coldstorage", false);
  preferences.putFloat("setpoint", sp);
  preferences.end();
}

void saveModeToNVS(uint16_t mode) {
  preferences.begin("coldstorage", false);
  preferences.putUShort("mode", mode);
  preferences.end();
}

// =====================================================
// 11. TEMPERATURE & DOOR HELPER FUNCTIONS
// =====================================================
float upperThreshold() { return appliedSetpoint + ALARM_OFFSET; }
float lowerThreshold() { return appliedSetpoint - ALARM_OFFSET; }

bool isSetpointReached() {
  if (!sensorValid || isnan(actualTemperature)) return false;
  return fabs(actualTemperature - appliedSetpoint) <= SETPOINT_TOLERANCE;
}

const char* doorDisplayText() {
  switch (doorState) {
    case DOOR_OPEN:  return "OPEN";
    case DOOR_CLOSE: return "CLOSE";
    case DOOR_ERROR:
    default:         return "DOOR ERROR";
  }
}

const char* temperatureAlarmText() {
  switch (alarmState) {
    case NORMAL:            return "NO ACTIVE ALARM";
    case HIGH_PENDING:      return "HIGH TEMP PENDING";
    case LOW_PENDING:       return "LOW TEMP PENDING";
    case TEMPERATURE_ISSUE:
      if (ackTimerActive)   return "ACKNOWLEDGED";
      return (alarmDirection >= 0) ? "HIGH TEMPERATURE" : "LOW TEMPERATURE";
    case SENSOR_FAULT:      return "SENSOR FAULT";
    case SENSOR_STALE:      return "SENSOR STALE";
    case FIX_SETPOINT:      return "FIX SET-POINT";
  }
  return "NO ACTIVE ALARM";
}

const char* effectiveAlarmDisplayText() {
  // Setpoint update message is a temporary informational message.
  if (updateSetpointMessage) return "UPDATE SET-POINT";

  // Sensor and setpoint faults are not cleared by ACK; their root cause must be fixed.
  if (alarmState == SENSOR_FAULT) return "SENSOR FAULT";
  if (alarmState == SENSOR_STALE) return "SENSOR STALE";
  if (alarmState == FIX_SETPOINT) return "FIX SET-POINT";
  if (doorState == DOOR_ERROR) return "DOOR ERROR";

  // Show an unacknowledged door alarm first. Door status itself remains OPEN.
  if (doorAlarmActive && !doorAlarmAcknowledged) return "DOOR OPENED";

  // Show an unacknowledged temperature alarm.
  if (alarmState == TEMPERATURE_ISSUE && !ackTimerActive) {
    return (alarmDirection >= 0) ? "HIGH TEMPERATURE" : "LOW TEMPERATURE";
  }

  // Acknowledged alarms remain visible as acknowledged while the condition persists.
  if (doorAlarmActive && doorAlarmAcknowledged) return "DOOR OPEN ACK";
  if (alarmState == TEMPERATURE_ISSUE && ackTimerActive) return "ACKNOWLEDGED";

  if (alarmState == HIGH_PENDING || alarmState == LOW_PENDING) return temperatureAlarmText();
  return "NO ACTIVE ALARM";
}

// =====================================================
// 12. DWIN UART FUNCTIONS
// =====================================================
bool dwinWriteVP(uint16_t vp, int16_t value) {
  uint8_t packet[8];
  uint16_t rawValue = (uint16_t)value;
  packet[0] = 0x5A; packet[1] = 0xA5; packet[2] = 0x05; packet[3] = 0x82;
  packet[4] = highByte(vp); packet[5] = lowByte(vp);
  packet[6] = highByte(rawValue); packet[7] = lowByte(rawValue);
  return (dwinSerial.write(packet, sizeof(packet)) == sizeof(packet));
}

bool dwinWriteText(uint16_t vp, const char* message) {
  uint8_t packet[26];
  packet[0] = 0x5A; packet[1] = 0xA5; packet[2] = 0x17; packet[3] = 0x82;
  packet[4] = highByte(vp); packet[5] = lowByte(vp);
  size_t messageLength = strlen(message);
  for (int i = 0; i < 20; i++) {
    packet[6 + i] = ((size_t)i < messageLength) ? message[i] : ' ';
  }
  return (dwinSerial.write(packet, sizeof(packet)) == sizeof(packet));
}

void dwinReadVP(uint16_t vp) {
  uint8_t packet[7] = { 0x5A, 0xA5, 0x04, 0x83, highByte(vp), lowByte(vp), 0x01 };
  dwinSerial.write(packet, sizeof(packet));
}

const char* coolingModeName(uint16_t mode) {
  return (mode == 1) ? "AUTO" : (mode == 2) ? "STANDBY" : "UNKNOWN";
}

void applyCoolingMode(uint16_t selectedMode) {
  if (selectedMode != 1 && selectedMode != 2) {
    Serial.print("[MODE] Invalid selected value: ");
    Serial.println(selectedMode);
    return;
  }
  activeCoolingMode = selectedMode;
  saveModeToNVS(activeCoolingMode);
  if (dwinWriteVP(VP_MODE_ACTIVE, (int16_t)activeCoolingMode)) {
    Serial.print("[MODE] Applied: ");
    Serial.print(coolingModeName(activeCoolingMode));
    Serial.print(" (VP 0x2200 = ");
    Serial.print(activeCoolingMode);
    Serial.println(")");
  } else {
    Serial.println("[MODE] Failed to write Active Icon VP");
  }
}

void updateDWINTemperature() {
  if (!sensorValid || isnan(actualTemperature)) return;
  dwinWriteVP(VP_ACTUAL_TEMP, (int16_t)round(actualTemperature * 10.0));
}

void updateDWINSetpoint() {
  dwinWriteVP(VP_APPLIED_SP, (int16_t)round(appliedSetpoint * 10.0));
}

void updateDWINDoorStatus(bool forceUpdate = false) {
  if (forceUpdate || doorState != lastDisplayedDoor) {
    if (dwinWriteText(VP_DOOR_TEXT, doorDisplayText())) {
      lastDisplayedDoor = doorState;
      Serial.print("DWIN Door Status VP1400 = ");
      Serial.println(doorDisplayText());
    }
  }
}

void syncAlarmDisplay(bool forceUpdate = false) {
  const char* currentText = effectiveAlarmDisplayText();
  if (forceUpdate || alarmTextDirty || lastSentAlarmText != String(currentText)) {
    dwinWriteText(VP_ALARM_TEXT, currentText);
    lastSentAlarmText = String(currentText);
    alarmTextDirty = false;
  }
}

void updateMQTTIcon() {
  int currentState = mqttClient.connected() ? 1 : 0;
  if (currentState != lastDisplayedMQTTState) {
    dwinWriteVP(VP_MQTT_ICON, currentState);
    lastDisplayedMQTTState = currentState;
    Serial.print("MQTT Icon VP1200 = ");
    Serial.println(currentState);
  }
}

// =====================================================
// 13. WEBSERVER DASHBOARD & DYNAMIC WIFI CONFIG
// =====================================================
const char DASHBOARD_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Cold Storage Dashboard</title>
  <style>
    body { font-family: Arial, sans-serif; background: #0f172a; color: #f8fafc; margin: 0; padding: 16px; }
    .container { max-width: 480px; margin: auto; }
    h2 { text-align: center; margin-bottom: 16px; color: #38bdf8; }
    .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; }
    .card { background: #1e293b; padding: 16px; border-radius: 10px; text-align: center; box-shadow: 0 2px 6px rgba(0,0,0,0.3); }
    .label { font-size: 13px; color: #94a3b8; margin-bottom: 6px; }
    .value { font-size: 24px; font-weight: bold; }
    .alarm { color: #f87171; }
    .normal { color: #4ade80; }
    .btn { display: block; text-align: center; margin-top: 20px; padding: 12px; background: #2563eb; color: #fff; text-decoration: none; border-radius: 8px; font-weight: bold; }
    .btn:hover { background: #1d4ed8; }
  </style>
</head>
<body>
  <div class="container">
    <h2>Cold Storage Monitor</h2>
    <div class="grid">
      <div class="card">
        <div class="label">Actual Temp</div>
        <div class="value" id="temp">-- &deg;C</div>
      </div>
      <div class="card">
        <div class="label">Applied Setpoint</div>
        <div class="value" id="sp">-- &deg;C</div>
      </div>
      <div class="card">
        <div class="label">Door Status</div>
        <div class="value" id="door">--</div>
      </div>
      <div class="card">
        <div class="label">Alarm Status</div>
        <div class="value" id="alarm" style="font-size:16px;">--</div>
      </div>
    </div>
    <a href="/wifi" class="btn">Wi-Fi Settings</a>
  </div>
  <script>
    function fetchStatus() {
      fetch('/api/status')
        .then(r => r.json())
        .then(d => {
          document.getElementById('temp').innerHTML = d.temp !== null ? d.temp.toFixed(1) + ' &deg;C' : 'ERR';
          document.getElementById('sp').innerHTML = d.setpoint.toFixed(1) + ' &deg;C';
          const doorEl = document.getElementById('door');
          doorEl.innerText = d.door;
          doorEl.className = 'value ' + (d.door === 'OPEN' || d.door === 'DOOR ERROR' ? 'alarm' : 'normal');
          const alarmEl = document.getElementById('alarm');
          alarmEl.innerText = d.alarm;
          alarmEl.className = 'value ' + (d.alarm === 'NO ACTIVE ALARM' ? 'normal' : 'alarm');
        })
        .catch(() => {});
    }
    fetchStatus();
    setInterval(fetchStatus, 2000);
  </script>
</body>
</html>
)rawliteral";

const char WIFI_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Wi-Fi Settings</title>
  <style>
    body { font-family: Arial, sans-serif; background: #0f172a; color: #f8fafc; margin: 0; padding: 16px; }
    .container { max-width: 400px; margin: auto; background: #1e293b; padding: 20px; border-radius: 10px; }
    h2 { text-align: center; color: #38bdf8; margin-top: 0; }
    label { display: block; margin-top: 12px; font-size: 14px; color: #cbd5e1; }
    input[type=text], input[type=password] { width: 100%; padding: 10px; margin-top: 6px; border-radius: 6px; border: 1px solid #334155; background: #0f172a; color: #fff; box-sizing: border-box; }
    button { width: 100%; padding: 12px; margin-top: 18px; background: #16a34a; color: #fff; border: none; border-radius: 6px; font-size: 16px; font-weight: bold; cursor: pointer; }
    .info { font-size: 13px; color: #94a3b8; margin-bottom: 12px; background: #0f172a; padding: 10px; border-radius: 6px; }
    a { display: block; text-align: center; margin-top: 14px; color: #38bdf8; text-decoration: none; font-size: 14px; }
  </style>
</head>
<body>
  <div class="container">
    <h2>Wi-Fi Settings</h2>
    <div class="info">
      <strong>Current SSID:</strong> %SSID%<br>
      <strong>IP Address:</strong> %IP%<br>
      <strong>RSSI:</strong> %RSSI% dBm
    </div>
    <form action="/wifi/save" method="POST">
      <label>New Wi-Fi SSID</label>
      <input type="text" name="ssid" required placeholder="Enter Wi-Fi name">
      <label>New Wi-Fi Password</label>
      <input type="password" name="password" placeholder="Enter new password">
      <button type="submit">Save & Reconnect</button>
    </form>
    <a href="/">&larr; Back to Dashboard</a>
  </div>
</body>
</html>
)rawliteral";

void handleRoot() {
  server.send_P(200, "text/html; charset=utf-8", DASHBOARD_HTML);
}

void handleApiStatus() {
  StaticJsonDocument<256> doc;
  if (sensorValid && !isnan(actualTemperature)) {
    doc["temp"] = actualTemperature;
  } else {
    doc["temp"] = nullptr;
  }
  doc["setpoint"] = appliedSetpoint;
  doc["door"]     = doorDisplayText();
  doc["alarm"]    = effectiveAlarmDisplayText();
  doc["door_alarm"] = doorAlarmActive;
  doc["door_alarm_acknowledged"] = doorAlarmAcknowledged;

  String json;
  serializeJson(doc, json);
  server.send(200, "application/json", json);
}

void handleWifiPage() {
  String html = FPSTR(WIFI_HTML);
  html.replace("%SSID%", WiFi.status() == WL_CONNECTED ? WiFi.SSID() : storedSSID);
  html.replace("%IP%", WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : "Disconnected");
  html.replace("%RSSI%", WiFi.status() == WL_CONNECTED ? String(WiFi.RSSI()) : "N/A");
  server.send(200, "text/html; charset=utf-8", html);
}

void handleWifiSave() {
  if (!server.hasArg("ssid") || server.arg("ssid").length() == 0) {
    server.send(400, "text/plain", "SSID is required.");
    return;
  }

  String newSSID = server.arg("ssid");
  String newPass = server.arg("password");

  server.send(200, "text/html; charset=utf-8",
    "<html><body style='background:#0f172a;color:#fff;font-family:Arial;text-align:center;padding:40px;'>"
    "<h2>Saving Wi-Fi...</h2><p>ESP32 is restarting and connecting to <b>" + newSSID + "</b>.</p>"
    "<p>After reconnecting, open: <a href='http://coldstorage.local/' style='color:#38bdf8;'>http://coldstorage.local/</a></p></body></html>");

  saveWiFiToNVS(newSSID, newPass);
  delay(1500);
  ESP.restart();
}

void setupWebServer() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/status", HTTP_GET, handleApiStatus);
  server.on("/wifi", HTTP_GET, handleWifiPage);
  server.on("/wifi/save", HTTP_POST, handleWifiSave);
  server.begin();
  Serial.println("[WEB] Server started on port 80");
}

// =====================================================
// 14. ALARM & SETPOINT LOGIC
// =====================================================
void resetTemperatureAlarm() {
  alarmTimerActive = false;
  ackTimerActive   = false;
  alarmStartTime   = 0;
  ackStartTime     = 0;
  alarmDirection   = 0;
  if (!fixSetpointLatched) alarmState = NORMAL;
  alarmTextDirty = true;
}

void applySetpoint(float newSetpoint) {
  if (isnan(newSetpoint) || newSetpoint < -55.0 || newSetpoint > 125.0) {
    Serial.println("Invalid Setpoint");
    return;
  }
  requestedSetpoint = newSetpoint;
  appliedSetpoint   = newSetpoint;
  saveSetpointToNVS(appliedSetpoint);

  fixSetpointLatched = false;
  resetTemperatureAlarm();
  alarmState = NORMAL;

  updateDWINSetpoint();
  dwinWriteVP(VP_REQUESTED_SP, (int16_t)round(requestedSetpoint * 10.0));

  updateSetpointMessage = true;
  updateMessageStart    = millis();
  syncAlarmDisplay(true);

  Serial.print("New Applied Setpoint: ");
  Serial.println(appliedSetpoint, 1);
}

void acknowledgeAlarm() {
  const unsigned long now = millis();
  bool acknowledgedAny = false;

  Serial.println("[ACK] Acknowledge requested; checking every active alarm...");

  // 1) Re-evaluate sensor validity first. A fault cannot be acknowledged away.
  if (!sensorValid || isnan(actualTemperature)) {
    alarmState = SENSOR_FAULT;
    alarmTimerActive = false;
    ackTimerActive = false;
    alarmTextDirty = true;
    Serial.println("[ACK] SENSOR FAULT remains active; fix the sensor first.");
  } else if (hasGoodSensorReading && (now - lastSensorGoodTime > SENSOR_STALE_MS)) {
    alarmState = SENSOR_STALE;
    alarmTimerActive = false;
    ackTimerActive = false;
    alarmTextDirty = true;
    Serial.println("[ACK] SENSOR STALE remains active; waiting for a fresh reading.");
  } else if (fixSetpointLatched) {
    alarmState = FIX_SETPOINT;
    alarmTextDirty = true;
    Serial.println("[ACK] FIX SET-POINT is latched; apply a new setpoint to clear it.");
  } else {
    // 2) Temperature High/Low: acknowledge only if the threshold violation still exists.
    int freshDirection = 0;
    if (actualTemperature > upperThreshold()) freshDirection = 1;
    else if (actualTemperature < lowerThreshold()) freshDirection = -1;

    if (freshDirection != 0 && !isSetpointReached()) {
      alarmDirection = freshDirection;
      alarmTimerActive = false;
      alarmState = TEMPERATURE_ISSUE;
      ackTimerActive = true;
      ackStartTime = now;
      acknowledgedAny = true;
      Serial.print("[ACK] Temperature ");
      Serial.println(freshDirection > 0 ? "HIGH acknowledged." : "LOW acknowledged.");
    } else {
      // Temperature is currently within its valid band; clear only temperature alarm state.
      if (alarmState == HIGH_PENDING || alarmState == LOW_PENDING || alarmState == TEMPERATURE_ISSUE) {
        resetTemperatureAlarm();
        alarmState = NORMAL;
        Serial.println("[ACK] No active temperature threshold violation.");
      }
    }
  }

  // 3) Door alarm is independent of temperature/sensor alarms.
  //    If the door is still open, latch acknowledgement but keep doorState=OPEN.
  if (doorState == DOOR_OPEN && doorAlarmActive) {
    doorAlarmAcknowledged = true;
    doorAckStartTime = now;
    acknowledgedAny = true;
    Serial.println("[ACK] Door-open alarm acknowledged; it will re-alarm in 20 seconds if still OPEN.");
  } else if (doorState == DOOR_CLOSE) {
    doorAlarmActive = false;
    doorAlarmAcknowledged = false;
    doorAckStartTime = 0;
    doorOpenTimerActive = false;
    Serial.println("[ACK] Door is CLOSED; door alarm is clear.");
  } else if (doorState == DOOR_OPEN && !doorAlarmActive) {
    Serial.println("[ACK] Door is OPEN but the 60-second door alarm has not triggered yet.");
  }

  if (!acknowledgedAny) Serial.println("[ACK] No acknowledgeable active alarm found.");
  alarmTextDirty = true;
  syncAlarmDisplay(true);
}

// =====================================================
// 15. TASKS (DOOR, ALARM, SENSOR, DWIN)
// =====================================================
void doorTask() {
  const unsigned long now = millis();
  const int pinState = digitalRead(DOOR_SENSOR_PIN);

  if (pinState != rawTouchReading) {
    rawTouchReading = pinState;
    lastDebounceMs = now;
  }

  if ((now - lastDebounceMs) >= DOOR_DEBOUNCE_MS && debouncedTouchReading != rawTouchReading) {
    const int previousTouchState = debouncedTouchReading;
    debouncedTouchReading = rawTouchReading;

    if (debouncedTouchReading == LOW) touchArmed = true;

    if (touchArmed && previousTouchState == LOW && debouncedTouchReading == HIGH) {
      if (doorState == DOOR_CLOSE) {
        doorState = DOOR_OPEN;
        doorOpenTimerActive = true;
        doorOpenStartTime = now;
        doorAlarmActive = false;
        doorAlarmAcknowledged = false;
        doorAckStartTime = 0;
        Serial.println("TTP223 touch -> Door OPEN");
      } else if (doorState == DOOR_OPEN) {
        doorState = DOOR_CLOSE;
        doorOpenTimerActive = false;
        doorOpenStartTime = 0;
        doorAlarmActive = false;
        doorAlarmAcknowledged = false;
        doorAckStartTime = 0;
        Serial.println("TTP223 touch -> Door CLOSED");
      }
      alarmTextDirty = true;
      updateDWINDoorStatus(true);
    }
  }

  if (doorState == DOOR_OPEN && doorOpenTimerActive && !doorAlarmActive &&
      (now - doorOpenStartTime >= DOOR_OPEN_ALARM_MS)) {
    doorAlarmActive = true;
    doorAlarmAcknowledged = false;
    alarmTextDirty = true;
    Serial.println("ALARM: DOOR OPEN for more than 1 minute");
  }

  // Re-alarm 20 seconds after ACK if the door is still open.
  if (doorState == DOOR_OPEN && doorAlarmActive && doorAlarmAcknowledged &&
      (now - doorAckStartTime >= ACK_TIMEOUT_MS)) {
    doorAlarmAcknowledged = false;
    doorAckStartTime = 0;
    alarmTextDirty = true;
    Serial.println("[ALARM] DOOR OPEN re-alarm: still OPEN 20 seconds after ACK.");
  }
}

void alarmTask() {
  unsigned long now = millis();
  AlarmState previousState = alarmState;

  if (!sensorValid) {
    alarmState = SENSOR_FAULT;
    alarmTimerActive = false;
    if (previousState != alarmState) alarmTextDirty = true;
    syncAlarmDisplay();
    return;
  }
  if (hasGoodSensorReading && (now - lastSensorGoodTime > SENSOR_STALE_MS)) {
    alarmState = SENSOR_STALE;
    alarmTimerActive = false;
    if (previousState != alarmState) alarmTextDirty = true;
    syncAlarmDisplay();
    return;
  }
  if (fixSetpointLatched) {
    alarmState = FIX_SETPOINT;
    if (previousState != alarmState) alarmTextDirty = true;
    syncAlarmDisplay();
    return;
  }
  if (updateSetpointMessage) {
    if (now - updateMessageStart >= UPDATE_MESSAGE_MS) {
      updateSetpointMessage = false;
      alarmTextDirty = true;
    } else {
      syncAlarmDisplay();
      return;
    }
  }
  if (isSetpointReached()) {
    if (alarmState != NORMAL || ackTimerActive || alarmTimerActive) {
      resetTemperatureAlarm();
      alarmState = NORMAL;
      alarmTextDirty = true;
    }
    syncAlarmDisplay();
    return;
  }
  if (ackTimerActive) {
    alarmState = TEMPERATURE_ISSUE;
    if (now - ackStartTime >= ACK_TIMEOUT_MS) {
      ackTimerActive = false;
      fixSetpointLatched = true;
      alarmState = FIX_SETPOINT;
      alarmTextDirty = true;
      syncAlarmDisplay(true);
      return;
    }
  }
  if (!ackTimerActive) {
    int currentDirection = 0;
    if (actualTemperature > upperThreshold()) currentDirection = 1;
    else if (actualTemperature < lowerThreshold()) currentDirection = -1;

    if (currentDirection == 0) {
      alarmTimerActive = false;
      alarmDirection = 0;
      alarmState = NORMAL;
    } else {
      if (!alarmTimerActive || currentDirection != alarmDirection) {
        alarmTimerActive = true;
        alarmStartTime = now;
        alarmDirection = currentDirection;
        alarmState = (currentDirection == 1) ? HIGH_PENDING : LOW_PENDING;
      }
      if (now - alarmStartTime >= ALARM_DELAY_MS) {
        alarmTimerActive = false;
        alarmState = TEMPERATURE_ISSUE;
      }
    }
  }
  if (previousState != alarmState) alarmTextDirty = true;
  syncAlarmDisplay();
}

void sensorTask() {
  unsigned long now = millis();
  if (!conversionPending) {
    sensors.requestTemperatures();
    conversionPending = true;
    conversionStartTime = now;
    return;
  }
  if (now - conversionStartTime < CONVERSION_TIME_MS) return;

  conversionPending = false;
  float temperature = sensors.getTempCByIndex(0);

  if (temperature == DEVICE_DISCONNECTED_C || isnan(temperature) ||
      temperature < -55.0 || temperature > 125.0) {
    sensorValid = false;
    return;
  }

  actualTemperature = temperature;
  sensorValid = true;
  hasGoodSensorReading = true;
  lastSensorGoodTime = now;
  updateDWINTemperature();
}

void handleDWINPacket(uint8_t* packet, uint8_t length) {
  if (length < 9 || packet[3] != 0x83) return;

  uint16_t vp       = ((uint16_t)packet[4] << 8) | packet[5];
  uint16_t rawValue = ((uint16_t)packet[7] << 8) | packet[8];
  int16_t signedVal = (int16_t)rawValue;

  if (vp == VP_MODE_APPLY && rawValue == 1) {
    dwinWriteVP(VP_MODE_APPLY, 0);
    if (!waitingForModeRead) {
      waitingForModeRead = true;
      modeReadRequestMs = millis();
      dwinReadVP(VP_MODE_SELECTED);
    }
    return;
  }
  if (vp == VP_MODE_SELECTED && waitingForModeRead) {
    waitingForModeRead = false;
    applyCoolingMode(rawValue);
    return;
  }
  if (vp == VP_APPLY_TOUCH && rawValue == 1) {
    dwinWriteVP(VP_APPLY_TOUCH, 0);
    waitingForSetpointRead = true;
    dwinReadVP(VP_REQUESTED_SP);
    return;
  }
  if (vp == VP_REQUESTED_SP && waitingForSetpointRead) {
    waitingForSetpointRead = false;
    applySetpoint(signedVal / 10.0);
    return;
  }
  if (vp == VP_ACK_TOUCH && rawValue == 1) {
    dwinWriteVP(VP_ACK_TOUCH, 0);
    acknowledgeAlarm();
    return;
  }
}

void dwinTask() {
  if (waitingForModeRead && (millis() - modeReadRequestMs >= DWIN_READ_TIMEOUT_MS)) {
    waitingForModeRead = false;
    Serial.println("[MODE] Timeout waiting for VP 0x2000 read response");
  }
  while (dwinSerial.available()) {
    uint8_t incomingByte = dwinSerial.read();
    if (dwinBufferIndex == 0 && incomingByte != 0x5A) continue;
    if (dwinBufferIndex == 1 && incomingByte != 0xA5) { dwinBufferIndex = 0; continue; }

    dwinBuffer[dwinBufferIndex++] = incomingByte;
    if (dwinBufferIndex >= 3) {
      uint8_t expectedLength = dwinBuffer[2] + 3;
      if (expectedLength > sizeof(dwinBuffer)) { dwinBufferIndex = 0; continue; }
      if (dwinBufferIndex >= expectedLength) {
        handleDWINPacket(dwinBuffer, expectedLength);
        dwinBufferIndex = 0;
      }
    }
    if (dwinBufferIndex >= sizeof(dwinBuffer)) dwinBufferIndex = 0;
  }
}

// =====================================================
// 16. MQTT & WIFI TASKS
// =====================================================
void publishCommandAck(const char* action, bool success) {
  if (!mqttClient.connected()) return;
  StaticJsonDocument<256> ackDoc;
  ackDoc["action"]           = action;
  ackDoc["success"]          = success;
  ackDoc["applied_setpoint"] = appliedSetpoint;
  ackDoc["alarm_state"]      = (int)alarmState;
  ackDoc["alarm_text"]       = effectiveAlarmDisplayText();
  ackDoc["door_status"]      = doorDisplayText();
  ackDoc["door_alarm"]       = doorAlarmActive;
  ackDoc["door_alarm_acknowledged"] = doorAlarmAcknowledged;
  ackDoc["cooling_mode"]     = coolingModeName(activeCoolingMode);

  char buffer[256];
  size_t len = serializeJson(ackDoc, buffer, sizeof(buffer));
  mqttClient.publish(TOPIC_ACK, buffer, len);
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  StaticJsonDocument<256> doc;
  if (deserializeJson(doc, payload, length)) return;

  if (doc.containsKey("setpoint_c")) {
    float newSetpoint = doc["setpoint_c"];
    bool valid = (!isnan(newSetpoint) && newSetpoint >= -55.0 && newSetpoint <= 125.0);
    if (valid) applySetpoint(newSetpoint);
    publishCommandAck("setpoint_c", valid);
  }
  if (doc.containsKey("alarm_ack") && doc["alarm_ack"].as<bool>()) {
    acknowledgeAlarm();
    publishCommandAck("alarm_ack", true);
  }
}

void wifiTask() {
  if (WiFi.status() == WL_CONNECTED) return;
  if (millis() - lastWiFiAttempt < WIFI_RETRY_MS) return;

  lastWiFiAttempt = millis();
  Serial.println("[WiFi] Reconnecting using NVS credentials...");
  WiFi.disconnect();
  WiFi.begin(storedSSID.c_str(), storedPass.c_str());
}

void mqttTask() {
  if (WiFi.status() != WL_CONNECTED || mqttClient.connected()) return;
  if (millis() - lastMQTTAttempt < MQTT_RETRY_MS) return;

  lastMQTTAttempt = millis();
  Serial.println("[MQTT] Connecting...");
  if (mqttClient.connect(mqttClientId.c_str(), TOPIC_STATUS, 0, true, "offline")) {
    Serial.println("[MQTT] Connected");
    mqttClient.publish(TOPIC_STATUS, "online", true);
    mqttClient.subscribe(TOPIC_COMMAND);
  }
}

void telemetryTask() {
  if (!mqttClient.connected()) return;
  if (millis() - lastTelemetryPublish < TELEMETRY_INTERVAL_MS) return;

  lastTelemetryPublish = millis();
  StaticJsonDocument<512> doc;

  if (sensorValid && !isnan(actualTemperature)) doc["actual_temp"] = actualTemperature;
  else doc["actual_temp"] = nullptr;

  doc["requested_setpoint"] = requestedSetpoint;
  doc["applied_setpoint"]   = appliedSetpoint;
  doc["upper_threshold"]    = upperThreshold();
  doc["lower_threshold"]    = lowerThreshold();
  doc["setpoint_reached"]   = isSetpointReached();
  doc["alarm_state"]        = (int)alarmState;
  doc["alarm_text"]         = effectiveAlarmDisplayText();
  doc["door_status"]        = doorDisplayText();
  doc["door_alarm"]         = doorAlarmActive;
  doc["door_alarm_acknowledged"] = doorAlarmAcknowledged;
  doc["cooling_mode"]       = coolingModeName(activeCoolingMode);
  doc["cooling_mode_value"] = activeCoolingMode;
  doc["mqtt_connected"]     = mqttClient.connected();
  doc["fix_setpoint"]       = fixSetpointLatched;
  doc["ack_timer_active"]   = ackTimerActive;
  doc["alarm_delay_active"] = alarmTimerActive;

  if (ackTimerActive) {
    unsigned long elapsed = millis() - ackStartTime;
    doc["ack_remaining_seconds"] = (elapsed >= ACK_TIMEOUT_MS) ? 0 : (ACK_TIMEOUT_MS - elapsed) / 1000;
  } else {
    doc["ack_remaining_seconds"] = 0;
  }

  char output[512];
  size_t outputLength = serializeJson(doc, output, sizeof(output));
  mqttClient.publish(TOPIC_TELEMETRY, output, outputLength);
}

// =====================================================
// 17. SETUP & LOOP
// =====================================================
void setup() {
  Serial.begin(115200);
  dwinSerial.begin(115200, SERIAL_8N1, DWIN_RX_PIN, DWIN_TX_PIN);

  // Load saved Wi-Fi, Setpoint, and Mode from NVS
  loadSettingsFromNVS();

  // TTP223 Door Sensor
  pinMode(DOOR_SENSOR_PIN, INPUT);
  rawTouchReading = digitalRead(DOOR_SENSOR_PIN);
  debouncedTouchReading = rawTouchReading;
  lastDebounceMs = millis();
  touchArmed = (debouncedTouchReading == LOW);

  doorState = DOOR_CLOSE;
  doorOpenTimerActive = false;
  doorOpenStartTime = 0;
  doorAlarmActive = false;
  doorAlarmAcknowledged = false;
  doorAckStartTime = 0;

  // DS18B20 Sensor
  pinMode(ONE_WIRE_PIN, INPUT_PULLUP);
  sensors.begin();
  sensors.setResolution(12);
  sensors.setWaitForConversion(true);
  sensors.requestTemperatures();
  float initTemp = sensors.getTempCByIndex(0);

  if (initTemp != DEVICE_DISCONNECTED_C && !isnan(initTemp) && initTemp >= -55.0 && initTemp <= 125.0) {
    actualTemperature    = initTemp;
    sensorValid          = true;
    hasGoodSensorReading = true;
    lastSensorGoodTime   = millis();
  } else {
    sensorValid = false;
  }
  sensors.setWaitForConversion(false);

  // Initial DWIN Display Sync
  updateDWINTemperature();
  updateDWINSetpoint();
  dwinWriteVP(VP_REQUESTED_SP, (int16_t)round(requestedSetpoint * 10.0));
  dwinWriteVP(VP_MODE_ACTIVE, (int16_t)activeCoolingMode);
  dwinWriteVP(VP_MODE_SELECTED, (int16_t)activeCoolingMode);
  updateDWINDoorStatus(true);
  syncAlarmDisplay(true);

  // Wi-Fi Connection with WiFiManager Captive Portal Fallback
  WiFi.mode(WIFI_STA);
  Serial.print("[WiFi] Connecting to NVS SSID: ");
  Serial.println(storedSSID);
  WiFi.begin(storedSSID.c_str(), storedPass.c_str());

  unsigned long startAttempt = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 12000UL) {
    delay(300);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WiFi] Failed to connect. Starting WiFiManager Captive Portal...");
    wm.setConfigPortalTimeout(180); // 3-minute timeout before continuing offline
    if (wm.startConfigPortal(AP_NAME, AP_PASSWORD)) {
      Serial.println("[WiFiManager] Connected! Saving new credentials to NVS...");
      saveWiFiToNVS(WiFi.SSID(), WiFi.psk());
    } else {
      Serial.println("[WiFiManager] Portal timed out. Running in offline mode.");
    }
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[WiFi] Connected! IP Address: ");
    Serial.println(WiFi.localIP());

    // Start mDNS so you can always access http://coldstorage.local/
    if (MDNS.begin("coldstorage")) {
      Serial.println("[mDNS] Started! Open: http://coldstorage.local");
      MDNS.addService("http", "tcp", 80);
    }
  }

  // Start WebServer (Dashboard at / , Wi-Fi Settings at /wifi)
  setupWebServer();

  // Unique MQTT Client ID
  uint64_t chipId = ESP.getEfuseMac();
  char idBuffer[40];
  snprintf(idBuffer, sizeof(idBuffer), "coldstorage_room1_%04X%08X",
           (uint16_t)(chipId >> 32), (uint32_t)chipId);
  mqttClientId = String(idBuffer);

  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);
  mqttClient.setBufferSize(512);

  lastDisplayedMQTTState = -1;
  updateMQTTIcon();
}

void loop() {
  server.handleClient();
  dwinTask();
  doorTask();
  sensorTask();
  alarmTask();
  wifiTask();
  mqttTask();
  mqttClient.loop();
  updateMQTTIcon();
  telemetryTask();
}