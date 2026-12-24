#pragma once
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <esp_system.h>
#include <sys/time.h>
#include "FrostlineConfig.h"

#include <atomic>
namespace frostline {
static std::atomic<bool> online{false};
struct Reading {
  float temperature;
  bool alarm;
  int64_t timestamp;
};

static QueueHandle_t latest, history;
static String ackTopic;
static char pending[33] = {};

static int64_t nowMs() {
  timeval tv;
  gettimeofday(&tv, nullptr);
  return int64_t(tv.tv_sec) * 1000 + tv.tv_usec / 1000;
}

// Only the network worker reads the queue or touches pending.
static void onHistoryAck(char* topic, byte* data, unsigned int size) {
  if (ackTopic != topic || !pending[0] || size != 32 || memcmp(data, pending, 32)) return;
  Reading done;
  if (xQueueReceive(history, &done, 0) == pdTRUE) pending[0] = 0;
}

static bool sendReading(PubSubClient& client, const String& topic,
                        const Reading& r, const char* id = nullptr) {
  JsonDocument doc;
  doc["primary"] = "DS1";
  if (isfinite(r.temperature)) doc["sensors"]["DS1"] = r.temperature;
  else doc["sensors"]["DS1"] = nullptr;
  doc["alarm"] = r.alarm;
  doc["timestamp"] = r.timestamp;
  if (id) doc["id"] = id;
  uint8_t data[224];
  size_t n = serializeJson(doc, data, sizeof(data));
  return !doc.overflowed() && n < sizeof(data) && client.publish(topic.c_str(), data, n, false);
}

static void worker(void*) {
  WiFiClientSecure tls;
  tls.setCACert(CA);
  PubSubClient client(tls);
  client.setServer(HOST, PORT);
  client.setCallback(onHistoryAck);
  client.setBufferSize(512);
  const String prefix = String("device/") + DEVICE;
  const String liveTopic = prefix + "/live";
  const String historyTopic = prefix + "/history";
  ackTopic = historyTopic + "/ack";
  bool startedClock = false;
  uint32_t sentAt = 0;
  for (;;) {
    delay(50);
    if (WiFi.status() != WL_CONNECTED) {
      online = false;
      tls.stop();
      delay(1000);
      continue;
    }
    if (!startedClock) {
      configTime(0, 0, "pool.ntp.org", "time.google.com");
      startedClock = true;
    }
    // Wait for UTC before validating certificates and dating records.
    if (nowMs() < 1704067200000LL) { delay(1000); continue; }
    if (!client.connected()) {
      online = false;
      if (!client.connect(DEVICE, USER, PASSWORD) || !client.subscribe(ackTopic.c_str(), 1)) {
        Serial.printf("Frostline MQTT unavailable (%d)\n", client.state());
        tls.stop();
        delay(10000);
        continue;
      }
      Serial.println("Frostline MQTT connected");
      sentAt = millis() - 10000UL;
    }
    online = client.loop();
    if (!online.load()) continue;
    Reading r;
    if (xQueueReceive(latest, &r, 0) == pdTRUE && nowMs() - r.timestamp < 10000)
      sendReading(client, liveTopic, r);
    if (pending[0] && millis() - sentAt < 10000UL) continue;
    if (xQueuePeek(history, &r, 0) != pdTRUE) continue;
    if (!pending[0]) {
      for (int i = 0; i < 4; ++i)
        snprintf(pending + i * 8, 9, "%08lx", (unsigned long)esp_random());
    }
    sentAt = millis();
    if (!sendReading(client, historyTopic, r, pending)) tls.stop();
  }
}

static bool beginPublisher() {
  if (!HOST[0] || !DEVICE[0] || !USER[0] || !PASSWORD[0] || !CA[0]) {
    Serial.println("Frostline disabled: fill FrostlineConfig.h");
    return false;
  }
  latest = xQueueCreate(1, sizeof(Reading));
  history = xQueueCreate(60, sizeof(Reading));
  if (latest && history && xTaskCreate(worker, "Frostline", 12288, nullptr, 1, nullptr) == pdPASS)
    return true;
  if (latest) vQueueDelete(latest);
  if (history) vQueueDelete(history);
  Serial.println("Frostline publisher allocation failed");
  return false;
}

static void sample(float c, bool alarm) {
  static const bool enabled = beginPublisher();
  if (!enabled) return;
  Reading r{c, alarm, nowMs()};
  if (r.timestamp < 1704067200000LL) return;
  xQueueOverwrite(latest, &r);
  static uint32_t last = millis() - HISTORY_MS;
  const uint32_t tick = millis();
  if (tick - last < HISTORY_MS) return;
  last = tick;
  if (xQueueSend(history, &r, 0) != pdTRUE)
    Serial.println("Frostline history full: newest record skipped");
}
}

