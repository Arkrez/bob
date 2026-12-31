// Remote-controlled robotic hand, for a Seeed XIAO ESP32-C3.
// Arduino IDE: install "esp32 by Espressif Systems" in the Boards Manager, pick XIAO_ESP32C3, edit config.h, upload.
// Nothing else to install. The servos stay limp until the control page wakes the hand.
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "config.h"
#include "hand_core.h"

static const int PINS[JOINTS] = SERVO_PINS;
static HandCore hand;
static WiFiUDP udp;
static Preferences store;
static bool driving = false;
static uint32_t lastReport = 0, lastTry = 0, wiggleUntil = 0;
static bool listening = false;

// 50 pulses a second, 14 bits: 16384 steps in 20 ms
static void servoOn(int j) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PINS[j], 50, 14);
#else
  ledcSetup(j, 50, 14); ledcAttachPin(PINS[j], j);
#endif
}
static void servoPulse(int j, float us) {
  uint32_t duty = lroundf(us * 16384 / 20000);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PINS[j], duty);
#else
  ledcWrite(j, duty);
#endif
}

static void load() {
  store.begin("hand", false);
  String n = store.getString("name", ""); if (n.length()) strlcpy(hand.name, n.c_str(), sizeof hand.name);
  store.getBytes("trim", hand.trim, sizeof hand.trim);
  store.getBytes("rev", hand.reversed, sizeof hand.reversed);
}
static void save() {
  store.putString("name", hand.name);
  store.putBytes("trim", hand.trim, sizeof hand.trim);
  store.putBytes("rev", hand.reversed, sizeof hand.reversed);
}

void setup() {
  Serial.begin(115200);
  for (int j = 0; j < JOINTS; j++) { pinMode(PINS[j], OUTPUT); digitalWrite(PINS[j], LOW); servoOn(j); servoPulse(j, 0); }
  uint8_t m[6]; WiFi.mode(WIFI_STA); WiFi.macAddress(m);
  snprintf(hand.id, sizeof hand.id, "%02x%02x%02x%02x%02x%02x", m[0], m[1], m[2], m[3], m[4], m[5]);
  snprintf(hand.name, sizeof hand.name, "Hand %02X%02X", m[4], m[5]);
  strlcpy(hand.key, FLEET_KEY, sizeof hand.key);
  load();
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_NAME, WIFI_PASSWORD);
  snprintf(hand.boot, sizeof hand.boot, "%08lx", (unsigned long)esp_random());
  Serial.printf("%s, id %s\n", hand.name, hand.id);
}

void loop() {
  uint32_t now = millis();
  if (WiFi.status() == WL_CONNECTED) {
    if (!listening) { listening = udp.begin(UDP_PORT); Serial.println(WiFi.localIP()); }
    for (int k = 0; k < 8; k++) {
      int size = udp.parsePacket(); if (size <= 0) break;
      char b[256]; int n = udp.read(b, sizeof b - 1);
      if (n > 0) hand.receive(b, n, now);
    }
    uint32_t every = hand.moving() ? 200 : 500;
    if (now - lastReport >= every) {
      lastReport = now;
      char out[256]; int n = hand.report(out, sizeof out, WiFi.RSSI());
      udp.beginPacket(IPAddress(255, 255, 255, 255), UDP_PORT + 1);
      udp.write((const uint8_t *)out, n); udp.endPacket();
    }
  } else {
    listening = false;
    if (now - lastTry > 15000) { lastTry = now; WiFi.reconnect(); }
  }

  hand.step(now);
  if (hand.identify) { hand.identify = false; wiggleUntil = now + 1500; }
  bool on = !hand.limp();
  for (int j = 0; j < JOINTS; j++) {
    float us = hand.pulse(j);
    if (j == INDEX && (int32_t)(wiggleUntil - now) > 0) us += 40 * sinf(now * 0.025f);
    servoPulse(j, on ? us : 0);
  }
  if (on != driving) { driving = on; Serial.println(on ? "awake" : "limp"); }
  if (hand.saveNeeded) { hand.saveNeeded = false; save(); }
  delay(5);
}
