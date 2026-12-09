/*
  Ухаалаг гэрийн макет — ESP32 (Arduino IDE)
  Сангууд (Library Manager): Adafruit SSD1306, Adafruit GFX Library,
  DHT sensor library (Adafruit), Adafruit Unified Sensor, ESP32Servo, PubSubClient
  Board: "ESP32 Dev Module"
  Бүх орон нутгийн логик (хаалга, гэрэл, сэнс) интернэтгүй ч ажиллана.
*/
#include "secrets.h"
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHT.h>
#include <ESP32Servo.h>

// ================== ТОХИРГОО (өөрийнхөөрөө солино) ==================
const char* WIFI_SSID  = "Bujin";
const char* WIFI_PASS  = "12345678";
const char* MQTT_HOST  = "swiftqueen-4cfdb9fd.a03.euc1.aws.hivemq.cloud";  // HiveMQ Cloud host
const int   MQTT_PORT  = 8883;
const char* MQTT_USER  = "iotProjectBujiimaa";
const char* MQTT_PASS  = "12345678";
const char* TOPIC_BASE = "smarthome/mn-demo-2026";      // давтагдашгүй нэр сонго

#define DHTTYPE DHT22            // DHT11 бол DHT11 болго
const float SHUNT_OHMS = 0.1;    // INA226 модуль дээрх R100 = 0.1 Ом
const bool RELAY_ACTIVE_LOW = true; // Ихэнх relay module LOW дохиогоор асдаг

// Пинүүд
#define PIN_SDA 21
#define PIN_SCL 22
#define PIN_DHT 4
#define PIN_TRIG 18
#define PIN_ECHO 19
#define PIN_SERVO 13
#define PIN_PIR 27
#define PIN_LIGHT 34
#define PIN_GAS 35
#define PIN_BUZZER 26      // low-level trigger: LOW = дуугарна
#define PIN_LAMP 25        // шар LED
#define PIN_FAN 32         // Relay module-ийн IN пин (хуучин транзисторын GPIO-г хэвээр ашиглана)
#define PIN_LED_RED 14
#define PIN_LED_GREEN 23
#define PIN_LED_BLUE 33

// Логикийн параметрүүд
const bool  DARK_IS_HIGH   = true;   // харанхуйд AO утга ихэсдэг бол true, багасдаг бол false
const int   DARK_ON_LEVEL  = 2600;   // энэ түвшнээс харанхуй гэж үзнэ (0..4095)
const int   DARK_OFF_LEVEL = 2200;
const unsigned long LAMP_HOLD_MS = 20000;  // хөдөлгөөнгүй болсноос хойш гэрэл унтрах хугацаа
const float DOOR_OPEN_CM = 10.0;
const unsigned long DOOR_HOLD_MS = 3000;
const bool  DOOR_BEEP_ENABLED = true;      // хаалга онгойход баазер дуугарах эсэх
const int   DOOR_CLOSED_ANGLE = 110;
const int   DOOR_OPEN_ANGLE   = 10;
const int   GAS_DELTA = 100;               // суурь түвшнээс энэ хэмжээгээр өсвөл дохио
const unsigned long GAS_WARMUP_MS = 60000;
// ==================================================================

enum Mode { M_AUTO, M_ON, M_OFF };
const char* modeName(Mode m) { return m == M_AUTO ? "AUTO" : (m == M_ON ? "ON" : "OFF"); }

Adafruit_SSD1306 display(128, 64, &Wire, -1);
DHT dht(PIN_DHT, DHTTYPE);
Servo doorServo;
WiFiClientSecure net;
PubSubClient mqtt(net);

bool oledOk = false, inaOk = false;
const uint8_t INA_ADDR = 0x40;

float temp = NAN, hum = NAN, dist = -1;
int lightRaw = 0, gasRaw = 0, gasBase = 0;
bool isDark = false, motion = false, doorOpen = false, lampOn = false, fanOn = false;
bool gasAlarm = false, muted = false, gasReady = false;
float busV = NAN, curMA = NAN;
Mode lampMode = M_AUTO, fanMode = M_AUTO;
float fanThr = 30.0;
unsigned long lastMotion = 0, lastNear = 0, gasSum = 0, gasCnt = 0;
bool publishNow = true;
unsigned long doorBeepStart = 0;  // хаалга онгойсон мөч (0 = дуут дохио идэвхгүй)

String tp(const char* suffix) { return String(TOPIC_BASE) + suffix; }

// ---------- INA226 (шууд регистр уншина, сан хэрэггүй) ----------
bool inaRead16(uint8_t reg, int16_t &val) {
  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)INA_ADDR, (uint8_t)2) != 2) return false;
  int hi = Wire.read(), lo = Wire.read();
  val = (int16_t)((hi << 8) | lo);
  return true;
}
void inaInit() {
  Wire.beginTransmission(INA_ADDR);
  inaOk = (Wire.endTransmission() == 0);
  if (inaOk) {  // 16 дундаж
    Wire.beginTransmission(INA_ADDR);
    Wire.write(0x00); Wire.write(0x45); Wire.write(0x27);
    Wire.endTransmission();
  }
}
void inaUpdate() {
  if (!inaOk) return;
  int16_t sh, bus;
  if (inaRead16(0x01, sh) && inaRead16(0x02, bus)) {
    busV = bus * 0.00125f;
    curMA = (sh * 0.0025f / SHUNT_OHMS);       // мВ / Ом = мА
    if (curMA < 0) curMA = 0;
  }
}

// ---------- Мэдрэгчүүд ----------
int readAvg(int pin) {
  long s = 0;
  for (int i = 0; i < 8; i++) s += analogRead(pin);
  return s / 8;
}
float readDistanceCm() {
  digitalWrite(PIN_TRIG, LOW); delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long d = pulseIn(PIN_ECHO, HIGH, 25000UL);
  if (d == 0) return -1;
  return d * 0.0343f / 2.0f;
}

// ---------- Логик ----------
void setDoor(bool open) {
  doorOpen = open;
  doorServo.write(open ? DOOR_OPEN_ANGLE : DOOR_CLOSED_ANGLE);
  if (open && DOOR_BEEP_ENABLED) { unsigned long m = millis(); doorBeepStart = m ? m : 1; }  // "биб-биб" эхлүүлнэ
  publishNow = true;
}
void updateDoor(unsigned long now) {
  static unsigned long t = 0; static int nearCnt = 0;
  if (now - t < 100) return;
  t = now;
  dist = readDistanceCm();
  bool near = (dist > 0 && dist < DOOR_OPEN_CM);
  if (near) {
    lastNear = now;
    if (!doorOpen && ++nearCnt >= 2) setDoor(true);
  } else nearCnt = 0;
  if (doorOpen && now - lastNear > DOOR_HOLD_MS) setDoor(false);
}
void updateLamp(unsigned long now) {
  motion = digitalRead(PIN_PIR);
  if (motion) lastMotion = now;
  bool active = lastMotion != 0 && (now - lastMotion < LAMP_HOLD_MS);
  bool prev = lampOn;
  if (lampMode == M_ON) lampOn = true;
  else if (lampMode == M_OFF) lampOn = false;
  else {
    if (!lampOn) { if (isDark && motion) lampOn = true; }  // ассан гэрэл мэдрэгчид нөлөөлж болох тул зөвхөн асаахад ашиглана
    else if (!active) lampOn = false;
  }
  if (lampOn != prev) publishNow = true;
  digitalWrite(PIN_LAMP, lampOn);
}
void updateFan() {
  bool prev = fanOn;
  if (fanMode == M_ON) fanOn = true;
  else if (fanMode == M_OFF) fanOn = false;
  else if (!isnan(temp)) {
    if (temp >= fanThr) fanOn = true;
    else if (temp <= fanThr - 1.0) fanOn = false;
  }
  if (fanOn != prev) publishNow = true;
  // Relay-ийн оролтыг асаах/унтраах логикт хөрвүүлнэ.
  digitalWrite(PIN_FAN, RELAY_ACTIVE_LOW ? (fanOn ? LOW : HIGH) : (fanOn ? HIGH : LOW));
}
void updateGas(unsigned long now) {
  gasRaw = readAvg(PIN_GAS);
  if (!gasReady) {                       // халаалтын сүүлийн 10 сек-ийн дундаж = суурь
    if (now > GAS_WARMUP_MS - 10000) { gasSum += gasRaw; gasCnt++; }
    if (now > GAS_WARMUP_MS && gasCnt > 0) { gasBase = gasSum / gasCnt; gasReady = true; }
    return;
  }
  bool prev = gasAlarm;
  if (gasRaw > gasBase + GAS_DELTA) gasAlarm = true;
  else if (gasRaw < gasBase + GAS_DELTA - 150) gasAlarm = false;
  if (gasAlarm != prev) publishNow = true;
}
void updateLights(unsigned long now) {
  int darkness = DARK_IS_HIGH ? lightRaw : 4095 - lightRaw;
  if (darkness > DARK_ON_LEVEL) isDark = true;
  else if (darkness < DARK_OFF_LEVEL) isDark = false;

  digitalWrite(PIN_LED_GREEN, doorOpen);
  digitalWrite(PIN_LED_RED, gasAlarm ? ((now / 250) % 2) : LOW);
  bool wifi = WiFi.status() == WL_CONNECTED;
  digitalWrite(PIN_LED_BLUE, mqtt.connected() ? HIGH : (wifi ? ((now / 500) % 2) : LOW));
  // 1) Хийн (MQ-2) дохио — өмнөх шигээ, mute-аар хаагдана
  bool gasBeep = gasAlarm && !muted && ((now / 250) % 2);
  // 2) Хаалга онгойход богино "биб-биб": 0-150мс дуу, 150-250 чимээгүй, 250-400 дуу
  bool doorBeep = false;
  if (doorBeepStart != 0) {
    unsigned long e = millis() - doorBeepStart;   // setDoor() millis()-ээр тэмдэглэсэн тул энд ч millis()
    if (e < 150 || (e >= 250 && e < 400)) doorBeep = true;
    else if (e >= 400) doorBeepStart = 0;
  }
  bool beep = gasBeep || doorBeep;
  digitalWrite(PIN_BUZZER, beep ? LOW : HIGH);
}

// ---------- OLED ----------
void drawOled() {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print("WiFi:"); display.print(WiFi.status() == WL_CONNECTED ? "OK" : "--");
  display.print(" MQTT:"); display.print(mqtt.connected() ? "OK" : "--");
  display.setTextSize(2);
  display.setCursor(0, 11);
  display.print("T: ");
  if (isnan(temp)) display.print("--"); else { display.print(temp, 1); display.write(248); display.print("C"); }
  display.setCursor(0, 29);
  display.print("H: ");
  if (isnan(hum)) display.print("--"); else { display.print(hum, 0); display.print("%"); }
  display.setTextSize(1);
  display.setCursor(0, 48);
  display.print("Fan:"); display.print(fanOn ? "ON " : "OFF"); display.print(" Lamp:"); display.print(lampOn ? "ON" : "OFF");
  display.setCursor(0, 57);
  display.print("Door:"); display.print(doorOpen ? "OPEN " : "SHUT "); display.print("Gas:");
  display.print(!gasReady ? "WARM" : (gasAlarm ? "ALRM" : "OK"));
  display.display();
}

// ---------- MQTT ----------
Mode parseMode(const char* s, Mode cur) {
  if (!strcasecmp(s, "AUTO")) return M_AUTO;
  if (!strcasecmp(s, "ON")) return M_ON;
  if (!strcasecmp(s, "OFF")) return M_OFF;
  return cur;
}
void onMessage(char* topic, byte* payload, unsigned int len) {
  char msg[24];
  if (len >= sizeof(msg)) len = sizeof(msg) - 1;
  memcpy(msg, payload, len); msg[len] = 0;
  String t(topic);
  if (t.endsWith("/cmd/lamp")) lampMode = parseMode(msg, lampMode);
  else if (t.endsWith("/cmd/fan")) fanMode = parseMode(msg, fanMode);
  else if (t.endsWith("/cmd/thr")) { float v = atof(msg); if (v >= 15 && v <= 45) fanThr = v; }
  else if (t.endsWith("/cmd/mute")) muted = (msg[0] == '1');
  publishNow = true;
}
void fmtF(char* d, size_t n, float v, int dec) {
  if (isnan(v)) snprintf(d, n, "null"); else snprintf(d, n, "%.*f", dec, v);
}
void publishTelemetry() {
  char t[12], h[12], ds[12], vb[12], cu[12], buf[512];
  fmtF(t, sizeof t, temp, 1); fmtF(h, sizeof h, hum, 1);
  fmtF(ds, sizeof ds, dist, 0); fmtF(vb, sizeof vb, busV, 2); fmtF(cu, sizeof cu, curMA, 0);
  snprintf(buf, sizeof buf,
    "{\"t\":%s,\"h\":%s,\"light\":%d,\"dark\":%d,\"motion\":%d,\"dist\":%s,\"door\":%d,"
    "\"lamp\":%d,\"lampMode\":\"%s\",\"fan\":%d,\"fanMode\":\"%s\",\"thr\":%.1f,"
    "\"gas\":%d,\"gasBase\":%d,\"gasReady\":%d,\"gasAlarm\":%d,\"mute\":%d,"
    "\"vbus\":%s,\"cur\":%s,\"rssi\":%d,\"up\":%lu}",
    t, h, lightRaw, isDark, motion, ds, doorOpen, lampOn, modeName(lampMode), fanOn, modeName(fanMode),
    fanThr, gasRaw, gasBase, gasReady, gasAlarm, muted, vb, cu, WiFi.RSSI(), millis() / 1000);
  mqtt.publish(tp("/telemetry").c_str(), buf, true);
}
void mqttLoop(unsigned long now) {
  static unsigned long lastTry = 0, lastPub = 0, lastWifi = 0;
  if (WiFi.status() != WL_CONNECTED) {
    if (now - lastWifi > 10000) { lastWifi = now; WiFi.disconnect(); WiFi.begin(WIFI_SSID, WIFI_PASS); }
    return;
  }
  if (!mqtt.connected()) {
    if (now - lastTry > 15000 || lastTry == 0) {
      lastTry = now ? now : 1;
      String id = "esp32-" + String((uint32_t)ESP.getEfuseMac(), HEX);
      if (mqtt.connect(id.c_str(), MQTT_USER, MQTT_PASS, tp("/status").c_str(), 0, true, "offline")) {
        mqtt.publish(tp("/status").c_str(), "online", true);
        mqtt.subscribe(tp("/cmd/#").c_str());
        publishNow = true;
      }
    }
    return;
  }
  mqtt.loop();
  if (publishNow && now - lastPub > 800) { publishNow = false; lastPub = now; publishTelemetry(); }
  else if (now - lastPub > 5000) { lastPub = now; publishTelemetry(); }
}

// ---------- setup / loop ----------
void setup() {
  Serial.begin(115200);
  pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, HIGH);   // чимээгүй (LOW = дуугарна)
  pinMode(PIN_FAN, OUTPUT);
  // Асаах үед сэнс санамсаргүй асахаас сэргийлж relay-г OFF төлөвт эхлүүлнэ.
  digitalWrite(PIN_FAN, RELAY_ACTIVE_LOW ? HIGH : LOW);
  pinMode(PIN_LAMP, OUTPUT); pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT); pinMode(PIN_LED_BLUE, OUTPUT);
  pinMode(PIN_TRIG, OUTPUT); pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_PIR, INPUT_PULLDOWN);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_LIGHT, ADC_11db);
  analogSetPinAttenuation(PIN_GAS, ADC_11db);

  Wire.begin(PIN_SDA, PIN_SCL);
  oledOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (oledOk) { display.cp437(true); display.clearDisplay(); display.display(); }
  inaInit();
  dht.begin();

  doorServo.setPeriodHertz(50);
  doorServo.attach(PIN_SERVO, 500, 2400);
  doorServo.write(DOOR_CLOSED_ANGLE);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  net.setInsecure();               // TLS нэвтэрсэн ч сертификат шалгахгүй (сургалтын төсөлд хангалттай)
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMessage);
  mqtt.setBufferSize(768);
  Serial.printf("OLED:%d INA226:%d\n", oledOk, inaOk);
}

void loop() {
  unsigned long now = millis();
  static unsigned long tDht = 0, tAn = 0, tOled = 0, tIna = 0, tDbg = 0;

  if (now - tAn > 200) {
    tAn = now;
    lightRaw = readAvg(PIN_LIGHT);
    updateGas(now);
  }
  if (now - tDht > 2500) {
    tDht = now;
    float t = dht.readTemperature(), h = dht.readHumidity();
    if (!isnan(t)) temp = t;
    if (!isnan(h)) hum = h;
  }
  if (now - tIna > 500) { tIna = now; inaUpdate(); }

  updateDoor(now);
  updateLamp(now);
  updateFan();
  updateLights(now);
  mqttLoop(now);

  if (now - tOled > 500) { tOled = now; drawOled(); }
  if (now - tDbg > 2000) {
    tDbg = now;
    Serial.printf("T=%.1f H=%.1f light=%d dark=%d pir=%d dist=%.0f gas=%d(base %d) fan=%d lamp=%d I=%.0fmA\n",
                  temp, hum, lightRaw, isDark, motion, dist, gasRaw, gasBase, fanOn, lampOn, curMA);
  }
}
