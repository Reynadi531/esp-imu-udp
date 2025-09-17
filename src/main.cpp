#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <wifi_secret.h>
#include <target_secret.h>
#include <MPU6500_WE.h>
#include <Wire.h>
#include <NTPClient.h>
#include <time.h>
#include <EEPROM.h>

#define MPU_ADDR 0x68
#define EEPROM_SIZE 64
#define EEPROM_MAGIC 0x54524754u  // "TRGT"

MPU6500_WE MPU = MPU6500_WE(MPU_ADDR);

WiFiUDP udp;
WiFiUDP ntpUDP;
NTPClient timeClient(ntpUDP, "pool.ntp.org", 0, 60 * 60 * 1000);

// HTTP
WebServer server(80);

// Runtime controls
volatile bool g_stream_enabled = false;
volatile uint32_t imu_delay_ms = 50;   // default 50 ms
volatile bool g_calibrating = false;   // NEW: gate reads during calibration

// Target runtime (defaults from target_secret.h)
IPAddress g_target_ip = TARGET_IP;
uint16_t  g_target_port = TARGET_PORT;

static uint32_t pkt_seq = 0;

struct Timebase {
  time_t   epoch_s;
  uint32_t base_ms;
  bool     synced;
};
static Timebase g_timebase = {0, 0, false};

#if CONFIG_IDF_TARGET_ESP32 || CONFIG_IDF_TARGET_ESP32S3
  #define CORE_TIME 0
#else
  #define CORE_TIME 0
#endif

#if defined(ESP32)
  portMUX_TYPE g_timeMux = portMUX_INITIALIZER_UNLOCKED;
  #define LOCK_TIME()   portENTER_CRITICAL(&g_timeMux)
  #define UNLOCK_TIME() portEXIT_CRITICAL(&g_timeMux)
#else
  #define LOCK_TIME()
  #define UNLOCK_TIME()
#endif

// ---------- EEPROM persist ----------
struct PersistTarget {
  uint32_t magic;   // EEPROM_MAGIC
  uint32_t ip32;    // IPAddress as u32 (little-endian ok via IPAddress)
  uint16_t port;    // UDP target port
  uint16_t _pad;    // align
};

static void loadTargetFromEEPROM() {
  PersistTarget p{};
  EEPROM.get(0, p);
  if (p.magic == EEPROM_MAGIC && p.port >= 1 && p.port <= 65535) {
    IPAddress ip(p.ip32);
    if (ip != IPAddress(0,0,0,0)) {
      g_target_ip = ip;
      g_target_port = p.port;
      return;
    }
  }
  g_target_ip = TARGET_IP;
  g_target_port = TARGET_PORT;
}

static bool saveTargetToEEPROM(const IPAddress& ip, uint16_t port) {
  PersistTarget p{};
  p.magic = EEPROM_MAGIC;
  p.ip32  = (uint32_t)ip;
  p.port  = port;
  EEPROM.put(0, p);
  return EEPROM.commit();
}
// ------------------------------------

static void setTimebase(time_t epoch_s, uint32_t base_ms) {
  LOCK_TIME();
  g_timebase.epoch_s = epoch_s;
  g_timebase.base_ms = base_ms;
  g_timebase.synced  = (epoch_s != 0);
  UNLOCK_TIME();
}

static Timebase getTimebase() {
  Timebase tb;
  LOCK_TIME();
  tb = g_timebase;
  UNLOCK_TIME();
  return tb;
}

static uint64_t epochMillisNow() {
  Timebase tb = getTimebase();
  if (!tb.synced) return 0ULL;
  uint32_t delta = millis() - tb.base_ms;
  return (uint64_t)tb.epoch_s * 1000ULL + (uint64_t)delta;
}

static String iso8601_utc_ms(uint64_t epoch_ms) {
  if (epoch_ms == 0ULL) return String("1970-01-01T00:00:00.000Z");
  time_t secs = epoch_ms / 1000ULL;
  uint16_t ms = (uint16_t)(epoch_ms % 1000ULL);

  struct tm tm_utc;
  gmtime_r(&secs, &tm_utc);

  char buf[32];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02d.%03uZ",
           tm_utc.tm_year + 1900, tm_utc.tm_mon + 1, tm_utc.tm_mday,
           tm_utc.tm_hour, tm_utc.tm_min, tm_utc.tm_sec, ms);
  return String(buf);
}

// ---------- HTTP handlers ----------
static void handleStart() {
  g_stream_enabled = true;
  server.send(200, "application/json", "{\"stream\":\"on\"}");
}

static void handleStop() {
  g_stream_enabled = false;
  server.send(200, "application/json", "{\"stream\":\"off\"}");
}

static void handleToggle() {
  g_stream_enabled = !g_stream_enabled;
  server.send(200, "application/json", g_stream_enabled ? "{\"stream\":\"on\"}" : "{\"stream\":\"off\"}");
}

static void handleStatus() {
  String synced = getTimebase().synced ? "true" : "false";
  String ip = WiFi.localIP().toString();
  String tgt = g_target_ip.toString();
  String body = String("{\"ip\":\"") + ip +
                "\",\"stream\":\"" + (g_stream_enabled ? "on" : "off") +
                "\",\"ntp_synced\":" + synced +
                ",\"imu_delay_ms\":" + String(imu_delay_ms) +
                ",\"target_ip\":\"" + tgt +
                "\",\"target_port\":" + String(g_target_port) +
                ",\"calibrating\":" + String(g_calibrating ? "true" : "false") + "}";
  server.send(200, "application/json", body);
}

static void handleSetDelay() {
  if (server.hasArg("ms")) {
    uint32_t val = server.arg("ms").toInt();
    if (val < 10) val = 10;
    if (val > 2000) val = 2000;
    imu_delay_ms = val;
    server.send(200, "application/json", String("{\"imu_delay_ms\":") + val + "}");
  } else {
    server.send(400, "application/json", "{\"error\":\"missing ms param\"}");
  }
}

static void handleTargetGet() {
  String body = String("{\"target_ip\":\"") + g_target_ip.toString() +
                "\",\"target_port\":" + String(g_target_port) + "}";
  server.send(200, "application/json", body);
}

static void handleTargetSet() {
  if (!server.hasArg("ip") || !server.hasArg("port")) {
    server.send(400, "application/json", "{\"error\":\"need ip and port\"}");
    return;
  }
  IPAddress ip;
  if (!ip.fromString(server.arg("ip"))) {
    server.send(400, "application/json", "{\"error\":\"invalid ip\"}");
    return;
  }
  long p = server.arg("port").toInt();
  if (p < 1 || p > 65535) {
    server.send(400, "application/json", "{\"error\":\"invalid port\"}");
    return;
  }
  g_target_ip = ip;
  g_target_port = (uint16_t)p;
  bool ok = saveTargetToEEPROM(g_target_ip, g_target_port);
  String body = String("{\"saved\":") + (ok ? "true" : "false") +
                ",\"target_ip\":\"" + g_target_ip.toString() +
                "\",\"target_port\":" + String(g_target_port) + "}";
  server.send(200, "application/json", body);
}

static void handleTargetReset() {
  g_target_ip = TARGET_IP;
  g_target_port = TARGET_PORT;
  bool ok = saveTargetToEEPROM(g_target_ip, g_target_port);
  String body = String("{\"reset\":") + (ok ? "true" : "false") +
                ",\"target_ip\":\"" + g_target_ip.toString() +
                "\",\"target_port\":" + String(g_target_port) + "}";
  server.send(200, "application/json", body);
}

// NEW: recalibration endpoint
static void handleRecalibrate() {
  bool was_streaming = g_stream_enabled;
  g_stream_enabled = false;
  g_calibrating = true;

  // Optional settle time so device can be kept still
  delay(1000);

  // Run the library’s auto calibration
  bool ok = true;
  MPU.autoOffsets();

  g_calibrating = false;
  g_stream_enabled = was_streaming;

  String body = String("{\"recalibrated\":") + (ok ? "true" : "false") +
                ",\"stream_restored\":" + (was_streaming ? "true" : "false") + "}";
  server.send(200, "application/json", body);
}
// -----------------------------------

// ---------- Tasks ----------
static void httpTask(void *pv) {
  for (;;) {
    server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void ntpTask(void *pv) {
  for (;;) {
    if (timeClient.update()) {
      setTimebase(timeClient.getEpochTime(), millis());
    }
    vTaskDelay(pdMS_TO_TICKS(10 * 1000));
  }
}

void imuTask(void *pv) {
  TickType_t last_wake = xTaskGetTickCount();

  for (;;) {
    if (g_calibrating) {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    xyzFloat a = MPU.getGValues();
    xyzFloat g = MPU.getGyrValues();
    float tC   = MPU.getTemperature();

    TickType_t ticks = xTaskGetTickCount();
    uint32_t tick_ms = (uint32_t)(ticks * portTICK_PERIOD_MS);
    uint64_t now_ms  = epochMillisNow();
    String iso       = iso8601_utc_ms(now_ms);

    if (g_stream_enabled) {
      if (udp.beginPacket(g_target_ip, g_target_port) == 1) {
        // Build JSON string
        String payload = "{";
        payload += "\"timestamp\":\"" + iso + "\",";
        payload += "\"tick_ms\":" + String(tick_ms) + ",";
        payload += "\"seq\":" + String(pkt_seq++) + ",";
        payload += "\"accel\":{\"x\":" + String(a.x, 5) +
                   ",\"y\":" + String(a.y, 5) +
                   ",\"z\":" + String(a.z, 5) + "},";
        payload += "\"gyro\":{\"x\":" + String(g.x, 5) +
                   ",\"y\":" + String(g.y, 5) +
                   ",\"z\":" + String(g.z, 5) + "},";
        payload += "\"temp\":" + String(tC, 2);
        payload += "}";

        udp.print(payload);
        udp.endPacket();
      }
    }

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(imu_delay_ms));
  }
}
// ---------------------------

static void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("Connected. IP: ");
  Serial.println(WiFi.localIP());
}

void setup() {
  Serial.begin(115200);
  Wire.begin();

  if (!MPU.init()) {
    Serial.println("MPU6500 does not respond");
  } else {
    Serial.println("MPU6500 is connected");
  }

  Serial.println("Keep MPU6500 flat. Calibrating...");
  delay(1000);
  MPU.autoOffsets();
  Serial.println("Done");

  MPU.enableGyrDLPF();
  MPU.setGyrDLPF(MPU6500_DLPF_3);
  MPU.setSampleRateDivider(0);
  MPU.setGyrRange(MPU6500_GYRO_RANGE_500);
  MPU.setAccRange(MPU6500_ACC_RANGE_4G);
  MPU.enableAccDLPF(true);
  MPU.setAccDLPF(MPU6500_DLPF_3);
  delay(200);

  connectWiFi();

  if (!udp.begin(LOCAL_PORT)) {
    Serial.println("udp.begin failed");
  } else {
    Serial.print("UDP socket open on local port ");
    Serial.println(LOCAL_PORT);
  }

  // EEPROM init and load target
  EEPROM.begin(EEPROM_SIZE);
  loadTargetFromEEPROM();
  Serial.printf("Target at %s:%u\n", g_target_ip.toString().c_str(), g_target_port);

  // HTTP routes
  server.on("/stream/start",   HTTP_ANY, handleStart);
  server.on("/stream/stop",    HTTP_ANY, handleStop);
  server.on("/stream/toggle",  HTTP_ANY, handleToggle);
  server.on("/status",         HTTP_ANY, handleStatus);
  server.on("/imu/delay",      HTTP_ANY, handleSetDelay);
  server.on("/target/get",     HTTP_ANY, handleTargetGet);
  server.on("/target/set",     HTTP_ANY, handleTargetSet);
  server.on("/target/reset",   HTTP_ANY, handleTargetReset);
  server.on("/imu/recalibrate",HTTP_ANY, handleRecalibrate); // NEW route
  server.begin();
  Serial.println("HTTP: /stream/start, /stream/stop, /stream/toggle, /status, /imu/delay?ms=NN, /target/get, /target/set?ip=A.B.C.D&port=NNNN, /target/reset, /imu/recalibrate");

  // NTP
  timeClient.begin();
  if (timeClient.update()) {
    setTimebase(timeClient.getEpochTime(), millis());
  } else {
    setTimebase(0, 0);
  }

  // Tasks: imu and ntp on the same core
  xTaskCreatePinnedToCore(ntpTask, "ntpTask", 4096, nullptr, 2, nullptr, CORE_TIME);
  xTaskCreatePinnedToCore(imuTask, "imuTask", 4096, nullptr, 1, nullptr, CORE_TIME);
  xTaskCreatePinnedToCore(httpTask, "httpTask", 4096, nullptr, 1, nullptr, (CORE_TIME == 0) ? 1 : 0);
}

void loop() {
}
