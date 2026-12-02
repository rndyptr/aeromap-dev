/*
  AeroMap — ESP32 DOIT DevKit V1
  SHT31 + OLED SSD1306 + GPS NEO-M8N + ZH03B + Relay + MQTT (TLS) -> HiveMQ Cloud
  ==============================================================================
  Wiring: I2C SDA=21 SCL=22 | GPS RX=16 TX=17 | ZH03B RX=33 | Relay IN=25

  SEBELUM UPLOAD:
    1. Isi MQTT_PASSWORD dengan hasil rotasi di HiveMQ Console.
       Password lama sudah terekspos — rotasi dulu.
    2. Tools -> Partition Scheme -> "No OTA (2MB APP/2MB SPIFFS)"
       Default 1.2MB APP membuat sketch ini di ~81%; dengan 2MB turun ke ~51%.
    3. Backend HARUS diubah: payload punya field baru (pm25_dry, corr_flag,
       gamma, n, win_s, sats, hdop, ts). Jangan tertukar pm25 dengan pm25_dry.

  PERUBAHAN PENTING
  -----------------
  WIFI
    - Jaringan TERBUKA ditangani benar. WiFi.begin(ssid, "") TIDAK sama dengan
      "tanpa enkripsi" — ESP32 tetap mencoba asosiasi WPA dan gagal. Jaringan
      terbuka WAJIB WiFi.begin(ssid) satu argumen.
    - setSleep(false): hotspot HP sering memutus klien yang modem-sleep aktif.
    - Auto-reconnect di loop(). Versi lama menyerah permanen setelah 15 detik.
    - Gagal konek -> scan otomatis, cetak jaringan yang TERLIHAT ESP32.
      ESP32 hanya punya radio 2,4 GHz; SSID di 5 GHz tidak akan pernah muncul.

  SAMPLING JENDELA 2 MENIT
    ZH03B mengeluarkan frame ~1 Hz. Semua frame ditampung 120 detik, yang
    dikirim MEDIAN-nya. Sampel sesaat menangkap transien acak (motor, rokok);
    median dari ~120 sampel merepresentasikan lokasi. Jumlah sampel dikirim
    sebagai "n" supaya jendela tak lengkap bisa dibuang saat analisis.

  WARM-UP 45 DETIK
    Setelah relay menyalakan sensor, kipas dan ruang optik butuh waktu mencapai
    keadaan tunak. Sampel dalam 45 detik pertama DIBUANG.

  KOREKSI HANEL — FIELD TERPISAH
    pm25_dry = pm25_raw * (1 - RH/100)^gamma
    pm25 mentah TIDAK PERNAH ditimpa. Tanpa co-location dengan instrumen
    referensi, gamma hanyalah nilai literatur. Kalau nilai mentah ditimpa dan
    gamma keliru, data rusak permanen dan tidak bisa dihitung ulang.

  LAIN-LAIN
    - Kegagalan SHT31 tidak lagi memblokir data PM.
    - MQTT reconnect non-blocking + exponential backoff (versi lama memblokir
      loop ~5 detik; buffer UART GPS 256 B meluap dalam <0,3 detik -> fix rusak).
    - setBufferSize(512): payload ~300 byte, default 256 byte gagal diam-diam.
    - snprintf menggantikan String di jalur publish (fragmentasi heap).

  Library: PubSubClient, Adafruit_GFX, Adafruit_SSD1306, Adafruit_SHT31, TinyGPSPlus
*/

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_SHT31.h>
#include <TinyGPSPlus.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <math.h>

// ================= KREDENSIAL =================
const char* WIFI_SSID     = "vivoY";
const char* WIFI_PASSWORD = "";        // string kosong = jaringan terbuka

const char* MQTT_USERNAME = "aeromap-gemastik-fisika";
const char* MQTT_PASSWORD = "halahnyocot!";
// ==============================================

const char* MQTT_BROKER_HOST   = "31a065a3ab3548e29d1a8a58aedd9e88.s1.eu.hivemq.cloud";
const int   MQTT_BROKER_PORT   = 8883;
const char* MQTT_TOPIC         = "aeromap/AEROMAP-01/data";
const char* MQTT_CONTROL_TOPIC = "aeromap/AEROMAP-01/control";
const char* MQTT_STATUS_TOPIC  = "aeromap/AEROMAP-01/status";
const char* MQTT_CLIENT_ID     = "ESP32-AEROMAP-01";
const char* DEVICE_ID          = "AEROMAP-01";

WiFiClientSecure espClient;
PubSubClient mqttClient(espClient);

// ---------------- Jendela sampling ----------------
const unsigned long SAMPLE_WINDOW_MS = 120000;  // 2 menit
const unsigned long ZH_WARMUP_MS     = 45000;
const unsigned long ZH_TIMEOUT       = 5000;
const int MAX_SAMPLES = 160;                    // 2 menit @1 Hz = 120, +margin

uint16_t bufPm1[MAX_SAMPLES], bufPm25[MAX_SAMPLES], bufPm10[MAX_SAMPLES];
int  sampleCount = 0;
bool bufferOverflow = false;

double sumTemp = 0, sumHum = 0;
int envCount = 0;

unsigned long windowStartTime = 0;
unsigned long recordingStartTime =  0;
bool recordingActive = false;

// ---------------- Koreksi Hanel ----------------
// pm_dry = pm_ukur * (1 - aw)^gamma,  aw = RH/100,  gamma = 3*epsilon
// Literatur aerosol ambien perkotaan: gamma ~ 0,4-0,9.
const float HANEL_GAMMA = 0.60f;
const float RH_MIN_CORR = 60.0f;   // di bawah deliquescence, koreksi menambah bias
const float RH_MAX_CORR = 95.0f;   // di atas ini faktor divergen + risiko kabut

enum CorrFlag : uint8_t {
  CORR_NONE_LOW_RH = 0,
  CORR_APPLIED     = 1,
  CORR_REJECT_HIGH = 2,
  CORR_NO_RH       = 3
};

const char* corrFlagName(CorrFlag f) {
  switch (f) {
    case CORR_NONE_LOW_RH: return "none_low_rh";
    case CORR_APPLIED:     return "hanel";
    case CORR_REJECT_HIGH: return "reject_high_rh";
    default:               return "no_rh";
  }
}

CorrFlag hanelCorrect(float pmRaw, float rhPct, bool rhValid, float* out) {
  if (!rhValid || isnan(rhPct)) return CORR_NO_RH;
  if (rhPct < RH_MIN_CORR) { *out = pmRaw; return CORR_NONE_LOW_RH; }
  if (rhPct > RH_MAX_CORR) return CORR_REJECT_HIGH;
  float aw = rhPct / 100.0f;
  *out = pmRaw * powf(1.0f - aw, HANEL_GAMMA);
  return CORR_APPLIED;
}

// ---------------- I2C ----------------
#define SDA_PIN 21
#define SCL_PIN 22
#define OLED_ADDR     0x3C
#define SHT31_ADDR    0x44
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
Adafruit_SHT31 sht31 = Adafruit_SHT31();
bool oledOk = false, sht31Ok = false;
float temperature = NAN, humidity = NAN;

// ---------------- GPS ----------------
#define GPS_RX_PIN 16
#define GPS_TX_PIN 17
#define GPS_BAUD   9600
HardwareSerial GPSSerial(2);
TinyGPSPlus gps;

// ---------------- ZH03B ----------------
#define ZH_RX_PIN 33
#define ZH_BAUD   9600
HardwareSerial ZHSerial(1);
uint16_t pm1_0 = 0, pm2_5 = 0, pm10 = 0;
unsigned long lastZhFrameTime = 0;

// ---------------- Relay ----------------
#define RELAY_PIN 25
const bool RELAY_ACTIVE_HIGH = false;

// ---------------- Jaringan ----------------
unsigned long lastMqttAttempt = 0;
unsigned long mqttBackoff = 2000;
const unsigned long MQTT_BACKOFF_MAX = 30000;
unsigned long lastWifiCheck = 0;
const unsigned long WIFI_CHECK_INTERVAL = 10000;
int wifiFailCount = 0;

// ---------------- Display ----------------
unsigned long lastSensorRead = 0, lastDisplaySwitch = 0;
const unsigned long SENSOR_INTERVAL  = 1000;
const unsigned long DISPLAY_INTERVAL = 8000;
const int TOTAL_PAGES = 4;
int displayPage = 0;

uint16_t lastMedPm25 = 0;
float    lastPm25Dry = NAN;
CorrFlag lastCorrFlag = CORR_NO_RH;
int      lastWindowN = 0;

// ============================ FORWARD DECLARATIONS ============================
void setRelayRecording(bool active);
void publishRelayStatus();
void onMqttMessage(char* topic, byte* payload, unsigned int length);
void resetWindow();
void publishWindow();
bool connectWiFi(unsigned long timeoutMs);
void scanAndReport();
void scanI2C();
void readSHT31();
void readGPS();
void readZH03B();
void printDebugAll();
void updateOLED();
bool zhFresh();
bool inWarmup();

// ============================ WIFI ============================

const char* wifiStatusName(int s) {
  switch (s) {
    case WL_IDLE_STATUS:     return "IDLE";
    case WL_NO_SSID_AVAIL:   return "SSID TIDAK DITEMUKAN (band 5GHz? nama salah?)";
    case WL_SCAN_COMPLETED:  return "SCAN SELESAI";
    case WL_CONNECTED:       return "CONNECTED";
    case WL_CONNECT_FAILED:  return "AUTH GAGAL (password salah / WPA3 / OWE)";
    case WL_CONNECTION_LOST: return "KONEKSI HILANG";
    case WL_DISCONNECTED:    return "DISCONNECTED";
    default:                 return "?";
  }
}

void scanAndReport() {
  Serial.println("\n--- SCAN (ESP32 hanya melihat 2.4 GHz) ---");
  int n = WiFi.scanNetworks();
  if (n <= 0) {
    Serial.println("Tidak ada jaringan terdeteksi sama sekali.");
  } else {
    for (int i = 0; i < n; i++) {
      bool isTarget = (WiFi.SSID(i) == String(WIFI_SSID));
      Serial.printf("%s %-28s RSSI %4d  ch %2d  %s\n",
                    isTarget ? ">>" : "  ",
                    WiFi.SSID(i).c_str(), WiFi.RSSI(i), WiFi.channel(i),
                    WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? "TERBUKA" : "terenkripsi");
    }
  }
  WiFi.scanDelete();
  Serial.println("-------------------------------------------");
  Serial.println("  target tidak muncul  -> hotspot di 5GHz, atau SSID salah/tersembunyi");
  Serial.println("  muncul 'terenkripsi' -> jaringan TIDAK terbuka (bisa OWE, tak didukung)");
  Serial.println("  muncul, RSSI < -80   -> sinyal terlalu lemah, dekatkan HP\n");
}

bool connectWiFi(unsigned long timeoutMs) {
  bool openNetwork = (WIFI_PASSWORD == nullptr) || (strlen(WIFI_PASSWORD) == 0);

  Serial.printf("[WIFI] Menyambungkan ke \"%s\" (%s)...\n",
                WIFI_SSID, openNetwork ? "TERBUKA" : "dengan password");

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.disconnect(true);
  delay(100);

  // Cocokkan MAC ini dengan daftar perangkat di hotspot HP.
  // Kalau MAC MUNCUL di daftar connected tapi status di sini bukan CONNECTED,
  // masalahnya di DHCP, bukan asosiasi WiFi.
  Serial.printf("[WIFI] MAC ESP32: %s\n", WiFi.macAddress().c_str());

  // KUNCI: jaringan terbuka WAJIB satu argumen.
  if (openNetwork) WiFi.begin(WIFI_SSID);
  else             WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long start = millis();
  int lastStatus = -1;
  while (WiFi.status() != WL_CONNECTED && millis() - start < timeoutMs) {
    int s = WiFi.status();
    if (s != lastStatus) {
      Serial.printf("[WIFI] status=%d (%s)\n", s, wifiStatusName(s));
      lastStatus = s;
    }
    delay(250);
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[WIFI] OK — IP %s, RSSI %d dBm, ch %d\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI(), WiFi.channel());
    wifiFailCount = 0;
    return true;
  }

  int s = WiFi.status();
  Serial.printf("[WIFI] GAGAL — status akhir %d (%s)\n", s, wifiStatusName(s));
  wifiFailCount++;
  if (wifiFailCount == 1 || wifiFailCount % 5 == 0) scanAndReport();
  return false;
}

// ============================ SETUP ============================

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== AeroMap ESP32 — window 2 min + Hanel ===");

  pinMode(RELAY_PIN, OUTPUT);
  setRelayRecording(false);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  scanI2C();

  oledOk = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  if (oledOk) {
    display.cp437(true);
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("Booting...");
    display.display();
  }

  sht31Ok = sht31.begin(SHT31_ADDR);
  Serial.println(sht31Ok
    ? "[OK] SHT31 di 0x44"
    : "[WARN] SHT31 tidak terdeteksi — PM tetap direkam, tanpa koreksi Hanel.");

  GPSSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  ZHSerial.begin(ZH_BAUD, SERIAL_8N1, ZH_RX_PIN, -1);
  Serial.printf("[OK] Hanel gamma=%.2f, koreksi aktif %.0f-%.0f%% RH\n",
                HANEL_GAMMA, RH_MIN_CORR, RH_MAX_CORR);

  connectWiFi(20000);

  espClient.setInsecure();
  mqttClient.setServer(MQTT_BROKER_HOST, MQTT_BROKER_PORT);
  mqttClient.setCallback(onMqttMessage);
  mqttClient.setSocketTimeout(5);
  mqttClient.setBufferSize(512);
  mqttClient.setKeepAlive(60);
}

// ============================ MQTT ============================

void ensureMqttConnected() {
  if (mqttClient.connected()) { mqttBackoff = 2000; return; }
  if (WiFi.status() != WL_CONNECTED) return;
  if (millis() - lastMqttAttempt < mqttBackoff) return;
  lastMqttAttempt = millis();

  if (mqttClient.connect(MQTT_CLIENT_ID, MQTT_USERNAME, MQTT_PASSWORD)) {
    Serial.println("[MQTT] Terhubung ke HiveMQ Cloud");
    mqttClient.subscribe(MQTT_CONTROL_TOPIC);
    publishRelayStatus();
    mqttBackoff = 2000;
  } else {
    Serial.printf("[MQTT] Gagal, state=%d — retry dalam %lu ms\n",
                  mqttClient.state(), mqttBackoff);
    mqttBackoff = min(mqttBackoff * 2, MQTT_BACKOFF_MAX);
  }
}

void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  char msg[16] = {0};
  unsigned int n = length < sizeof(msg) - 1 ? length : sizeof(msg) - 1;
  for (unsigned int i = 0; i < n; i++) msg[i] = toupper(payload[i]);

  Serial.printf("[CONTROL] %s: %s\n", topic, msg);
  if      (strcmp(msg, "START") == 0) setRelayRecording(true);
  else if (strcmp(msg, "STOP")  == 0) setRelayRecording(false);
  else Serial.println("[CONTROL] Perintah tidak dikenal.");
}

void setRelayRecording(bool active) {
  recordingActive = active;

  if (active) {
    recordingStartTime = millis();
    lastZhFrameTime = 0;
    pm1_0 = pm2_5 = pm10 = 0;
    resetWindow();
    Serial.printf("[RELAY] START — warm-up %lu s sebelum sampel dihitung\n",
                  ZH_WARMUP_MS / 1000);
  } else {
    Serial.println("[RELAY] STOP — idle");
  }

  bool pinState = RELAY_ACTIVE_HIGH ? active : !active;
  digitalWrite(RELAY_PIN, pinState ? HIGH : LOW);
  publishRelayStatus();
}

void publishRelayStatus() {
  if (!mqttClient.connected()) return;
  char p[48];
  snprintf(p, sizeof(p), "{\"recording\":%s}", recordingActive ? "true" : "false");
  mqttClient.publish(MQTT_STATUS_TOPIC, p, true);
}

// ============================ JENDELA SAMPLING ============================

void resetWindow() {
  sampleCount = 0;
  bufferOverflow = false;
  sumTemp = sumHum = 0;
  envCount = 0;
  windowStartTime = millis();
}

void addSample(uint16_t p1, uint16_t p25, uint16_t p10) {
  if (sampleCount >= MAX_SAMPLES) { bufferOverflow = true; return; }
  bufPm1[sampleCount]  = p1;
  bufPm25[sampleCount] = p25;
  bufPm10[sampleCount] = p10;
  sampleCount++;
}

int cmpU16(const void* a, const void* b) {
  uint16_t x = *(const uint16_t*)a, y = *(const uint16_t*)b;
  return (x > y) - (x < y);
}

// Median lebih robust daripada rata-rata: lonjakan sesaat tidak menggeser
// nilai representatif lokasi.
uint16_t medianOf(uint16_t* src, int n) {
  if (n == 0) return 0;
  static uint16_t tmp[MAX_SAMPLES];
  memcpy(tmp, src, n * sizeof(uint16_t));
  qsort(tmp, n, sizeof(uint16_t), cmpU16);
  if (n % 2) return tmp[n / 2];
  return (uint16_t)((tmp[n / 2 - 1] + tmp[n / 2] + 1) / 2);
}

void publishWindow() {
  if (sampleCount == 0) {
    Serial.println("[WINDOW] Kosong — tidak ada frame ZH03B valid, tidak dikirim.");
    resetWindow();
    return;
  }
  if (!mqttClient.connected()) {
    Serial.printf("[WINDOW] MQTT down — %d sampel HILANG.\n", sampleCount);
    resetWindow();
    return;
  }

  uint16_t medPm1  = medianOf(bufPm1,  sampleCount);
  uint16_t medPm25 = medianOf(bufPm25, sampleCount);
  uint16_t medPm10 = medianOf(bufPm10, sampleCount);

  bool  envValid = (envCount > 0);
  float avgTemp  = envValid ? (float)(sumTemp / envCount) : NAN;
  float avgHum   = envValid ? (float)(sumHum  / envCount) : NAN;

  float pm25Dry = NAN;
  CorrFlag flag = hanelCorrect((float)medPm25, avgHum, envValid, &pm25Dry);

  char p[420];
  int n = snprintf(p, sizeof(p),
                   "{\"device\":\"%s\",\"pm1\":%u,\"pm25\":%u,\"pm10\":%u,"
                   "\"n\":%d,\"win_s\":%lu,\"corr_flag\":\"%s\"",
                   DEVICE_ID, medPm1, medPm25, medPm10,
                   sampleCount, SAMPLE_WINDOW_MS / 1000, corrFlagName(flag));

  // pm25 mentah SELALU dikirim di atas. pm25_dry hanya turunan.
  if (flag == CORR_APPLIED || flag == CORR_NONE_LOW_RH) {
    n += snprintf(p + n, sizeof(p) - n, ",\"pm25_dry\":%.2f,\"gamma\":%.2f",
                  pm25Dry, HANEL_GAMMA);
  }

  if (envValid) {
    n += snprintf(p + n, sizeof(p) - n, ",\"temp\":%.1f,\"hum\":%.1f", avgTemp, avgHum);
  }

  // lat/lon sebagai FIELD, bukan tag — tag lat/lon meledakkan cardinality InfluxDB
  if (gps.location.isValid()) {
    n += snprintf(p + n, sizeof(p) - n,
                  ",\"lat\":%.6f,\"lon\":%.6f,\"sats\":%d",
                  gps.location.lat(), gps.location.lng(), gps.satellites.value());
    if (gps.hdop.isValid())
      n += snprintf(p + n, sizeof(p) - n, ",\"hdop\":%.2f", gps.hdop.hdop());
  }

  if (gps.date.isValid() && gps.time.isValid() && gps.date.year() > 2020) {
    n += snprintf(p + n, sizeof(p) - n,
                  ",\"ts\":\"%04d-%02d-%02dT%02d:%02d:%02dZ\"",
                  gps.date.year(), gps.date.month(), gps.date.day(),
                  gps.time.hour(), gps.time.minute(), gps.time.second());
  }

  if (bufferOverflow) n += snprintf(p + n, sizeof(p) - n, ",\"buf_overflow\":true");
  snprintf(p + n, sizeof(p) - n, "}");

  bool ok = mqttClient.publish(MQTT_TOPIC, p);
  Serial.printf("[PUBLISH %s] %s\n", ok ? "OK" : "GAGAL", p);

  lastMedPm25  = medPm25;
  lastPm25Dry  = pm25Dry;
  lastCorrFlag = flag;
  lastWindowN  = sampleCount;

  resetWindow();
}

// ============================ LOOP ============================

void loop() {
  readGPS();
  readZH03B();

  if (millis() - lastWifiCheck > WIFI_CHECK_INTERVAL) {
    lastWifiCheck = millis();
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("[WIFI] Terputus — mencoba lagi...");
      connectWiFi(10000);
    }
  }

  ensureMqttConnected();
  mqttClient.loop();

  if (recordingActive && millis() - windowStartTime >= SAMPLE_WINDOW_MS) {
    publishWindow();
  }

  if (millis() - lastSensorRead >= SENSOR_INTERVAL) {
    lastSensorRead = millis();
    readSHT31();

    if (recordingActive && !inWarmup()
        && sht31Ok && !isnan(temperature) && !isnan(humidity)) {
      sumTemp += temperature;
      sumHum  += humidity;
      envCount++;
    }
    printDebugAll();
  }

  if (millis() - lastDisplaySwitch >= DISPLAY_INTERVAL) {
    lastDisplaySwitch = millis();
    displayPage = (displayPage + 1) % TOTAL_PAGES;
  }

  updateOLED();
}

// ============================ SENSOR ============================

void scanI2C() {
  Serial.println("--- Scanning I2C ---");
  uint8_t count = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) { Serial.printf("  0x%02X\n", addr); count++; }
  }
  Serial.printf("Total: %d\n", count);
}

void readSHT31() {
  if (!sht31Ok) return;
  temperature = sht31.readTemperature();
  humidity    = sht31.readHumidity();
}

void readGPS() {
  while (GPSSerial.available() > 0) gps.encode(GPSSerial.read());
}

void readZH03B() {
  static uint8_t buffer[24];
  static uint8_t idx = 0;

  while (ZHSerial.available() > 0) {
    uint8_t b = ZHSerial.read();
    if (idx == 0 && b != 0x42) continue;
    if (idx == 1 && b != 0x4D) { idx = 0; continue; }
    buffer[idx++] = b;

    if (idx >= 24) {
      idx = 0;
      uint16_t sum = 0;
      for (int i = 0; i < 22; i++) sum += buffer[i];
      uint16_t checksum = (buffer[22] << 8) | buffer[23];
      if (sum != checksum) continue;

      // VERIFIKASI offset ini terhadap datasheet ZH03B Anda.
      // Pada frame 24-byte kompatibel-PMS, indeks 4-9 dan 10-15 memuat dua set
      // berbeda (CF=1 vs atmospheric). Salah offset = seluruh dataset salah.
      pm1_0 = (buffer[10] << 8) | buffer[11];
      pm2_5 = (buffer[12] << 8) | buffer[13];
      pm10  = (buffer[14] << 8) | buffer[15];
      lastZhFrameTime = millis();

      if (recordingActive && !inWarmup()) addSample(pm1_0, pm2_5, pm10);
    }
  }
}

bool zhFresh()  { return lastZhFrameTime > 0 && (millis() - lastZhFrameTime) < ZH_TIMEOUT; }
bool inWarmup() { return recordingActive && (millis() - recordingStartTime) < ZH_WARMUP_MS; }

const char* pm25Quality(int v) {
  if (v <= 15) return "Baik";
  if (v <= 35) return "Sedang";
  if (v <= 55) return "Tidak Sehat";
  return "Bahaya";
}

void printDebugAll() {
  Serial.println("---- STATUS ----");
  if (sht31Ok && !isnan(temperature))
    Serial.printf("SHT31 : %.2fC | %.2f%%RH\n", temperature, humidity);
  Serial.printf("GPS   : sat=%u fix=%d hdop=%.2f\n",
                gps.satellites.value(), gps.location.isValid(),
                gps.hdop.isValid() ? gps.hdop.hdop() : -1.0);
  Serial.printf("ZH03B : PM1=%u PM2.5=%u PM10=%u fresh=%d\n",
                pm1_0, pm2_5, pm10, zhFresh());
  Serial.printf("Net   : WiFi=%s (%d dBm) MQTT=%s\n",
                WiFi.status() == WL_CONNECTED ? "UP" : "DOWN",
                WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0,
                mqttClient.connected() ? "UP" : "DOWN");
  if (!recordingActive) {
    Serial.println("Window: IDLE");
  } else if (inWarmup()) {
    Serial.printf("Window: WARM-UP, %lus tersisa\n",
                  (ZH_WARMUP_MS - (millis() - recordingStartTime)) / 1000);
  } else {
    Serial.printf("Window: n=%d, publish dalam %lus\n", sampleCount,
                  (SAMPLE_WINDOW_MS - (millis() - windowStartTime)) / 1000);
  }
  Serial.println("-----------------");
}

// ============================ OLED ============================

void printCentered(const String &text, int y, uint8_t size) {
  int16_t x1, y1; uint16_t w, h;
  display.setTextSize(size);
  display.getTextBounds(text, 0, y, &x1, &y1, &w, &h);
  display.setCursor((SCREEN_WIDTH - w) / 2, y);
  display.print(text);
}

void drawHeader(const char* title) {
  display.drawRoundRect(0, 0, SCREEN_WIDTH, SCREEN_HEIGHT, 4, SSD1306_WHITE);
  printCentered(title, 2, 1);
  display.drawFastHLine(4, 11, SCREEN_WIDTH - 8, SSD1306_WHITE);
  static bool blink = false;
  blink = !blink;
  if (blink) display.fillCircle(SCREEN_WIDTH - 4, 4, 2, SSD1306_WHITE);
}

void drawRow(int y, const char* label, const String &value) {
  display.setTextSize(1);
  display.setCursor(8, y);
  display.print(label);
  int16_t x1, y1; uint16_t w, h;
  display.getTextBounds(value, 0, y, &x1, &y1, &w, &h);
  display.setCursor(SCREEN_WIDTH - 8 - w, y);
  display.print(value);
}

void drawBadge(const char* text, int rightX, int y) {
  int w = 6 * strlen(text) + 6;
  int x = rightX - w;
  display.drawRoundRect(x, y, w, 9, 3, SSD1306_WHITE);
  display.setCursor(x + 3, y + 1);
  display.setTextSize(1);
  display.print(text);
}

void drawProgressBar(int x, int y, int w, int h, float frac) {
  display.drawRoundRect(x, y, w, h, 2, SSD1306_WHITE);
  int fillW = constrain((int)(frac * (w - 2)), 0, w - 2);
  if (fillW > 0) display.fillRoundRect(x + 1, y + 1, fillW, h - 2, 1, SSD1306_WHITE);
}

void drawEnvPage() {
  drawHeader("ENVIRONMENT");
  if (sht31Ok && !isnan(temperature)) {
    drawRow(18, "Suhu", String(temperature, 1) + " C");
    drawRow(30, "RH",   String(humidity, 1) + " %");
    display.drawFastHLine(6, 42, SCREEN_WIDTH - 12, SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(8, 46);
    if (humidity > RH_MAX_CORR)       display.print("RH>95: data ditolak");
    else if (humidity >= RH_MIN_CORR) display.print("Koreksi Hanel aktif");
    else                              display.print("RH<60: tanpa koreksi");
  } else {
    printCentered("SHT31 N/A", 26, 1);
    printCentered("PM tetap direkam", 40, 1);
  }
}

void drawGPSPage() {
  drawHeader("GPS MONITOR");
  if (gps.location.isValid()) {
    drawBadge("FIX", SCREEN_WIDTH - 6, 13);
    drawRow(26, "Lat", String(gps.location.lat(), 5));
    drawRow(36, "Lng", String(gps.location.lng(), 5));
    display.setCursor(8, 48);
    display.printf("Sat:%u  HDOP:%.1f", gps.satellites.value(),
                   gps.hdop.isValid() ? gps.hdop.hdop() : -1.0);
  } else {
    drawBadge("SEARCH", SCREEN_WIDTH - 6, 13);
    printCentered("Mencari sinyal GPS", 32, 1);
    printCentered("Sat:" + String(gps.satellites.value()), 44, 1);
  }
}

void drawAirPage() {
  drawHeader("AIR QUALITY");

  if (!recordingActive) {
    printCentered("Standby (idle)", 26, 1);
    printCentered("Tekan Start Recording", 38, 1);
    return;
  }

  if (inWarmup()) {
    unsigned long left = (ZH_WARMUP_MS - (millis() - recordingStartTime)) / 1000;
    printCentered("WARM-UP ZH03B", 20, 1);
    printCentered(String(left) + " s", 32, 2);
    drawProgressBar(8, 52, SCREEN_WIDTH - 16, 6,
                    1.0f - (float)left / (ZH_WARMUP_MS / 1000.0f));
    return;
  }

  if (!zhFresh()) {
    printCentered("Tidak ada frame", 26, 1);
    printCentered("cek wiring/relay", 38, 1);
    return;
  }

  drawRow(14, "PM2.5 now", String(pm2_5) + " ug/m3");
  if (lastWindowN > 0) {
    drawRow(24, "median", String(lastMedPm25));
    if (!isnan(lastPm25Dry) && lastCorrFlag == CORR_APPLIED)
      drawRow(34, "dry", String(lastPm25Dry, 1));
    else
      drawRow(34, "dry", String(corrFlagName(lastCorrFlag)));
  }

  display.drawFastHLine(6, 44, SCREEN_WIDTH - 12, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(8, 47);
  display.printf("n=%d", sampleCount);
  display.setCursor(60, 47);
  display.printf("%lus", (SAMPLE_WINDOW_MS - (millis() - windowStartTime)) / 1000);
  drawProgressBar(8, 56, SCREEN_WIDTH - 16, 5,
                  (float)(millis() - windowStartTime) / (float)SAMPLE_WINDOW_MS);
}

void drawNetPage() {
  drawHeader("WIFI + MQTT");
  bool up = (WiFi.status() == WL_CONNECTED);
  drawBadge(up ? "ONLINE" : "OFFLINE", SCREEN_WIDTH - 6, 13);

  display.setTextSize(1);
  if (up) {
    printCentered(String(WIFI_SSID), 24, 1);
    printCentered(WiFi.localIP().toString(), 34, 1);
    display.setCursor(8, 44);
    display.printf("RSSI %d dBm", WiFi.RSSI());
  } else {
    printCentered(String(WIFI_SSID), 24, 1);
    printCentered(wifiStatusName(WiFi.status()), 36, 1);
  }

  display.setCursor(8, 54);
  display.print("MQTT:");
  display.print(mqttClient.connected() ? "OK" : "DOWN");
  display.setCursor(72, 54);
  display.print(recordingActive ? "REC" : "IDLE");
}

void updateOLED() {
  static unsigned long lastRender = 0;
  if (millis() - lastRender < 400) return;
  lastRender = millis();
  if (!oledOk) return;

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  switch (displayPage) {
    case 0: drawEnvPage(); break;
    case 1: drawGPSPage(); break;
    case 2: drawAirPage(); break;
    case 3: drawNetPage(); break;
  }
  display.display();
}