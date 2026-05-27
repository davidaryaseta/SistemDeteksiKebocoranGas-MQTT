// ============================================================
// 1. LIBRARY
// ============================================================
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <UniversalTelegramBot.h>
#include <esp_wifi.h>


// ============================================================
// 2. KONFIGURASI PENGGUNA
// ============================================================

// --- WiFi ---
#define WIFI_SSID "SistemDeteksiGas"
#define WIFI_PASSWORD "MonitoringGasLPG"

// --- MQTT Broker ---
#define MQTT_BROKER "222.124.22.44"
#define MQTT_PORT 8295
#define MQTT_USER ""
#define MQTT_PASSWORD ""
#define MQTT_CLIENT_ID "ESP32_LPG_MON"

// --- Telegram ---
#define BOT_TOKEN "8087137904:AAFLlGnZQXrch6GF6j99pFybmMM8Q11Orfk"
#define CHAT_ID "1251101501"
#define TELEGRAM_INTERVAL_WASPADA 5000  // ms
#define TELEGRAM_INTERVAL_BAHAYA 3000   // ms


// ============================================================
// 3. TOPIK MQTT
// ============================================================

// Publish (ESP32 → Broker)
#define TOPIC_PPM "lpg/sensor/ppm"
#define TOPIC_STATUS "lpg/sensor/status"
#define TOPIC_VOLTAGE "lpg/sensor/voltage"
#define TOPIC_FAN_SPEED "lpg/fan/speed"
#define TOPIC_FAN_MODE "lpg/fan/mode"
#define TOPIC_SYS_JSON "lpg/system/status"
#define TOPIC_OVERRIDE_STATUS "lpg/override/status"  // [NEW v5.2] "1"=override aktif, "0"=normal

// Subscribe (Broker → ESP32)
#define TOPIC_CTRL_MODE "lpg/control/mode"
#define TOPIC_CTRL_FAN "lpg/control/fan"


// ============================================================
// 4. DEFINISI PIN
// ============================================================
#define MQ6_PIN 34
#define IN1_PIN 25
#define IN2_PIN 26
#define ENA_PIN 27
#define LED_HIJAU 32
#define LED_KUNING 33
#define LED_MERAH 14
#define BUZZER_PIN 18


// ============================================================
// 5. KONSTANTA SISTEM
// ============================================================

// --- PWM Fan ---
#define PWM_FREQ 1000
#define PWM_RES 8
#define PWM_MAX_VAL 255

// Duty cycle logis (%)
const float MIN_MOTOR_DC = 35.0;
const float DC_AMAN = 0.0;
const float DC_WASPADA = 50.0;
const float DC_BAHAYA = 100.0;

// --- Hardware Sensor MQ-6 ---
const float RL = 10.0;                               // Load resistor (kΩ)
const float Vc = 4.5;                                // Supply sensor (V)
const float R1_DIV = 10.0;                           // Pembagi tegangan R1 (kΩ)
const float R2_DIV = 20.0;                           // Pembagi tegangan R2 (kΩ)
const float VD_FACTOR = (R1_DIV + R2_DIV) / R2_DIV;  // = 1.5

// --- ADC ---
const int ADC_RES = 4095;   // 12-bit
const float ADC_VCC = 3.3;  // Tegangan referensi GPIO (V)

// --- Validasi Sensor ---
const float VO_MIN = 0.02;
const float VO_MAX = 4.40;
const float RS_MAX = 1000.0;
const float RS_MIN = 0.05;

// --- Ambang Batas PPM ---
const float PPM_AMAN = 200.0;
const float PPM_WASPADA = 500.0;
const float R0_DEFAULT = 10.0;  // Fallback R0 bila kalibrasi gagal


// ============================================================
// 6. KONSTANTA STATUS / MODE
// ============================================================

// Mode buzzer
#define BUZ_OFF 0
#define BUZ_LAMBAT 1
#define BUZ_CEPAT 2

// Mode fan
#define MODE_AUTO 0
#define MODE_MANUAL 1

// Timer
#define MQTT_RECONNECT_DELAY 5000
#define SENSOR_INTERVAL 2000


// ============================================================
// 7. VARIABEL GLOBAL
// ============================================================

float R0 = R0_DEFAULT;
String statusLama = "";

// [v5.1] Flag transisi masuk/keluar BAHAYA
bool wasInDanger = false;

// Shared state (diakses beberapa task)
volatile uint8_t buzzerMode = BUZ_OFF;
volatile uint8_t fanMode = MODE_AUTO;
volatile float manualFanDC = 0.0;
volatile uint8_t telegramStatusCode = 0;
volatile float telegramPPM = 0.0;

// Timer
unsigned long mqttReconMillis = 0;
unsigned long sensorPrevMillis = 0;

// Cache pembacaan sensor (Core 1 only)
float lastPPM = -1;
float lastVoltage = 0;
String lastStatus = "INIT";
float lastFanDC = 0;


// ============================================================
// 8. OBJEK KONEKSI
// ============================================================
WiFiClient espClient;
PubSubClient mqttClient(espClient);

WiFiClientSecure telegramSecureClient;
UniversalTelegramBot bot(BOT_TOKEN, telegramSecureClient);

SemaphoreHandle_t dataMutex = NULL;


// ============================================================
// 9. HELPER FUNCTIONS
// ============================================================

// Konversi duty cycle (%) → nilai PWM (0–255)
int dutyCycleToPWM(float dc_percent) {
  dc_percent = constrain(dc_percent, 0.0, 100.0);
  return (int)((dc_percent / 100.0) * (float)PWM_MAX_VAL);
}

// Petakan DC logis → DC efektif motor (agar tidak terlalu pelan)
float mapFanSpeed(float dc_input) {
  if (dc_input <= 0.0) return 0.0;
  return constrain(
    MIN_MOTOR_DC + (dc_input / 100.0) * (100.0 - MIN_MOTOR_DC),
    MIN_MOTOR_DC, 100.0);
}

// Hitung PPM LPG dari rasio Rs/R0 (kurva datasheet MQ-6)
float calculatePPM(float ratio) {
  if (ratio <= 0) return -1;
  return 1024.9 * pow(ratio, -2.366);
}

// Tentukan status berdasarkan PPM
String getStatus(float ppm) {
  if (ppm < 0) return "DATA INVALID";
  if (ppm < PPM_AMAN) return "AMAN";            // < 200 ppm
  if (ppm < PPM_WASPADA) return "WASPADA !!!";  // 200 - 500 ppm
  return "BAHAYA LPG !!!";                      // > 500 ppm
}


// ============================================================
// 10. FUNGSI SENSOR
// ============================================================

// Baca tegangan AO sensor (rata-rata 20 sampel)
float readVoltage() {
  long sum = 0;
  for (int i = 0; i < 20; i++) {
    sum += analogRead(MQ6_PIN);
    delay(5);
  }
  float avgADC = sum / 20.0;
  float vGPIO = (avgADC / ADC_RES) * ADC_VCC;
  return vGPIO * VD_FACTOR;  // Kompensasi pembagi tegangan
}

// Hitung resistansi sensor Rs (kΩ), return negatif bila invalid
float calculateRs(float Vo) {
  if (Vo < VO_MIN) return -1;  // Vo hampir 0
  if (Vo >= Vc) return -2;     // Vo melebihi supply
  if (Vo > VO_MAX) return -3;  // Vo terlalu besar
  float Rs = RL * (Vc - Vo) / Vo;
  if (Rs > RS_MAX) Rs = RS_MAX;
  if (Rs < RS_MIN) return -4;  // Rs terlalu kecil
  return Rs;
}

// Kalibrasi R0 di udara bersih (50 sampel)
float calibrateSensor() {
  float rsTotal = 0;
  int validN = 0;

  Serial.println("\n================================");
  Serial.println("  KALIBRASI R0 MQ-6");
  Serial.println("  >> Pastikan udara bersih! <<");
  Serial.println("================================");
  delay(3000);

  for (int i = 0; i < 50; i++) {
    float Vo = readVoltage();
    float Rs = calculateRs(Vo);
    Serial.printf("  [%02d/50] Vo=%.4fV  ", i + 1, Vo);

    if (Rs > 0) {
      rsTotal += Rs;
      validN++;
      Serial.printf("Rs=%.2f kΩ  OK\n", Rs);
    } else {
      Serial.printf("Rs=INVALID (code=%.0f)\n", Rs);
    }

    if (WiFi.status() == WL_CONNECTED && mqttClient.connected())
      mqttClient.loop();
    delay(500);
  }

  if (validN == 0) {
    Serial.println("  [ERROR] Kalibrasi GAGAL! Pakai R0 default.");
    return R0_DEFAULT;
  }

  float rsAir = rsTotal / validN;
  float R0cal = rsAir / 10.0;

  Serial.printf("\n  Valid      : %d/50\n", validN);
  Serial.printf("  Rs (udara) : %.2f kΩ\n", rsAir);
  Serial.printf("  R0 hasil   : %.4f kΩ\n", R0cal);

  if (R0cal < 0.5 || R0cal > 100.0) {
    Serial.println("  [WARN] R0 di luar rentang, pakai default.");
    R0cal = R0_DEFAULT;
  } else {
    Serial.println("  [OK] Kalibrasi berhasil!");
  }
  Serial.println("================================");
  return R0cal;
}


// ============================================================
// 11. KONTROL HARDWARE
// ============================================================

void initFan() {
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  ledcAttach(ENA_PIN, PWM_FREQ, PWM_RES);
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);
  ledcWrite(ENA_PIN, 0);
  Serial.println("[FAN] L298N diinisialisasi — Fan OFF");
}

void initIndicator() {
  pinMode(LED_HIJAU, OUTPUT);
  pinMode(LED_KUNING, OUTPUT);
  pinMode(LED_MERAH, OUTPUT);

  // Self-test: nyalakan semua sebentar
  digitalWrite(LED_HIJAU, HIGH);
  digitalWrite(LED_KUNING, HIGH);
  digitalWrite(LED_MERAH, HIGH);
  delay(500);
  digitalWrite(LED_HIJAU, LOW);
  digitalWrite(LED_KUNING, LOW);
  digitalWrite(LED_MERAH, LOW);

  Serial.println("[LED] Indikator siap");
}

void controlIndicator(String status) {
  digitalWrite(LED_HIJAU, LOW);
  digitalWrite(LED_KUNING, LOW);
  digitalWrite(LED_MERAH, LOW);

  if (status == "AMAN") {
    digitalWrite(LED_HIJAU, HIGH);
    buzzerMode = BUZ_OFF;
  } else if (status == "WASPADA !!!") {
    digitalWrite(LED_KUNING, HIGH);
    buzzerMode = BUZ_LAMBAT;
  } else if (status == "BAHAYA LPG !!!") {
    digitalWrite(LED_MERAH, HIGH);
    buzzerMode = BUZ_CEPAT;
  } else {
    buzzerMode = BUZ_OFF;
  }
}

void publishOverrideStatus(bool overrideActive) {
  if (!mqttClient.connected()) return;
  const char* val = overrideActive ? "1" : "0";
  mqttClient.publish(TOPIC_OVERRIDE_STATUS, val, true);  // retained
  Serial.printf("[MQTT][OVERRIDE] lpg/override/status = %s\n", val);
}

void controlFan(String status) {
  float dc = 0.0;
  String sourceInfo = "";

  // BAHAYA selalu override ke 100%, apapun modenya
  if (status == "BAHAYA LPG !!!") {
    dc = DC_BAHAYA;
    sourceInfo = "OVERRIDE — BAHAYA LPG (paksa 100%)";
  } else if (fanMode == MODE_AUTO) {
    dc = (status == "WASPADA !!!") ? DC_WASPADA : DC_AMAN;
    sourceInfo = "Mode AUTO";
  } else {
    dc = constrain(manualFanDC, 0.0, 100.0);
    sourceInfo = "Mode MANUAL";
  }

  lastFanDC = dc;

  float dc_efektif = (status == "BAHAYA LPG !!!") ? 100.0 : mapFanSpeed(dc);
  int pwmVal = dutyCycleToPWM(dc_efektif);
  float T = 1000.0 / (float)PWM_FREQ;

  // Gerakkan motor
  if (dc <= 0.0) {
    digitalWrite(IN1_PIN, LOW);
    digitalWrite(IN2_PIN, LOW);
    ledcWrite(ENA_PIN, 0);
  } else {
    digitalWrite(IN1_PIN, HIGH);
    digitalWrite(IN2_PIN, LOW);
    ledcWrite(ENA_PIN, pwmVal);
  }

  // ----------------------------------------------------------------
  // [FIX v5.1 + v5.2] Publish ke panel saat terjadi transisi
  // ----------------------------------------------------------------
  if (mqttClient.connected()) {

    if (status == "BAHAYA LPG !!!") {
      if (!wasInDanger) {
        // ── Baru masuk BAHAYA ──────────────────────────────────────
        // 1. Slider CONTROL FAN → 100 (integer, retained)
        mqttClient.publish(TOPIC_FAN_SPEED, "100", true);
        Serial.println("[MQTT][FIX] Override aktif → TOPIC_FAN_SPEED = 100");

        // 2. Override status → "1" (kunci tombol AUTO/MANUAL di panel)
        publishOverrideStatus(true);

        wasInDanger = true;
      }

    } else if (wasInDanger) {
      // ── Baru keluar dari BAHAYA ────────────────────────────────
      // 1. Slider CONTROL FAN → kembalikan ke nilai sebelumnya
      char buf[16];
      float restoreVal = (fanMode == MODE_MANUAL) ? manualFanDC : dc;
      snprintf(buf, sizeof(buf), "%d", (int)restoreVal);  // integer string
      mqttClient.publish(TOPIC_FAN_SPEED, buf, true);
      Serial.printf("[MQTT][FIX] Override selesai → restore TOPIC_FAN_SPEED = %s\n", buf);

      // 2. Override status → "0" (buka kunci tombol AUTO/MANUAL di panel)
      publishOverrideStatus(false);

      wasInDanger = false;
    }
  }

  Serial.println("-- PWM Fan (L298N) --");
  Serial.printf("  Sumber   : %s\n", sourceInfo.c_str());
  Serial.printf("  DC logis : %.1f%%\n", dc);
  Serial.printf("  DC motor : %.1f%%\n", dc_efektif);
  Serial.printf("  Frekuensi: %d Hz  |  T=%.3f ms  |  T_ON=%.3f ms\n",
                PWM_FREQ, T, (dc_efektif / 100.0) * T);
  Serial.printf("  PWM Val  : %d / %d\n", pwmVal, PWM_MAX_VAL);
  Serial.println("---------------------");
}


// ============================================================
// 12. MQTT
// ============================================================

void publishSensorData() {
  if (!mqttClient.connected()) return;

  char buf[32];

  // PPM
  dtostrf(lastPPM < 0 ? 0 : lastPPM, 1, 2, buf);
  mqttClient.publish(TOPIC_PPM, buf);

  // Status gas
  mqttClient.publish(TOPIC_STATUS, lastStatus.c_str());

  // Tegangan sensor
  dtostrf(lastVoltage, 1, 4, buf);
  mqttClient.publish(TOPIC_VOLTAGE, buf);

  // Fan speed — [FIX v5.2] publish sebagai integer string
  snprintf(buf, sizeof(buf), "%d", (int)lastFanDC);
  mqttClient.publish(TOPIC_FAN_SPEED, buf, true);

  // Mode fan
  const char* modeStr = (fanMode == MODE_AUTO) ? "AUTO" : "MANUAL";
  mqttClient.publish(TOPIC_FAN_MODE, modeStr, true);

  // Override status — pastikan retained selalu sinkron
  mqttClient.publish(TOPIC_OVERRIDE_STATUS,
                     wasInDanger ? "1" : "0", true);

  // JSON ringkasan sistem
  char json[300];
  snprintf(json, sizeof(json),
           "{\"ppm\":%.2f,\"status\":\"%s\",\"voltage\":%.4f,"
           "\"fan_dc\":%d,\"mode\":\"%s\",\"override\":%s}",
           lastPPM < 0 ? 0.0f : lastPPM,
           lastStatus.c_str(),
           lastVoltage,
           (int)lastFanDC,
           modeStr,
           wasInDanger ? "true" : "false");
  mqttClient.publish(TOPIC_SYS_JSON, json);

  Serial.printf("[MQTT] Publish → ppm=%.2f | %s | fan=%d%% | %s | override=%s\n",
                lastPPM, lastStatus.c_str(), (int)lastFanDC,
                modeStr, wasInDanger ? "ON" : "OFF");
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  char msg[64];
  unsigned int len = min(length, (unsigned int)63);
  memcpy(msg, payload, len);
  msg[len] = '\0';

  String message = String(msg);
  message.trim();
  Serial.printf("[MQTT] Terima → %s : %s\n", topic, msg);

  // ── Ganti mode fan (AUTO / MANUAL) ──────────────────────────────
  if (String(topic) == TOPIC_CTRL_MODE) {

    // [FIX v5.2] Tolak ganti mode saat override aktif
    if (lastStatus == "BAHAYA LPG !!!") {
      Serial.println("[MQTT] Ganti mode DITOLAK — override BAHAYA aktif");
      // Publish ulang override "1" agar tombol panel tetap terkunci
      publishOverrideStatus(true);
      // Publish ulang mode yang sedang berlaku
      mqttClient.publish(TOPIC_FAN_MODE,
                         fanMode == MODE_AUTO ? "AUTO" : "MANUAL", true);
      return;
    }

    if (message == "AUTO") fanMode = MODE_AUTO;
    else if (message == "MANUAL") fanMode = MODE_MANUAL;
    else {
      Serial.println("[MQTT] Payload mode tidak dikenal");
      return;
    }

    mqttClient.publish(TOPIC_FAN_MODE,
                       fanMode == MODE_AUTO ? "AUTO" : "MANUAL", true);
    Serial.printf("[MQTT] Mode fan: %s\n",
                  fanMode == MODE_AUTO ? "AUTO" : "MANUAL");
    return;
  }

  // ── Atur kecepatan fan manual ────────────────────────────────────
  if (String(topic) == TOPIC_CTRL_FAN) {

    // [FIX v5.2] Tolak perintah slider saat override aktif
    if (lastStatus == "BAHAYA LPG !!!") {
      Serial.println("[MQTT] Perintah fan DITOLAK — BAHAYA override 100%");
      // Kembalikan slider ke 100 agar tidak bergeser di panel
      mqttClient.publish(TOPIC_FAN_SPEED, "100", true);
      return;
    }

    if (fanMode != MODE_MANUAL) {
      Serial.println("[MQTT] Diabaikan — mode AUTO aktif");
      return;
    }

    float requestedDC = message.toFloat();
    if (requestedDC < 0 || requestedDC > 100) {
      Serial.println("[MQTT] Nilai fan di luar rentang 0–100");
      return;
    }

    manualFanDC = requestedDC;
    lastFanDC = manualFanDC;

    float dc_efektif = mapFanSpeed(manualFanDC);
    int pwmVal = dutyCycleToPWM(dc_efektif);

    if (manualFanDC <= 0.0) {
      digitalWrite(IN1_PIN, LOW);
      digitalWrite(IN2_PIN, LOW);
      ledcWrite(ENA_PIN, 0);
    } else {
      digitalWrite(IN1_PIN, HIGH);
      digitalWrite(IN2_PIN, LOW);
      ledcWrite(ENA_PIN, pwmVal);
    }

    // [FIX v5.2] Publish sebagai integer
    char buf[16];
    snprintf(buf, sizeof(buf), "%d", (int)manualFanDC);
    mqttClient.publish(TOPIC_FAN_SPEED, buf, true);

    Serial.printf("[MQTT] Fan manual: %.1f%% → motor %.1f%% (PWM=%d)\n",
                  manualFanDC, dc_efektif, pwmVal);
  }
}

void connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;

  Serial.printf("[WiFi] Menghubungkan ke %s ...\n", WIFI_SSID);
  WiFi.disconnect(true);
  delay(100);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long t = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t < 10000) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[WiFi] Terhubung! IP: %s\n",
                  WiFi.localIP().toString().c_str());
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);  // Nonaktifkan modem sleep → ADC stabil
  } else {
    Serial.println("[WiFi] Gagal terhubung dalam 10 detik.");
  }
}

bool connectMQTT() {
  if (mqttClient.connected()) return true;
  if (WiFi.status() != WL_CONNECTED) return false;

  unsigned long now = millis();
  if (now - mqttReconMillis < MQTT_RECONNECT_DELAY) return false;
  mqttReconMillis = now;

  Serial.printf("[MQTT] Menghubungkan ke %s:%d ...\n", MQTT_BROKER, MQTT_PORT);

  bool ok = (strlen(MQTT_USER) > 0)
              ? mqttClient.connect(MQTT_CLIENT_ID, MQTT_USER, MQTT_PASSWORD)
              : mqttClient.connect(MQTT_CLIENT_ID);

  if (ok) {
    Serial.println("[MQTT] Terhubung!");
    mqttClient.subscribe(TOPIC_CTRL_MODE);
    mqttClient.subscribe(TOPIC_CTRL_FAN);

    // Publish state awal saat (re)connect
    mqttClient.publish(TOPIC_FAN_MODE,
                       fanMode == MODE_AUTO ? "AUTO" : "MANUAL", true);
    mqttClient.publish(TOPIC_FAN_SPEED, "0", true);
    mqttClient.publish(TOPIC_OVERRIDE_STATUS, "0", true);  // [NEW v5.2]
  } else {
    Serial.printf("[MQTT] Gagal (rc=%d) — coba lagi dalam 5 detik\n",
                  mqttClient.state());
  }
  return ok;
}


// ============================================================
// 13. FREERTOS TASKS
// ============================================================

// Task Buzzer — Core 0
void buzzerTask(void* parameter) {
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  Serial.println("[BUZ] Buzzer siap");

  for (;;) {
    switch (buzzerMode) {
      case BUZ_LAMBAT:
        digitalWrite(BUZZER_PIN, HIGH);
        vTaskDelay(pdMS_TO_TICKS(200));
        digitalWrite(BUZZER_PIN, LOW);
        vTaskDelay(pdMS_TO_TICKS(800));
        break;
      case BUZ_CEPAT:
        digitalWrite(BUZZER_PIN, HIGH);
        vTaskDelay(pdMS_TO_TICKS(100));
        digitalWrite(BUZZER_PIN, LOW);
        vTaskDelay(pdMS_TO_TICKS(100));
        break;
      default:
        digitalWrite(BUZZER_PIN, LOW);
        vTaskDelay(pdMS_TO_TICKS(50));
        break;
    }
  }
}

// Task Telegram — Core 0
void telegramTask(void* parameter) {
  telegramSecureClient.setInsecure();
  telegramSecureClient.setTimeout(15);
  Serial.println("[TELEGRAM] Task siap di Core 0");
  vTaskDelay(pdMS_TO_TICKS(8000));  // Tunggu WiFi + MQTT stabil

  unsigned long lastSent = 0;
  uint8_t lastSentCode = 0;

  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      vTaskDelay(pdMS_TO_TICKS(2000));
      continue;
    }

    uint8_t statusCode = 0;
    float ppm = 0.0;
    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
      statusCode = telegramStatusCode;
      ppm = telegramPPM;
      xSemaphoreGive(dataMutex);
    } else {
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }

    if (statusCode == 0) {
      if (lastSentCode != 0) {
        Serial.println("[TELEGRAM] Status kembali AMAN");
        lastSentCode = 0;
        lastSent = 0;
      }
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }

    unsigned long interval = (statusCode == 2)
                               ? TELEGRAM_INTERVAL_BAHAYA
                               : TELEGRAM_INTERVAL_WASPADA;
    bool statusBerubah = (statusCode != lastSentCode);
    bool waktunya = (millis() - lastSent >= interval);
    if (!statusBerubah && !waktunya) {
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }

    char ppmStr[16], pesan[600];
    dtostrf(ppm, 1, 1, ppmStr);

    if (statusCode == 2) {
      snprintf(pesan, sizeof(pesan),
               "*BAHAYA LPG TERDETEKSI!*\n"
               "━━━━━━━━━━━━━━━━━━━━━\n"
               "*Status  :* BAHAYA LPG !!!\n"
               "*PPM LPG :* %s ppm\n"
               "━━━━━━━━━━━━━━━━━━━━━\n"
               "*SEGERA VENTILASI RUANGAN!*\n"
               "*JAUHKAN DARI SUMBER API!*\n"
               "*MATIKAN KOMPOR / REGULATOR!*",
               ppmStr);
    } else {
      snprintf(pesan, sizeof(pesan),
               "*PERINGATAN: GAS LPG WASPADA*\n"
               "━━━━━━━━━━━━━━━━━━━━━\n"
               "*Status  :* WASPADA !!!\n"
               "*PPM LPG :* %s ppm\n"
               "━━━━━━━━━━━━━━━━━━━━━\n"
               "Gas mulai terdeteksi. Pantau kondisi ruangan.",
               ppmStr);
    }

    Serial.printf("[TELEGRAM] Mengirim → code=%d\n", statusCode);
    if (bot.sendMessage(CHAT_ID, pesan, "Markdown")) {
      Serial.println("[TELEGRAM] ✓ Terkirim!");
      lastSent = millis();
      lastSentCode = statusCode;
    } else {
      Serial.println("[TELEGRAM] ✗ Gagal, retry nanti");
      lastSent = millis() - (interval * 3 / 4);
    }

    vTaskDelay(pdMS_TO_TICKS(500));
  }
}


// ============================================================
// 14. SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  analogReadResolution(12);

  initFan();
  initIndicator();

  dataMutex = xSemaphoreCreateMutex();
  if (!dataMutex) {
    Serial.println("[ERROR] Gagal membuat mutex! Sistem berhenti.");
    while (1) delay(1000);
  }

  xTaskCreatePinnedToCore(buzzerTask, "BuzzerTask", 4096, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(telegramTask, "TelegramTask", 12288, NULL, 1, NULL, 0);
  Serial.println("[TASK] BuzzerTask + TelegramTask → Core 0");

  connectWiFi();
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);
  mqttClient.setKeepAlive(60);
  mqttClient.setBufferSize(768);
  connectMQTT();

  Serial.println("\n================================");
  Serial.println("  MQ-6 LPG MONITOR [v5.2]");
  Serial.printf("  WiFi  : %s\n", WIFI_SSID);
  Serial.printf("  MQTT  : %s:%d\n", MQTT_BROKER, MQTT_PORT);
  Serial.printf("  R0 default : %.1f kΩ\n", R0_DEFAULT);
  Serial.println("================================\n");

  Serial.println("[INFO] Pre-heating sensor 60 detik...");
  for (int i = 60; i > 0; i--) {
    if (i % 10 == 0)
      Serial.printf("  Sisa %ds | Vo=%.4fV\n", i, readVoltage());
    if (WiFi.status() == WL_CONNECTED && mqttClient.connected())
      mqttClient.loop();
    delay(1000);
  }
  Serial.println("[INFO] Pre-heating selesai!");

  R0 = calibrateSensor();
  Serial.printf("\n[INFO] R0 = %.4f kΩ | Monitoring dimulai!\n\n", R0);
}


// ============================================================
// 15. LOOP UTAMA — Core 1
// ============================================================
void loop() {

  // Jaga koneksi
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WiFi] Terputus, reconnect...");
    connectWiFi();
    return;
  }
  if (!mqttClient.connected()) connectMQTT();
  mqttClient.loop();

  // Baca sensor setiap SENSOR_INTERVAL ms
  unsigned long now = millis();
  if (now - sensorPrevMillis < SENSOR_INTERVAL) return;
  sensorPrevMillis = now;

  float Vo = readVoltage();
  float Rs = calculateRs(Vo);
  lastVoltage = Vo;

  Serial.printf("\n====== MQ-6 READING ======\nVo: %.4fV\n", Vo);

  // Data tidak valid → semua output mati
  if (Rs < 0) {
    digitalWrite(IN1_PIN, LOW);
    digitalWrite(IN2_PIN, LOW);
    ledcWrite(ENA_PIN, 0);
    digitalWrite(LED_HIJAU, LOW);
    digitalWrite(LED_KUNING, LOW);
    digitalWrite(LED_MERAH, LOW);
    buzzerMode = BUZ_OFF;
    lastStatus = "DATA INVALID";
    lastPPM = -1;
    lastFanDC = 0;

    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      telegramStatusCode = 0;
      telegramPPM = -1;
      xSemaphoreGive(dataMutex);
    }

    // Pastikan override dilepas jika sebelumnya aktif
    if (wasInDanger) {
      publishOverrideStatus(false);
      wasInDanger = false;
    }

    Serial.printf("Rs: INVALID (code=%.0f)\n", Rs);
    Serial.println("Fan: OFF | LED: OFF | Buzzer: OFF");
    Serial.println("==========================");
    publishSensorData();
    return;
  }

  // Hitung PPM & status
  float ratio = Rs / R0;
  float ppm = calculatePPM(ratio);
  String status = getStatus(ppm);

  lastPPM = ppm;
  lastStatus = status;

  if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    telegramStatusCode = (status == "BAHAYA LPG !!!") ? 2
                         : (status == "WASPADA !!!")  ? 1
                                                      : 0;
    telegramPPM = ppm;
    xSemaphoreGive(dataMutex);
  }

  Serial.printf("Rs=%.2fkΩ | R0=%.4fkΩ | Rs/R0=%.4f\n", Rs, R0, ratio);
  Serial.printf("PPM=%.2f | Status=%s | Fan=%s | Override=%s\n",
                ppm, status.c_str(),
                fanMode == MODE_AUTO ? "AUTO" : "MANUAL",
                wasInDanger ? "ON" : "OFF");

  if (status != statusLama) {
    Serial.printf("[!] STATUS BERUBAH: %s → %s\n",
                  statusLama.length() ? statusLama.c_str() : "-",
                  status.c_str());
    statusLama = status;
  }

  controlFan(status);
  controlIndicator(status);

  if (status == "BAHAYA LPG !!!" && fanMode == MODE_MANUAL)
    Serial.println("  !! Override aktif — MANUAL diabaikan saat BAHAYA");

  Serial.println("==========================");
  publishSensorData();
}
