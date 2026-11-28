#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <ESP8266HTTPUpdateServer.h>
#include <PubSubClient.h>
#include <Updater.h>
#include <EEPROM.h>
#include <time.h>
extern "C" {
  #include "user_interface.h"
}

// === АППАРАТНЫЕ КОНСТАНТЫ ===
#define TM_DIGITS 3                // Количество цифр на модуле TM1637: 2, 3 или 4
#define TM_BRIGHTNESS 1            // Яркость 0..7 (1 — безопасно для питания от GPIO13)
#define SPRAY_WHILE_CHARGING false // false = во время зарядки авто-пшики отключены
#define DEFAULT_TANK_SEC 3000      // Ёмкость полного бака в секундах распыления (~45-50 мл)
#define MAX_SLEEP_SEC 10800UL      // Макс. шаг глубокого сна (3 часа)

#define MOSFET_PIN 15              // AO3400: питание YN-ZT36A (есть внешние 10к на GND)
#define STDBY_PIN 12               // TP4056 STDBY через 1N4148 (LOW = заряд окончен)
#define TM_CLK_PIN 14              // TM1637 CLK
#define TM_DIO_PIN 4               // TM1637 DIO
#define TM_PWR_PIN 13              // Питание TM1637 VCC
#define PIR_PIN 5                  // AM312 OUT (опционально)
#define PIR_INHIBIT_PIN 2          // Блокировка импульса PIR на RST во время меню/OTA
#define USB_PIN 3                  // RX: детектор 5В от TP4056 IN+ (100к / 150к)
#define NIGHT_LED_PIN 0            // GPIO0: ночная подсветка (активный LOW)

const float VBAT_COEFF = 4.7037f / 1023.0f; // Делитель 1 МОм + 270 кОм

const char* apSsid = "Aroma-Diffuser";
const char* apPass = "12345678password";

ESP8266WebServer server(80);
ESP8266HTTPUpdateServer httpUpdater;
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

unsigned long apWindowStart = 0;
bool apForceSleep = false;
bool apForceSync = false;
uint16_t pendingSprayMs = 0;

// === СТРУКТУРА НАСТРОЕК В EEPROM ===
#define CFG_MAGIC 0xC0FFEE06
struct Config {
  uint32_t magic;
  uint8_t isDisabled;      // 0 = авто, 1 = пауза (OF)
  uint8_t sleepTimeMin;    // 5 (P1), 15 (P2), 30 (P3)
  uint16_t sprayMs;        // Длительность пшика в мс (500..30000)
  uint16_t tankMaxSec;     // Ресурс полного бака в сек
  uint16_t tankUsedSecEep; // Расход в EEPROM
  uint8_t pirEnabled;      // 0 = PIR выкл, 1 = PIR вкл
  uint8_t nightEnabled;    // 0 = выкл, 1 = ночной режим
  uint8_t nightStartH;     // Начало ночи (0..23)
  uint8_t nightEndH;       // Конец ночи (0..23)
  int8_t tzOffsetH;        // Часовой пояс (UTC+)
  uint8_t syncHours;       // Период выхода в NTP/MQTT (0=выкл, 1..24)
  uint8_t nightLedEnabled; // 1 = включать ночник при движении ночью
  uint8_t nightLedSec;     // Время свечения ночника (5..60 с)
  uint16_t mqttPort;
  char wifiSsid[33];
  char wifiPass[65];
  char mqttHost[48];
  char mqttUser[33];
  char mqttPass[33];
  char mqttTopic[33];
} cfg;

// === RTC-ПАМЯТЬ (сохраняется в Deep Sleep) ===
#define RTC_MAGIC 0xA55A5682
struct RtcState {
  uint32_t magic;
  uint8_t rfDisabled;
  uint8_t wantAp;
  uint8_t wantStaSync;
  uint8_t timeValid;
  uint16_t tankUsedSec;
  uint8_t tickMode;          // 0 = не проверяли, 1 = RTC-счётчик переживает сброс, 2 = нет
  uint8_t syncFails;         // подряд неудачных попыток Wi-Fi/NTP (пауза между попытками)
  uint32_t epochSec;
  uint32_t lastSyncEpoch;
  uint32_t lastSprayEpoch;
  uint32_t lastPlannedSleepSec;
  uint32_t sleepStartTicks;  // показание RTC-счётчика при уходе в сон (0 = метки нет)
} rtc;

float cachedVbat = 0;
int cachedPct = 0;

void loadConfig() {
  EEPROM.begin(sizeof(Config));
  EEPROM.get(0, cfg);
  if (cfg.magic != CFG_MAGIC) {
    memset(&cfg, 0, sizeof(cfg));
    cfg.magic = CFG_MAGIC;
    cfg.isDisabled = 0;
    cfg.sleepTimeMin = 15;
    cfg.sprayMs = 4000;
    cfg.tankMaxSec = DEFAULT_TANK_SEC;
    cfg.nightStartH = 23;
    cfg.nightEndH = 7;
    cfg.tzOffsetH = 3;
    cfg.syncHours = 6;
    cfg.nightLedEnabled = 1;
    cfg.nightLedSec = 15;
    cfg.mqttPort = 1883;
    strcpy(cfg.mqttTopic, "aroma");
    EEPROM.put(0, cfg);
    EEPROM.commit();
  }
}

void saveConfig() {
  EEPROM.put(0, cfg);
  EEPROM.commit();
}

void readRtc() {
  ESP.rtcUserMemoryRead(0, (uint32_t*)&rtc, sizeof(rtc));
  if (rtc.magic != RTC_MAGIC) {
    memset(&rtc, 0, sizeof(rtc));
    rtc.magic = RTC_MAGIC;
    rtc.tankUsedSec = cfg.tankUsedSecEep;
  }
}

void writeRtc() {
  ESP.rtcUserMemoryWrite(0, (uint32_t*)&rtc, sizeof(rtc));
}

// === УЧЁТ ВРЕМЕНИ СНА ===
// Раньше часы росли только на плановую длину сна при пробуждении по таймеру. Сон, прерванный
// PIR или кнопкой WAKE, не учитывался: часы замирали. Теперь реальное время сна берём из
// RTC-счётчика. Переживает ли он сброс по RST, заранее неизвестно, поэтому при каждом
// пробуждении по таймеру сверяем замер с плановым значением и запоминаем результат в tickMode.
uint32_t rtcTicksToSec(uint32_t ticks) {
  uint64_t us = ((uint64_t)ticks * system_rtc_clock_cali_proc()) >> 12;
  return (uint32_t)(us / 1000000ULL);
}

void accountSleepTime(bool timerWake) {
  uint32_t planned = rtc.lastPlannedSleepSec;
  bool haveStamp = (rtc.sleepStartTicks != 0);
  uint32_t measured = haveStamp ? rtcTicksToSec(system_get_rtc_time() - rtc.sleepStartTicks) : 0;
  rtc.sleepStartTicks = 0;

  if (timerWake) {
    rtc.epochSec += planned;                       // при пробуждении по таймеру истина известна
    if (haveStamp && planned >= 5) {
      uint32_t tol = planned / 5 + 3;
      bool ok = (measured + tol >= planned) && (measured <= planned + tol);
      rtc.tickMode = ok ? 1 : 2;
    }
  } else if (haveStamp && rtc.tickMode == 1 && measured <= planned + 60) {
    rtc.epochSec += measured;                      // сон прерван PIR или WAKE
  }
  writeRtc();
}

void addSprayUsage(uint16_t ms) {
  uint16_t sec = (ms + 500) / 1000;
  if (sec == 0) sec = 1;
  if (rtc.tankUsedSec < 65000) rtc.tankUsedSec += sec;
  rtc.lastSprayEpoch = rtc.epochSec;
  if (rtc.tankUsedSec - cfg.tankUsedSecEep >= 60) {
    cfg.tankUsedSecEep = rtc.tankUsedSec;
    saveConfig();
  }
  writeRtc();
}

int getTankRemainPct() {
  if (cfg.tankMaxSec == 0 || rtc.tankUsedSec >= cfg.tankMaxSec) return 0;
  return 100 - (int)((uint32_t)rtc.tankUsedSec * 100UL / cfg.tankMaxSec);
}

// === БЛОКИРОВКА ЛОЖНЫХ СБРОСОВ PIR НА ВРЕМЯ АКТИВНОСТИ ===
void setPirInhibit(bool inhibit) {
  if (inhibit) {
    pinMode(PIR_INHIBIT_PIN, OUTPUT);
    digitalWrite(PIR_INHIBIT_PIN, LOW);
  } else {
    pinMode(PIR_INHIBIT_PIN, INPUT);
  }
}

// === ДРАЙВЕР TM1637 (дисплей + клавиатура 0x42) ===
enum Seg {
  S_0=0x3F, S_1=0x06, S_2=0x5B, S_3=0x4F, S_4=0x66,
  S_5=0x6D, S_6=0x7D, S_7=0x07, S_8=0x7F, S_9=0x6F,
  S_A=0x77, S_C=0x39, S_H=0x76, S_P=0x73, S_L=0x38,
  S_o=0x5C, S_O=0x3F, S_F=0x71, S_t=0x78, S_r=0x50,
  S_S=0x6D, S_y=0x6E,
  S_U=0x3E, S_BAR1=0x08, S_BAR2=0x48, S_BAR3=0x49,
  S_BLANK=0x00, S_DP=0x80
};
const uint8_t DIG[10] = {S_0, S_1, S_2, S_3, S_4, S_5, S_6, S_7, S_8, S_9};

void tmStart() {
  digitalWrite(TM_CLK_PIN, HIGH); digitalWrite(TM_DIO_PIN, HIGH);
  delayMicroseconds(5);
  digitalWrite(TM_DIO_PIN, LOW); delayMicroseconds(5);
  digitalWrite(TM_CLK_PIN, LOW);
}

void tmStop() {
  digitalWrite(TM_CLK_PIN, LOW); digitalWrite(TM_DIO_PIN, LOW);
  delayMicroseconds(5);
  digitalWrite(TM_CLK_PIN, HIGH); delayMicroseconds(5);
  digitalWrite(TM_DIO_PIN, HIGH);
}

void tmWriteByte(uint8_t b) {
  for (int i = 0; i < 8; i++) {
    digitalWrite(TM_CLK_PIN, LOW);
    digitalWrite(TM_DIO_PIN, (b & 1) ? HIGH : LOW);
    delayMicroseconds(5);
    digitalWrite(TM_CLK_PIN, HIGH);
    delayMicroseconds(5);
    b >>= 1;
  }
  digitalWrite(TM_CLK_PIN, LOW);
  pinMode(TM_DIO_PIN, INPUT_PULLUP);
  delayMicroseconds(5);
  digitalWrite(TM_CLK_PIN, HIGH);
  delayMicroseconds(5);
  digitalWrite(TM_CLK_PIN, LOW);
  pinMode(TM_DIO_PIN, OUTPUT);
}

uint8_t tmReadKeyRaw() {
  tmStart();
  tmWriteByte(0x42);
  pinMode(TM_DIO_PIN, INPUT_PULLUP);
  uint8_t key = 0;
  for (int i = 0; i < 8; i++) {
    digitalWrite(TM_CLK_PIN, LOW);
    delayMicroseconds(15);
    digitalWrite(TM_CLK_PIN, HIGH);
    delayMicroseconds(5);
    if (digitalRead(TM_DIO_PIN)) key |= (1 << i);
  }
  digitalWrite(TM_CLK_PIN, LOW);
  pinMode(TM_DIO_PIN, OUTPUT);
  digitalWrite(TM_DIO_PIN, LOW);
  delayMicroseconds(5);
  digitalWrite(TM_CLK_PIN, HIGH);
  delayMicroseconds(5);
  tmStop();
  return key;
}

bool isMenuPressed() { return tmReadKeyRaw() != 0xFF; }

void tmPowerOn() {
  pinMode(TM_PWR_PIN, OUTPUT); digitalWrite(TM_PWR_PIN, HIGH);
  pinMode(TM_CLK_PIN, OUTPUT); pinMode(TM_DIO_PIN, OUTPUT);
  digitalWrite(TM_CLK_PIN, HIGH); digitalWrite(TM_DIO_PIN, HIGH);
  delay(20);
}

void tmPowerOff() {
  pinMode(TM_CLK_PIN, INPUT);
  pinMode(TM_DIO_PIN, INPUT);
  digitalWrite(TM_PWR_PIN, LOW);
  pinMode(TM_PWR_PIN, INPUT);
}

void tmShowRaw(uint8_t d0, uint8_t d1, uint8_t d2 = S_BLANK, uint8_t d3 = S_BLANK) {
  tmStart(); tmWriteByte(0x40); tmStop();
  tmStart(); tmWriteByte(0xC0);
  if (TM_DIGITS == 4) {
    tmWriteByte(d0); tmWriteByte(d1); tmWriteByte(d2); tmWriteByte(d3);
  } else if (TM_DIGITS == 3) {
    tmWriteByte(d0); tmWriteByte(d1); tmWriteByte(d2); tmWriteByte(S_BLANK);
  } else {
    tmWriteByte(d0); tmWriteByte(d1); tmWriteByte(d0); tmWriteByte(d1);
  }
  tmStop();
  tmStart(); tmWriteByte(0x88 | (TM_BRIGHTNESS & 0x07)); tmStop();
}

void tmClear() { tmShowRaw(S_BLANK, S_BLANK, S_BLANK, S_BLANK); }

// Зажатая MENU в момент нажатия WAKE открывает меню, даже если PIR сейчас в HIGH
bool menuHeldAtWake() {
  tmPowerOn();
  tmClear();            // дисплей включён и пуст: TM1637 сканирует клавиши
  delay(10);
  if (isMenuPressed()) return true;
  tmPowerOff();
  return false;
}

uint8_t modeChar1(bool dis) { return dis ? S_O : S_P; }
uint8_t modeChar2(bool dis, uint8_t mins) {
  if (dis) return S_F;
  if (mins == 5) return S_1;
  if (mins == 15) return S_2;
  return S_3;
}

void showSeconds(uint16_t ms) {
  int tenths = (ms + 50) / 100;
  if (TM_DIGITS == 3) {
    if (tenths < 100) {
      tmShowRaw(S_BLANK, DIG[tenths / 10] | S_DP, DIG[tenths % 10]);
    } else {
      tmShowRaw(DIG[tenths / 100], DIG[(tenths / 10) % 10] | S_DP, DIG[tenths % 10]);
    }
  } else if (tenths < 100) {
    uint8_t dA = DIG[tenths / 10] | S_DP;
    uint8_t dB = DIG[tenths % 10];
    if (TM_DIGITS == 4) tmShowRaw(S_BLANK, S_BLANK, dA, dB);
    else tmShowRaw(dA, dB);
  } else {
    int sec = tenths / 10;
    if (TM_DIGITS == 4) tmShowRaw(S_BLANK, S_BLANK, DIG[sec / 10], DIG[sec % 10]);
    else tmShowRaw(DIG[sec / 10], DIG[sec % 10]);
  }
}

bool interruptibleDelay(uint32_t ms) {
  uint32_t t = millis();
  while (millis() - t < ms) {
    if (isMenuPressed()) return true;
    delay(25);
  }
  return false;
}

void showStatusSummary(int pct) {
  uint8_t b0 = (pct == 0) ? S_L : DIG[pct / 10];
  uint8_t b1 = (pct == 0) ? S_o : DIG[pct % 10];
  if (TM_DIGITS == 4) {
    tmShowRaw(b0, b1, modeChar1(cfg.isDisabled), modeChar2(cfg.isDisabled, cfg.sleepTimeMin));
    if (interruptibleDelay(1100)) return;
    showSeconds(cfg.sprayMs);
    if (interruptibleDelay(800)) return;
  } else {
    tmShowRaw(b0, b1); if (interruptibleDelay(800)) return;
    tmShowRaw(modeChar1(cfg.isDisabled), modeChar2(cfg.isDisabled, cfg.sleepTimeMin));
    if (interruptibleDelay(800)) return;
    showSeconds(cfg.sprayMs); if (interruptibleDelay(800)) return;
  }
  if (getTankRemainPct() <= 5) {
    tmShowRaw(S_r, S_F);
    interruptibleDelay(900);
  }
}

// === БАТАРЕЯ, USB, ВРЕМЯ ===
float readBatteryVoltage() {
  long sum = 0;
  for (int i = 0; i < 8; i++) {
    sum += analogRead(A0);
    delay(2);
  }
  return (sum / 8.0f) * VBAT_COEFF;
}

int voltageToPercent(float v) {
  if (v >= 4.15f) return 99;
  if (v <= 3.20f) return 0;
  if (v >= 3.85f) return 70 + (int)((v - 3.85f) / 0.30f * 29.0f);
  if (v >= 3.65f) return 30 + (int)((v - 3.65f) / 0.20f * 40.0f);
  return (int)((v - 3.20f) / 0.45f * 30.0f);
}

bool isUsbConnected() { return digitalRead(USB_PIN) == HIGH; }
bool isChargeFull() { return isUsbConnected() && (digitalRead(STDBY_PIN) == LOW); }

bool isNightNow(uint32_t *secUntilMorning = nullptr) {
  if (!cfg.nightEnabled || !rtc.timeValid || cfg.nightStartH == cfg.nightEndH) return false;
  uint32_t localEpoch = (uint32_t)((int32_t)rtc.epochSec + (int32_t)cfg.tzOffsetH * 3600L);
  uint32_t secOfDay = localEpoch % 86400UL;
  uint8_t curH = secOfDay / 3600UL;
  bool night = false;
  uint32_t rem = 0;

  if (cfg.nightStartH < cfg.nightEndH) {
    if (curH >= cfg.nightStartH && curH < cfg.nightEndH) {
      night = true;
      rem = (uint32_t)cfg.nightEndH * 3600UL - secOfDay;
    }
  } else {
    if (curH >= cfg.nightStartH) {
      night = true;
      rem = (86400UL - secOfDay) + (uint32_t)cfg.nightEndH * 3600UL;
    } else if (curH < cfg.nightEndH) {
      night = true;
      rem = (uint32_t)cfg.nightEndH * 3600UL - secOfDay;
    }
  }
  if (night && secUntilMorning) *secUntilMorning = rem + 30;
  return night;
}

String getFormattedTimeStr() {
  if (!rtc.timeValid) return "не синхр.";
  uint32_t localEpoch = (uint32_t)((int32_t)rtc.epochSec + (int32_t)cfg.tzOffsetH * 3600L);
  uint32_t secOfDay = localEpoch % 86400UL;
  char buf[8];
  snprintf(buf, sizeof(buf), "%02lu:%02lu", secOfDay / 3600UL, (secOfDay % 3600UL) / 60UL);
  return String(buf);
}

// === НОЧНАЯ ПОДСВЕТКА НА GPIO0 ===
void runNightLight() {
  setPirInhibit(true);
  unsigned long ledSessionStart = millis();

  analogWriteRange(255);
  pinMode(NIGHT_LED_PIN, OUTPUT);

  for (int b = 255; b >= 0; b -= 5) {
    analogWrite(NIGHT_LED_PIN, b);
    delay(15);
  }

  unsigned long holdStart = millis();
  unsigned long holdLimit = (unsigned long)constrain(cfg.nightLedSec, 5, 60) * 1000UL;
  while ((millis() - holdStart < holdLimit) && (millis() - ledSessionStart < 90000UL)) {
    if (digitalRead(PIR_PIN) == HIGH) holdStart = millis();
    delay(100);
  }

  for (int b = 0; b <= 255; b += 5) {
    analogWrite(NIGHT_LED_PIN, b);
    delay(15);
  }

  analogWrite(NIGHT_LED_PIN, 255);
  digitalWrite(NIGHT_LED_PIN, HIGH);
  pinMode(NIGHT_LED_PIN, INPUT); // Внешние 10к на 3.3В держат GPIO0 в HIGH во сне

  rtc.epochSec += (millis() - ledSessionStart) / 1000UL;
  writeRtc();
}

// === РАСПЫЛЕНИЕ И ГЛУБОКИЙ СОН ===
void doTimedSpray(uint16_t ms, bool handleWeb = false) {
  digitalWrite(MOSFET_PIN, HIGH);
  unsigned long t = millis();
  while (millis() - t < ms) {
    if (handleWeb) server.handleClient();
    delay(25);
  }
  digitalWrite(MOSFET_PIN, LOW);
  addSprayUsage(ms);
}

uint32_t computeNextSleepSec() {
  uint32_t sleepSec = (uint32_t)cfg.sleepTimeMin * 60UL;
  uint32_t nightRem = 0;

  if (cfg.isDisabled || cfg.pirEnabled) {
    sleepSec = MAX_SLEEP_SEC;
  } else if (isNightNow(&nightRem)) {
    sleepSec = (nightRem < MAX_SLEEP_SEC) ? nightRem : MAX_SLEEP_SEC;
  }

  if (cfg.wifiSsid[0] != '\0' && cfg.syncHours > 0) {
    uint32_t syncPeriod = (uint32_t)cfg.syncHours * 3600UL;
    uint32_t elapsed = (rtc.epochSec >= rtc.lastSyncEpoch) ? (rtc.epochSec - rtc.lastSyncEpoch) : syncPeriod;
    uint32_t toSync = (elapsed >= syncPeriod) ? 10 : (syncPeriod - elapsed);
    if (toSync < sleepSec) sleepSec = toSync;
  }

  // Пока не знаем, переживает ли RTC-счётчик сброс: один короткий сон на проверку
  if (cfg.pirEnabled && rtc.tickMode == 0) sleepSec = 20;

  if (sleepSec < 10) sleepSec = 10;
  if (sleepSec > MAX_SLEEP_SEC) sleepSec = MAX_SLEEP_SEC;
  return sleepSec;
}

// Сколько ждать до следующей попытки Wi-Fi/NTP: 0 = ещё не пробовали,
// после неудач 30 мин, 1 ч, 2 ч ... но не дольше обычного периода
uint32_t syncWaitSec() {
  uint32_t period = (uint32_t)cfg.syncHours * 3600UL;
  if (rtc.timeValid) return period;
  if (rtc.syncFails == 0) return 0;
  uint32_t w = 1800UL << (rtc.syncFails - 1);
  return (w > period) ? period : w;
}

void goDeepSleepSec(uint32_t secs) {
  digitalWrite(MOSFET_PIN, LOW);
  pinMode(MOSFET_PIN, INPUT);
  pinMode(STDBY_PIN, INPUT);
  setPirInhibit(false); // Снимаем блокировку, чтобы PIR мог разбудить ESP из сна
  tmPowerOff();
  rtc.lastPlannedSleepSec = secs;
  uint32_t stamp = system_get_rtc_time();
  rtc.sleepStartTicks = stamp ? stamp : 1;
  rtc.rfDisabled = 1;
  writeRtc();
  ESP.deepSleep((uint64_t)secs * 1000000ULL, WAKE_RF_DISABLED);
}

void nextMode(uint8_t &dis, uint8_t &mins) {
  if (!dis && mins == 5) mins = 15;
  else if (!dis && mins == 15) mins = 30;
  else if (!dis && mins == 30) dis = 1;
  else { dis = 0; mins = 5; }
}

// === MQTT И NTP (STA) ===
bool extractJsonNum(const char* buf, const char* key, float &outVal) {
  char pat[24];
  snprintf(pat, sizeof(pat), "\"%s\"", key);       // "led" не должен находиться внутри "led_sec"
  const char* p = strstr(buf, pat);
  if (!p) return false;
  p += strlen(pat);
  while (*p == '"' || *p == ':' || *p == '=' || *p == ' ') p++;
  if (*p == '\0') return false;
  outVal = atof(p);
  return true;
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  if (length == 0 || length >= 220) return;
  char msg[224];
  memcpy(msg, payload, length);
  msg[length] = '\0';

  bool changed = false;
  float v = 0;

  if (extractJsonNum(msg, "paused", v)) { cfg.isDisabled = (v > 0.5f) ? 1 : 0; changed = true; }
  if (extractJsonNum(msg, "mode", v)) {
    int m = (int)v;
    if (m == 5 || m == 15 || m == 30) { cfg.sleepTimeMin = m; cfg.isDisabled = 0; changed = true; }
  }
  if (extractJsonNum(msg, "spray", v)) {
    if (v >= 0.5f && v <= 30.0f) { cfg.sprayMs = (uint16_t)(v * 1000.0f); changed = true; }
  }
  if (extractJsonNum(msg, "night", v)) { cfg.nightEnabled = (v > 0.5f) ? 1 : 0; changed = true; }
  if (extractJsonNum(msg, "n_start", v)) { cfg.nightStartH = constrain((int)v, 0, 23); changed = true; }
  if (extractJsonNum(msg, "n_end", v)) { cfg.nightEndH = constrain((int)v, 0, 23); changed = true; }
  if (extractJsonNum(msg, "pir", v)) { cfg.pirEnabled = (v > 0.5f) ? 1 : 0; changed = true; }
  if (extractJsonNum(msg, "led", v)) { cfg.nightLedEnabled = (v > 0.5f) ? 1 : 0; changed = true; }
  if (extractJsonNum(msg, "led_sec", v)) { cfg.nightLedSec = constrain((int)v, 5, 60); changed = true; }
  if (extractJsonNum(msg, "refill", v) && v > 0.5f) {
    rtc.tankUsedSec = 0; cfg.tankUsedSecEep = 0; changed = true;
  }
  if (extractJsonNum(msg, "spray_now", v) && v > 0.5f) {
    pendingSprayMs = cfg.sprayMs;
  }

  if (changed) {
    saveConfig();
    writeRtc();
  }

  char setTopic[48];
  snprintf(setTopic, sizeof(setTopic), "%s/set", cfg.mqttTopic);
  mqtt.publish(setTopic, "", true);
}

void runStaSync() {
  if (cfg.wifiSsid[0] == '\0') return;
  setPirInhibit(true);

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setOutputPower(12);
  WiFi.begin(cfg.wifiSsid, cfg.wifiPass);

  unsigned long t = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t < 8000UL) {
    delay(100);
  }

  if (WiFi.status() == WL_CONNECTED) {
    configTime(0, 0, "pool.ntp.org", "time.google.com");
    unsigned long ntpWait = millis();
    time_t now = time(nullptr);
    while (now < 1700000000UL && millis() - ntpWait < 3500UL) {
      delay(100);
      now = time(nullptr);
    }
    if (now >= 1700000000UL) {
      rtc.epochSec = (uint32_t)now;
      rtc.timeValid = 1;
    }

    if (cfg.mqttHost[0] != '\0') {
      mqtt.setServer(cfg.mqttHost, cfg.mqttPort);
      mqtt.setCallback(mqttCallback);
      char cid[24];
      snprintf(cid, sizeof(cid), "aroma-%06x", ESP.getChipId());

      bool ok = (cfg.mqttUser[0] != '\0')
        ? mqtt.connect(cid, cfg.mqttUser, cfg.mqttPass)
        : mqtt.connect(cid);

      if (ok) {
        char setTopic[48], stateTopic[48];
        snprintf(setTopic, sizeof(setTopic), "%s/set", cfg.mqttTopic);
        snprintf(stateTopic, sizeof(stateTopic), "%s/state", cfg.mqttTopic);

        mqtt.subscribe(setTopic);
        unsigned long listenT = millis();
        while (millis() - listenT < 1000UL) {
          mqtt.loop();
          delay(20);
        }

        char stateJson[180];
        snprintf(stateJson, sizeof(stateJson),
          "{\"bat\":%d,\"v\":%.2f,\"tank\":%d,\"mode\":%d,\"paused\":%d,\"spray\":%.1f,\"night\":%d,\"pir\":%d,\"led\":%d}",
          cachedPct, cachedVbat, getTankRemainPct(), cfg.sleepTimeMin,
          cfg.isDisabled, cfg.sprayMs / 1000.0f, cfg.nightEnabled, cfg.pirEnabled, cfg.nightLedEnabled);
        mqtt.publish(stateTopic, stateJson, true);
        mqtt.loop();
        delay(100);
        mqtt.disconnect();
      }
    }
  }

  if (rtc.timeValid && WiFi.status() == WL_CONNECTED) rtc.syncFails = 0;
  else if (rtc.syncFails < 8) rtc.syncFails++;

  rtc.lastSyncEpoch = rtc.epochSec;
  writeRtc();

  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);

  if (pendingSprayMs > 0) {
    uint16_t ms = pendingSprayMs;
    pendingSprayMs = 0;
    doTimedSpray(ms);
  }
}

// === LITE ВЕБ-ИНТЕРФЕЙС И OTA ===
const char HELP_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html><html><head><meta charset='UTF-8'>
<meta name='viewport' content='width=device-width,initial-scale=1'>
<style>
body{font-family:Arial,sans-serif;background:#1e1e24;color:#eee;padding:12px;margin:0;font-size:14px;line-height:1.45;}
.c{background:#2b2d42;padding:15px;border-radius:12px;max-width:420px;margin:auto;}
h3,h4{color:#2ec4b6;margin:14px 0 6px;}
ul{padding-left:18px;margin:4px 0 10px;}
code{background:#1e1e24;padding:2px 5px;border-radius:4px;color:#ff9f1c;font-size:13px;}
.b{display:block;width:100%;padding:11px;margin:12px 0 4px;font-size:15px;font-weight:bold;border-radius:8px;color:#fff;text-align:center;text-decoration:none;background:#4a4e69;box-sizing:border-box;}
</style></head><body><div class='c'>
<h3>Справка (Aroma Diffuser)</h3>

<h4>1. Управление кнопками</h4>
<ul>
<li><b>WAKE (RST):</b> будит экран на 6 сек (покажет заряд, режим, пшик).</li>
<li><b>Короткий клик MENU:</b> обучение (экран <code>tr</code>) — зажмите и держите <code>MENU</code> до нужного облака пара (0.5–30 с).</li>
<li><b>Удержание MENU 2 с:</b> смена интервала <code>P1</code> (5м) &rarr; <code>P2</code> (15м) &rarr; <code>P3</code> (30м) &rarr; <code>OF</code> (пауза).</li>
<li><b>Удержание MENU 5 с:</b> точка доступа Wi-Fi <code>AP</code> (<code>192.168.4.1</code>, пароль <code>12345678password</code>).</li>
</ul>

<h4>2. Коды дисплея TM1637</h4>
<ul>
<li><code>01..99</code> — % заряда АКБ 18650</li>
<li><code>Lo</code> — разряд (&lt;3.20 В), пшики заблокированы</li>
<li><code>P1/P2/P3/OF</code> — 5/15/30 мин или пауза</li>
<li><code>rF</code> — бак пуст (&le;5%), пора долить и сбросить</li>
<li><code>tr</code> / <code>AP</code> / <code>Sy</code> — обучение / Wi-Fi / синхронизация NTP+MQTT</li>
<li>Зарядка: <code>C_ C= C≡</code> (2 разр.), <code>85_ 85= 85≡</code> (3), <code>85C_</code> (4). Заряжен (STDBY): <code>FL</code> / <code>FUL</code> / <code>FL99</code></li>
</ul>

<h4>3. Калибровка счётчика бака</h4>
<p>Физического датчика нет, остаток считается по сумме секунд распыления:</p>
<ul>
<li>Залейте полный флакон и нажмите <b>БАК ЗАПРАВЛЕН (СБРОС)</b>.</li>
<li>Когда жидкость закончится, посмотрите на главной странице цифры <code>(XXXX/3000 с)</code>.</li>
<li>Впишите <code>XXXX</code> (минус ~5% запаса) в <b>/cfg &rarr; Ресурс бака</b> и снова нажмите сброс.</li>
</ul>

<h4>4. Ночной режим, PIR и ночник</h4>
<ul>
<li>В ночные часы (после NTP) пшики отключаются.</li>
<li>При включённом <b>PIR (AM312)</b>: днём пшик по движению (не чаще интервала <code>P1–P3</code>), ночью — только плавный ночник на <code>GPIO0</code>.</li>
</ul>

<h4>5. Прошивка OTA и MQTT</h4>
<ul>
<li><b>OTA:</b> страница <code>/update</code> (залить <code>firmware.bin</code> из PlatformIO).</li>
<li><b>MQTT состояние</b> (<code>&lt;topic&gt;/state</code>, JSON):<br>
<code>{"bat":85,"v":3.98,"tank":74,"mode":15,"paused":0,"spray":4.0,"night":1,"pir":1,"led":1}</code></li>
<li><b>MQTT команды</b> (<code>&lt;topic&gt;/set</code>, слать с <code>retain=true</code>):<br>
<code>{"paused":0,"mode":15,"spray":4.5,"night":1,"n_start":23,"n_end":7,"pir":1,"led":1,"led_sec":15,"refill":1,"spray_now":1}</code></li>
</ul>

<h4>6. Сервисная распиновка (ESP-12)</h4>
<ul>
<li><code>GPIO15</code>: AO3400 | <code>GPIO12</code>: STDBY (1N4148)</li>
<li><code>GPIO3(RX)</code>: USB 5V | <code>GPIO13/14/4</code>: TM1637 (PWR/CLK/DIO+K1)</li>
<li><code>GPIO5</code>: PIR AM312 | <code>GPIO2</code>: PIR Inhibit</li>
<li><code>GPIO0</code>: Ночник / Flash | <code>A0</code>: 1M / 270k</li>
</ul>

<a href='/' class='b'>НА ГЛАВНУЮ</a>
</div></body></html>)rawliteral";

void handleHelp() {
  apWindowStart = millis();
  server.send_P(200, PSTR("text/html"), HELP_HTML);
}
void handleRoot() {
  apWindowStart = millis();
  int tankPct = getTankRemainPct();
  String h = "<!DOCTYPE html><html><head><meta charset='UTF-8'><meta name='viewport' content='width=device-width,initial-scale=1'>";
  h += "<style>body{font-family:Arial,sans-serif;text-align:center;background:#1e1e24;color:#fff;padding:12px;}";
  h += ".c{background:#2b2d42;padding:16px;border-radius:12px;max-width:360px;margin:auto;}";
  h += ".b{display:block;width:100%;padding:11px;margin:6px 0;font-size:15px;font-weight:bold;border:none;border-radius:8px;color:#fff;text-decoration:none;box-sizing:border-box;}";
  h += ".g{background:#2ec4b6;}.r{background:#e71d36;}.o{background:#ff9f1c;}.p{background:#7209b7;}.gr{background:#4a4e69;}.d{background:#111;}";
  h += "input[type=number]{padding:6px;width:65px;font-size:15px;border-radius:6px;border:none;text-align:center;}</style></head><body><div class='c'>";
  h += "<h3>Aroma Diffuser</h3>";
  h += "<p>АКБ: <b>" + String(cachedPct) + "% (" + String(cachedVbat, 2) + " В)</b>" + String(isUsbConnected() ? " ⚡" : "") + "<br>";
  h += "Бак: <b style='color:" + String(tankPct <= 10 ? "#e71d36" : "#2ec4b6") + "'>" + String(tankPct) + "%</b> (" + String(rtc.tankUsedSec) + "/" + String(cfg.tankMaxSec) + " с) | Часы: <b>" + getFormattedTimeStr() + "</b>" + String(rtc.tickMode == 2 ? " (RTC-счётчик: нет)" : "") + "<br>";
  h += "Режим: <b>" + String(cfg.isDisabled ? "ПАУЗА" : String(cfg.sleepTimeMin) + " мин") + "</b> | Пшик: <b>" + String(cfg.sprayMs / 1000.0f, 1) + " с</b></p>";

  if (cfg.isDisabled) h += "<a href='/enable' class='b g'>ВКЛЮЧИТЬ АВТО</a>";
  else h += "<a href='/disable' class='b r'>ПАУЗА (OF)</a>";

  h += "<a href='/sprayNow' class='b o'>ПШИК (" + String(cfg.sprayMs / 1000.0f, 1) + " С)</a>";
  h += "<a href='/spray10' class='b p'>ИНТЕНСИВ (10 С)</a>";

  h += "<form action='/setDur' method='GET' style='margin:8px 0;'>Пшик (с): ";
  h += "<input type='number' step='0.5' min='0.5' max='30' name='s' value='" + String(cfg.sprayMs / 1000.0f, 1) + "'> ";
  h += "<button type='submit' style='padding:7px 12px;border-radius:6px;border:none;background:#2ec4b6;color:#fff;font-weight:bold;'>ОК</button></form>";

  h += "<a href='/set5' class='b gr'>5 мин (P1)</a><a href='/set15' class='b gr'>15 мин (P2)</a><a href='/set30' class='b gr'>30 мин (P3)</a>";
  h += "<a href='/refill' class='b g'>БАК ЗАПРАВЛЕН (СБРОС)</a>";
  h += "<a href='/cfg' class='b o'>СЕТЬ / MQTT / НОЧЬ / PIR</a>";
  if (cfg.wifiSsid[0] != '\0') h += "<a href='/sync' class='b gr'>СИНХР. NTP/MQTT СЕЙЧАС</a>";
  h += "<a href='/update' class='b gr'>ПРОШИВКА (OTA)</a>";
  h += "<a href='/help' class='b gr'>СПРАВКА (HELP)</a>";
  h += "<a href='/sleep' class='b d'>В СОН СЕЙЧАС</a>";
  h += "</div></body></html>";
  server.send(200, "text/html", h);
}

void handleCfgPage() {
  apWindowStart = millis();
  String h = "<!DOCTYPE html><html><head><meta charset='UTF-8'><meta name='viewport' content='width=device-width,initial-scale=1'>";
  h += "<style>body{font-family:Arial,sans-serif;background:#1e1e24;color:#fff;padding:10px;}";
  h += ".c{background:#2b2d42;padding:14px;border-radius:12px;max-width:360px;margin:auto;font-size:14px;}";
  h += "input[type=text],input[type=password],input[type=number]{width:100%;padding:7px;margin:4px 0 10px;border-radius:6px;border:none;box-sizing:border-box;}";
  h += ".b{display:block;width:100%;padding:11px;margin:8px 0;font-size:15px;font-weight:bold;border:none;border-radius:8px;color:#fff;text-align:center;text-decoration:none;box-sizing:border-box;}";
  h += "</style></head><body><div class='c'><h3>Сеть, расписание, PIR и ночник</h3>";
  h += "<form action='/saveCfg' method='POST'>";
  h += "Wi-Fi SSID:<input type='text' name='ws' maxlength='32' value='" + String(cfg.wifiSsid) + "'>";
  h += "Wi-Fi Пароль:<input type='password' name='wp' maxlength='64' value='" + String(cfg.wifiPass) + "'>";
  h += "MQTT Хост:<input type='text' name='mh' maxlength='47' value='" + String(cfg.mqttHost) + "'>";
  h += "MQTT Порт:<input type='number' name='mp' value='" + String(cfg.mqttPort) + "'>";
  h += "MQTT Логин:<input type='text' name='mu' maxlength='32' value='" + String(cfg.mqttUser) + "'>";
  h += "MQTT Пароль:<input type='password' name='mx' maxlength='32' value='" + String(cfg.mqttPass) + "'>";
  h += "MQTT Топик:<input type='text' name='mt' maxlength='32' value='" + String(cfg.mqttTopic) + "'>";
  h += "Синхр. NTP/MQTT (ч, 0=выкл):<input type='number' min='0' max='24' name='sh' value='" + String(cfg.syncHours) + "'>";
  h += "<label><input type='checkbox' name='ne' value='1' " + String(cfg.nightEnabled ? "checked" : "") + "> Ночной режим (без пшиков)</label><br><br>";
  h += "Начало ночи (ч):<input type='number' min='0' max='23' name='ns' value='" + String(cfg.nightStartH) + "'>";
  h += "Конец ночи (ч):<input type='number' min='0' max='23' name='nd' value='" + String(cfg.nightEndH) + "'>";
  h += "Часовой пояс (UTC+):<input type='number' min='-12' max='14' name='tz' value='" + String(cfg.tzOffsetH) + "'>";
  h += "Ресурс бака (сек пшика):<input type='number' min='60' max='60000' name='tm' value='" + String(cfg.tankMaxSec) + "'>";
  h += "<label><input type='checkbox' name='pe' value='1' " + String(cfg.pirEnabled ? "checked" : "") + "> PIR-датчик AM312 (GPIO5)</label><br><br>";
  h += "<label><input type='checkbox' name='nl' value='1' " + String(cfg.nightLedEnabled ? "checked" : "") + "> Ночник (GPIO0) по движению ночью</label><br><br>";
  h += "Время ночника (сек):<input type='number' min='5' max='60' name='ls' value='" + String(cfg.nightLedSec) + "'>";
  h += "<button type='submit' class='b' style='background:#2ec4b6;'>СОХРАНИТЬ</button></form>";
  h += "<a href='/' class='b' style='background:#4a4e69;'>НАЗАД</a></div></body></html>";
  server.send(200, "text/html", h);
}

void redirectHome() {
  apWindowStart = millis();
  server.sendHeader("Location", "/");
  server.send(303);
}

void copyStrArg(const char* name, char* dst, size_t maxLen) {
  if (server.hasArg(name)) server.arg(name).toCharArray(dst, maxLen);
}

void handleSaveCfg() {
  copyStrArg("ws", cfg.wifiSsid, sizeof(cfg.wifiSsid));
  copyStrArg("wp", cfg.wifiPass, sizeof(cfg.wifiPass));
  copyStrArg("mh", cfg.mqttHost, sizeof(cfg.mqttHost));
  copyStrArg("mu", cfg.mqttUser, sizeof(cfg.mqttUser));
  copyStrArg("mx", cfg.mqttPass, sizeof(cfg.mqttPass));
  copyStrArg("mt", cfg.mqttTopic, sizeof(cfg.mqttTopic));
  if (cfg.mqttTopic[0] == '\0') strcpy(cfg.mqttTopic, "aroma");
  if (server.hasArg("mp")) cfg.mqttPort = constrain(server.arg("mp").toInt(), 1, 65535);
  if (server.hasArg("sh")) cfg.syncHours = constrain(server.arg("sh").toInt(), 0, 24);
  cfg.nightEnabled = server.hasArg("ne") ? 1 : 0;
  if (server.hasArg("ns")) cfg.nightStartH = constrain(server.arg("ns").toInt(), 0, 23);
  if (server.hasArg("nd")) cfg.nightEndH = constrain(server.arg("nd").toInt(), 0, 23);
  if (server.hasArg("tz")) cfg.tzOffsetH = constrain(server.arg("tz").toInt(), -12, 14);
  if (server.hasArg("tm")) cfg.tankMaxSec = constrain(server.arg("tm").toInt(), 60, 60000);
  cfg.pirEnabled = server.hasArg("pe") ? 1 : 0;
  cfg.nightLedEnabled = server.hasArg("nl") ? 1 : 0;
  if (server.hasArg("ls")) cfg.nightLedSec = constrain(server.arg("ls").toInt(), 5, 60);
  saveConfig();
  rtc.syncFails = 0;
  writeRtc();
  redirectHome();
}

void startWifiApFlow() {
  setPirInhibit(true);
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  WiFi.setOutputPower(10);
  WiFi.softAP(apSsid, apPass);

  httpUpdater.setup(&server, "/update");
  server.on("/", handleRoot);
  server.on("/cfg", handleCfgPage);
  server.on("/help", handleHelp);
  server.on("/saveCfg", HTTP_POST, handleSaveCfg);
  server.on("/enable", []() { cfg.isDisabled = 0; saveConfig(); redirectHome(); });
  server.on("/disable", []() { cfg.isDisabled = 1; saveConfig(); redirectHome(); });
  server.on("/set5", []() { cfg.isDisabled = 0; cfg.sleepTimeMin = 5; saveConfig(); redirectHome(); });
  server.on("/set15", []() { cfg.isDisabled = 0; cfg.sleepTimeMin = 15; saveConfig(); redirectHome(); });
  server.on("/set30", []() { cfg.isDisabled = 0; cfg.sleepTimeMin = 30; saveConfig(); redirectHome(); });
  server.on("/refill", []() { rtc.tankUsedSec = 0; cfg.tankUsedSecEep = 0; writeRtc(); saveConfig(); redirectHome(); });
  server.on("/setDur", []() {
    if (server.hasArg("s")) {
      float sec = constrain(server.arg("s").toFloat(), 0.5f, 30.0f);
      cfg.sprayMs = (uint16_t)(sec * 1000.0f);
      saveConfig();
    }
    redirectHome();
  });
  server.on("/sprayNow", []() { pendingSprayMs = cfg.sprayMs; redirectHome(); });
  server.on("/spray10", []() { pendingSprayMs = 10000; redirectHome(); });
  server.on("/sync", []() { redirectHome(); delay(100); apForceSync = true; });
  server.on("/sleep", []() { redirectHome(); delay(100); apForceSleep = true; });

  server.begin();
  apWindowStart = millis();
  unsigned long dispTimer = 0;
  uint8_t step = 0;

  while (!apForceSleep && !apForceSync && (Update.isRunning() || (millis() - apWindowStart < 45000UL))) {
    server.handleClient();

    if (pendingSprayMs > 0) {
      uint16_t ms = pendingSprayMs;
      pendingSprayMs = 0;
      doTimedSpray(ms, true);
      apWindowStart = millis();
    }

    if (millis() - dispTimer >= 1200) {
      dispTimer = millis();
      if (step == 0) tmShowRaw(S_A, S_P);
      else if (step == 1) tmShowRaw(DIG[cachedPct / 10], DIG[cachedPct % 10]);
      else tmShowRaw(modeChar1(cfg.isDisabled), modeChar2(cfg.isDisabled, cfg.sleepTimeMin));
      step = (step + 1) % 3;
    }
    delay(10);
  }

  server.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);

  if (apForceSync) {
    tmShowRaw(S_S, S_y);
    runStaSync();
  }
  goDeepSleepSec(computeNextSleepSec());
}

// === ОБУЧЕНИЕ ПО УДЕРЖАНИЮ (кнопка на TM1637) ===
void runTeachMode() {
  tmShowRaw(S_t, S_r);
  unsigned long waitStart = millis();
  while (millis() - waitStart < 5000UL) {
    if (isMenuPressed()) {
      delay(30);
      if (isMenuPressed()) {
        digitalWrite(MOSFET_PIN, HIGH);
        unsigned long tStart = millis();
        while (isMenuPressed() && (millis() - tStart < 30000UL)) {
          showSeconds(millis() - tStart);
          delay(50);
        }
        digitalWrite(MOSFET_PIN, LOW);

        uint16_t dur = constrain((int)(millis() - tStart), 500, 30000);
        cfg.sprayMs = dur;
        saveConfig();
        addSprayUsage(dur);

        for (int i = 0; i < 3; i++) {
          tmClear(); delay(200);
          showSeconds(cfg.sprayMs); delay(350);
        }
        return;
      }
    }
    delay(25);
  }
}

// === МЕНЮ ПО КНОПКЕ TM1637 ===
void runButtonMenu() {
  setPirInhibit(true);
  tmPowerOn();
  showStatusSummary(cachedPct);

  unsigned long idleStart = millis();
  while (millis() - idleStart < 6000UL) {
    if (isMenuPressed()) {
      delay(35);
      if (isMenuPressed()) {
        unsigned long pressStart = millis();
        bool modePreviewShown = false;
        bool wifiTriggered = false;
        uint8_t prevDis = cfg.isDisabled;
        uint8_t prevMin = cfg.sleepTimeMin;

        while (isMenuPressed()) {
          unsigned long held = millis() - pressStart;
          if (held >= 5000UL && !wifiTriggered) {
            wifiTriggered = true;
            tmShowRaw(S_A, S_P);
          } else if (held >= 2000UL && !modePreviewShown) {
            modePreviewShown = true;
            nextMode(prevDis, prevMin);
            tmShowRaw(modeChar1(prevDis), modeChar2(prevDis, prevMin));
          }
          delay(25);
        }

        unsigned long totalHeld = millis() - pressStart;

        if (wifiTriggered) {
          if (rtc.rfDisabled == 1) {
            rtc.rfDisabled = 0;
            rtc.wantAp = 1;
            writeRtc();
            tmPowerOff();
            ESP.deepSleep(1000, WAKE_RF_DEFAULT);
          } else {
            startWifiApFlow();
          }
          return;
        }

        if (modePreviewShown) {
          cfg.isDisabled = prevDis;
          cfg.sleepTimeMin = prevMin;
          saveConfig();
          for (int i = 0; i < 3; i++) {
            tmClear(); delay(150);
            tmShowRaw(modeChar1(cfg.isDisabled), modeChar2(cfg.isDisabled, cfg.sleepTimeMin));
            delay(250);
          }
          return;
        }

        if (totalHeld < 2000UL) {
          runTeachMode();
          return;
        }
      }
    }
    delay(25);
  }
}

// === АНИМАЦИЯ ЗАРЯДКИ ===
void runChargingLoop() {
  setPirInhibit(true);
  tmPowerOn();
  pinMode(STDBY_PIN, INPUT_PULLUP);
  unsigned long frameTimer = 0;
  unsigned long vbatTimer = 0;
  unsigned long fullSince = 0;
  unsigned long lastSpray = millis();
  uint8_t frame = 0;
  const uint8_t bars[3] = {S_BAR1, S_BAR2, S_BAR3};

  while (isUsbConnected()) {
    if (millis() - vbatTimer >= 2500UL) {
      vbatTimer = millis();
      cachedVbat = readBatteryVoltage();
      cachedPct = voltageToPercent(cachedVbat);
    }

    if (isChargeFull()) {
      if (fullSince == 0) fullSince = millis();
    } else {
      fullSince = 0;
    }

    if (fullSince != 0 && (millis() - fullSince >= 60000UL)) {
      tmShowRaw(S_F, S_L, S_9, S_9);
      delay(1500);
      goDeepSleepSec(900);
    }

    if (millis() - frameTimer >= 400UL) {
      frameTimer = millis();
      uint8_t p0 = DIG[cachedPct / 10];
      uint8_t p1 = DIG[cachedPct % 10];
      if (fullSince != 0) {
        if (frame % 2 == 0) {
          if (TM_DIGITS == 3) tmShowRaw(S_F, S_U, S_L);
          else tmShowRaw(S_F, S_L, S_9, S_9);
        } else tmClear();
      } else if (TM_DIGITS == 4) {
        tmShowRaw(p0, p1, S_C, bars[frame % 3]);
      } else if (TM_DIGITS == 3) {
        tmShowRaw(p0, p1, bars[frame % 3]);
      } else {
        if (frame < 3) tmShowRaw(S_C, bars[frame]);
        else tmShowRaw(p0, p1);
      }
      frame = (frame + 1) % 5;
    }

    if (SPRAY_WHILE_CHARGING && !cfg.isDisabled && !isNightNow()) {
      if (millis() - lastSpray >= (unsigned long)cfg.sleepTimeMin * 60000UL) {
        lastSpray = millis();
        doTimedSpray(cfg.sprayMs);
      }
    }

    if (isMenuPressed()) {
      runButtonMenu();
      pinMode(STDBY_PIN, INPUT_PULLUP);
      frameTimer = 0;
    }

    delay(25);
  }

  pinMode(STDBY_PIN, INPUT);
  tmShowRaw(DIG[cachedPct / 10], DIG[cachedPct % 10]);
  delay(1200);
}

void setup() {
  pinMode(MOSFET_PIN, OUTPUT);
  digitalWrite(MOSFET_PIN, LOW);
  pinMode(PIR_PIN, INPUT);
  pinMode(USB_PIN, INPUT);
  pinMode(STDBY_PIN, INPUT);

  loadConfig();
  readRtc();

  cachedVbat = readBatteryVoltage();
  cachedPct = voltageToPercent(cachedVbat);

  rst_info* ri = ESP.getResetInfoPtr();

  if (ri->reason == REASON_DEFAULT_RST) {
    rtc.rfDisabled = 0;
    writeRtc();
  }

  // Учёт времени сна (кроме быстрых служебных ребутов ради включения радио)
  if (rtc.wantAp == 0 && rtc.wantStaSync == 0) {
    accountSleepTime(ri->reason == REASON_DEEP_SLEEP_AWAKE);
  }

  if (rtc.wantAp == 1) {
    rtc.wantAp = 0;
    rtc.rfDisabled = 0;
    writeRtc();
    tmPowerOn();
    startWifiApFlow();
  }

  if (rtc.wantStaSync == 1) {
    rtc.wantStaSync = 0;
    rtc.rfDisabled = 0;
    writeRtc();
    runStaSync();
    goDeepSleepSec(computeNextSleepSec());
  }

  // Пробуждение по кнопке WAKE (RST) или по PIR (AM312)
  if (ri->reason != REASON_DEEP_SLEEP_AWAKE) {
    if (ri->reason == REASON_EXT_SYS_RST && cfg.pirEnabled && digitalRead(PIR_PIN) == HIGH && !menuHeldAtWake()) {
      if (isNightNow()) {
        if (cfg.nightLedEnabled && cachedPct > 0) runNightLight();
      } else if (cachedPct > 0 && !cfg.isDisabled) {
        if (rtc.epochSec - rtc.lastSprayEpoch >= (uint32_t)cfg.sleepTimeMin * 60UL) {
          setPirInhibit(true);   // новый импульс PIR не должен обрывать пшик
          doTimedSpray(cfg.sprayMs);
        }
      }
      goDeepSleepSec(computeNextSleepSec());
    }
    runButtonMenu();
    if (isUsbConnected()) runChargingLoop();
    goDeepSleepSec(computeNextSleepSec());
  }

  // Пробуждение по таймеру Deep Sleep (время сна уже учтено в accountSleepTime)

  if (isUsbConnected()) {
    runChargingLoop();
    goDeepSleepSec(computeNextSleepSec());
  }

  if (cachedPct == 0) {
    tmPowerOn();
    tmShowRaw(S_L, S_o);
    delay(1500);
    goDeepSleepSec(3600);
  }

  if (!cfg.isDisabled && !cfg.pirEnabled && !isNightNow()) {
    doTimedSpray(cfg.sprayMs);
  }

  bool syncDue = (cfg.wifiSsid[0] != '\0') && (cfg.syncHours > 0) &&
    (rtc.epochSec - rtc.lastSyncEpoch >= syncWaitSec());

  if (syncDue) {
    if (rtc.rfDisabled == 1) {
      rtc.wantStaSync = 1;
      rtc.rfDisabled = 0;
      writeRtc();
      ESP.deepSleep(1000, WAKE_RF_DEFAULT);
    } else {
      runStaSync();
    }
  }

  goDeepSleepSec(computeNextSleepSec());
}

void loop() {
}
