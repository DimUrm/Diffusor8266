--- Main_orig.cpp	2026-11-26 19:13:44.979633428 +0000
+++ Main_fixed.cpp	2026-11-26 19:13:45.028405867 +0000
@@ -69,7 +69,7 @@
 } cfg;
 
 // === RTC-ПАМЯТЬ (сохраняется в Deep Sleep) ===
-#define RTC_MAGIC 0xA55A5681
+#define RTC_MAGIC 0xA55A5682
 struct RtcState {
   uint32_t magic;
   uint8_t rfDisabled;
@@ -77,11 +77,13 @@
   uint8_t wantStaSync;
   uint8_t timeValid;
   uint16_t tankUsedSec;
-  uint16_t pad;
+  uint8_t tickMode;          // 0 = не проверяли, 1 = RTC-счётчик переживает сброс, 2 = нет
+  uint8_t syncFails;         // подряд неудачных попыток Wi-Fi/NTP (пауза между попытками)
   uint32_t epochSec;
   uint32_t lastSyncEpoch;
   uint32_t lastSprayEpoch;
   uint32_t lastPlannedSleepSec;
+  uint32_t sleepStartTicks;  // показание RTC-счётчика при уходе в сон (0 = метки нет)
 } rtc;
 
 float cachedVbat = 0;
@@ -128,6 +130,35 @@
   ESP.rtcUserMemoryWrite(0, (uint32_t*)&rtc, sizeof(rtc));
 }
 
+// === УЧЁТ ВРЕМЕНИ СНА ===
+// Раньше часы росли только на плановую длину сна при пробуждении по таймеру. Сон, прерванный
+// PIR или кнопкой WAKE, не учитывался: часы замирали. Теперь реальное время сна берём из
+// RTC-счётчика. Переживает ли он сброс по RST, заранее неизвестно, поэтому при каждом
+// пробуждении по таймеру сверяем замер с плановым значением и запоминаем результат в tickMode.
+uint32_t rtcTicksToSec(uint32_t ticks) {
+  uint64_t us = ((uint64_t)ticks * system_rtc_clock_cali_proc()) >> 12;
+  return (uint32_t)(us / 1000000ULL);
+}
+
+void accountSleepTime(bool timerWake) {
+  uint32_t planned = rtc.lastPlannedSleepSec;
+  bool haveStamp = (rtc.sleepStartTicks != 0);
+  uint32_t measured = haveStamp ? rtcTicksToSec(system_get_rtc_time() - rtc.sleepStartTicks) : 0;
+  rtc.sleepStartTicks = 0;
+
+  if (timerWake) {
+    rtc.epochSec += planned;                       // при пробуждении по таймеру истина известна
+    if (haveStamp && planned >= 5) {
+      uint32_t tol = planned / 5 + 3;
+      bool ok = (measured + tol >= planned) && (measured <= planned + tol);
+      rtc.tickMode = ok ? 1 : 2;
+    }
+  } else if (haveStamp && rtc.tickMode == 1 && measured <= planned + 60) {
+    rtc.epochSec += measured;                      // сон прерван PIR или WAKE
+  }
+  writeRtc();
+}
+
 void addSprayUsage(uint16_t ms) {
   uint16_t sec = (ms + 500) / 1000;
   if (sec == 0) sec = 1;
@@ -251,6 +282,16 @@
 
 void tmClear() { tmShowRaw(S_BLANK, S_BLANK, S_BLANK, S_BLANK); }
 
+// Зажатая MENU в момент нажатия WAKE открывает меню, даже если PIR сейчас в HIGH
+bool menuHeldAtWake() {
+  tmPowerOn();
+  tmClear();            // дисплей включён и пуст: TM1637 сканирует клавиши
+  delay(10);
+  if (isMenuPressed()) return true;
+  tmPowerOff();
+  return false;
+}
+
 uint8_t modeChar1(bool dis) { return dis ? S_O : S_P; }
 uint8_t modeChar2(bool dis, uint8_t mins) {
   if (dis) return S_F;
@@ -420,11 +461,24 @@
     if (toSync < sleepSec) sleepSec = toSync;
   }
 
+  // Пока не знаем, переживает ли RTC-счётчик сброс: один короткий сон на проверку
+  if (cfg.pirEnabled && rtc.tickMode == 0) sleepSec = 20;
+
   if (sleepSec < 10) sleepSec = 10;
   if (sleepSec > MAX_SLEEP_SEC) sleepSec = MAX_SLEEP_SEC;
   return sleepSec;
 }
 
+// Сколько ждать до следующей попытки Wi-Fi/NTP: 0 = ещё не пробовали,
+// после неудач 30 мин, 1 ч, 2 ч ... но не дольше обычного периода
+uint32_t syncWaitSec() {
+  uint32_t period = (uint32_t)cfg.syncHours * 3600UL;
+  if (rtc.timeValid) return period;
+  if (rtc.syncFails == 0) return 0;
+  uint32_t w = 1800UL << (rtc.syncFails - 1);
+  return (w > period) ? period : w;
+}
+
 void goDeepSleepSec(uint32_t secs) {
   digitalWrite(MOSFET_PIN, LOW);
   pinMode(MOSFET_PIN, INPUT);
@@ -432,6 +486,8 @@
   setPirInhibit(false); // Снимаем блокировку, чтобы PIR мог разбудить ESP из сна
   tmPowerOff();
   rtc.lastPlannedSleepSec = secs;
+  uint32_t stamp = system_get_rtc_time();
+  rtc.sleepStartTicks = stamp ? stamp : 1;
   rtc.rfDisabled = 1;
   writeRtc();
   ESP.deepSleep((uint64_t)secs * 1000000ULL, WAKE_RF_DISABLED);
@@ -446,9 +502,11 @@
 
 // === MQTT И NTP (STA) ===
 bool extractJsonNum(const char* buf, const char* key, float &outVal) {
-  const char* p = strstr(buf, key);
+  char pat[24];
+  snprintf(pat, sizeof(pat), "\"%s\"", key);       // "led" не должен находиться внутри "led_sec"
+  const char* p = strstr(buf, pat);
   if (!p) return false;
-  p += strlen(key);
+  p += strlen(pat);
   while (*p == '"' || *p == ':' || *p == '=' || *p == ' ') p++;
   if (*p == '\0') return false;
   outVal = atof(p);
@@ -557,6 +615,9 @@
     }
   }
 
+  if (rtc.timeValid && WiFi.status() == WL_CONNECTED) rtc.syncFails = 0;
+  else if (rtc.syncFails < 8) rtc.syncFails++;
+
   rtc.lastSyncEpoch = rtc.epochSec;
   writeRtc();
 
@@ -650,7 +711,7 @@
   h += "input[type=number]{padding:6px;width:65px;font-size:15px;border-radius:6px;border:none;text-align:center;}</style></head><body><div class='c'>";
   h += "<h3>Aroma Diffuser</h3>";
   h += "<p>АКБ: <b>" + String(cachedPct) + "% (" + String(cachedVbat, 2) + " В)</b>" + String(isUsbConnected() ? " ⚡" : "") + "<br>";
-  h += "Бак: <b style='color:" + String(tankPct <= 10 ? "#e71d36" : "#2ec4b6") + "'>" + String(tankPct) + "%</b> (" + String(rtc.tankUsedSec) + "/" + String(cfg.tankMaxSec) + " с) | Часы: <b>" + getFormattedTimeStr() + "</b><br>";
+  h += "Бак: <b style='color:" + String(tankPct <= 10 ? "#e71d36" : "#2ec4b6") + "'>" + String(tankPct) + "%</b> (" + String(rtc.tankUsedSec) + "/" + String(cfg.tankMaxSec) + " с) | Часы: <b>" + getFormattedTimeStr() + "</b>" + String(rtc.tickMode == 2 ? " (RTC-счётчик: нет)" : "") + "<br>";
   h += "Режим: <b>" + String(cfg.isDisabled ? "ПАУЗА" : String(cfg.sleepTimeMin) + " мин") + "</b> | Пшик: <b>" + String(cfg.sprayMs / 1000.0f, 1) + " с</b></p>";
 
   if (cfg.isDisabled) h += "<a href='/enable' class='b g'>ВКЛЮЧИТЬ АВТО</a>";
@@ -733,6 +794,8 @@
   cfg.nightLedEnabled = server.hasArg("nl") ? 1 : 0;
   if (server.hasArg("ls")) cfg.nightLedSec = constrain(server.arg("ls").toInt(), 5, 60);
   saveConfig();
+  rtc.syncFails = 0;
+  writeRtc();
   redirectHome();
 }
 
@@ -990,6 +1053,11 @@
     writeRtc();
   }
 
+  // Учёт времени сна (кроме быстрых служебных ребутов ради включения радио)
+  if (rtc.wantAp == 0 && rtc.wantStaSync == 0) {
+    accountSleepTime(ri->reason == REASON_DEEP_SLEEP_AWAKE);
+  }
+
   if (rtc.wantAp == 1) {
     rtc.wantAp = 0;
     rtc.rfDisabled = 0;
@@ -1008,11 +1076,12 @@
 
   // Пробуждение по кнопке WAKE (RST) или по PIR (AM312)
   if (ri->reason != REASON_DEEP_SLEEP_AWAKE) {
-    if (ri->reason == REASON_EXT_SYS_RST && cfg.pirEnabled && digitalRead(PIR_PIN) == HIGH) {
+    if (ri->reason == REASON_EXT_SYS_RST && cfg.pirEnabled && digitalRead(PIR_PIN) == HIGH && !menuHeldAtWake()) {
       if (isNightNow()) {
         if (cfg.nightLedEnabled && cachedPct > 0) runNightLight();
       } else if (cachedPct > 0 && !cfg.isDisabled) {
         if (rtc.epochSec - rtc.lastSprayEpoch >= (uint32_t)cfg.sleepTimeMin * 60UL) {
+          setPirInhibit(true);   // новый импульс PIR не должен обрывать пшик
           doTimedSpray(cfg.sprayMs);
         }
       }
@@ -1023,9 +1092,7 @@
     goDeepSleepSec(computeNextSleepSec());
   }
 
-  // Пробуждение по таймеру Deep Sleep
-  rtc.epochSec += rtc.lastPlannedSleepSec;
-  writeRtc();
+  // Пробуждение по таймеру Deep Sleep (время сна уже учтено в accountSleepTime)
 
   if (isUsbConnected()) {
     runChargingLoop();
@@ -1044,7 +1111,7 @@
   }
 
   bool syncDue = (cfg.wifiSsid[0] != '\0') && (cfg.syncHours > 0) &&
-    (!rtc.timeValid || (rtc.epochSec - rtc.lastSyncEpoch >= (uint32_t)cfg.syncHours * 3600UL));
+    (rtc.epochSec - rtc.lastSyncEpoch >= syncWaitSec());
 
   if (syncDue) {
     if (rtc.rfDisabled == 1) {
