#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Keypad.h>
#include <ESP32Servo.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <driver/gpio.h>
#if __has_include(<esp_arduino_version.h>)
  #include <esp_arduino_version.h>
#endif

// ===================== DEFINISI TIPE DATA (FSM & BUZZER) =====================
enum SafeState {
  STATE_LOCKED,
  STATE_UNLOCKED,
  STATE_CHANGE_PIN,
  STATE_ALARM_LOCKOUT,
  STATE_ALARM_TAMPER,
  STATE_FEEDBACK
};

struct BeepStep {
  uint16_t freq;        // 0 = jeda diam
  uint16_t durationMs;  // durasi langkah dalam ms
};

// ===================== KONFIGURASI PIN ESP32 30-PIN =====================
const uint8_t PIN_I2C_SDA     = 21; // LCD 16x2 I2C SDA
const uint8_t PIN_I2C_SCL     = 22; // LCD 16x2 I2C SCL
const uint8_t PIN_SERVO       = 18; // Servo SG90 Signal (PWM 50 Hz)
const uint8_t PIN_BUZZER      = 4;  // Buzzer 5V via Driver Transistor BC547 + R 1K
const uint8_t PIN_DOOR_SENSOR = 23; // MC-38 Magnetic Door Switch (INPUT_PULLUP + Ext ISR)
const uint8_t PIN_LDR_AO      = 34; // Modul LDR 4-Pin AO (ADC1_CH6, VCC wajib 3V3)

const byte ROWS = 4;
const byte COLS = 4;
byte rowPins[ROWS] = {13, 14, 27, 26}; // R1 - R4
byte colPins[COLS] = {25, 33, 32, 19}; // C1 - C4

char keys[ROWS][COLS] = {
  {'1', '2', '3', 'A'},
  {'4', '5', '6', 'B'},
  {'7', '8', '9', 'C'},
  {'*', '0', '#', 'D'}
};

// ===================== PARAMETER PERANGKAT & SISTEM =====================
const uint8_t  LCD_ADDRESS            = 0x27;  // Ganti ke 0x3F jika layar kosong
const bool     BUZZER_PASSIVE         = false; // false = Active Buzzer, true = Passive Buzzer
const bool     DOOR_OPEN_IS_HIGH      = true;  // MC-38 tipe NC: tutup=LOW, buka=HIGH
const uint16_t SERVO_MIN_US           = 500;
const uint16_t SERVO_MAX_US           = 2400;
const int      SERVO_LOCK_ANGLE       = 50;     // Sudut posisi TERKUNCI
const int      SERVO_UNLOCK_ANGLE     = 140;    // Sudut posisi TERBUKA

const String   DEFAULT_PIN            = "1234";
const uint8_t  MIN_PIN_LEN            = 4;
const uint8_t  MAX_PIN_LEN            = 6;
const uint8_t  MAX_WRONG_ATTEMPTS     = 3;
const uint16_t ALARM_LOCKOUT_SEC      = 15;    // Durasi lockout salah PIN (detik)
const uint16_t DEFAULT_AUTOLOCK_S     = 30;    // Auto-lock saat terbuka (0 = nonaktif)
const uint16_t LCD_IDLE_SLEEP_SEC     = 30;    // Backlight LCD mati otomatis saat idle
const uint32_t WDT_TIMEOUT_SEC        = 5;     // Timeout Watchdog Timer (detik)
const uint16_t KEYPAD_DEBOUNCE_MS     = 20;    // Debouncing mekanis keypad (ms)
const uint16_t DOOR_DEBOUNCE_MS       = 60;    // Debouncing mekanis MC-38 (ms)
const uint16_t DOOR_LOCK_SETTLE_MS    = 1500;  // Jeda 1,5 dtk setelah MC-38 mendeteksi tutup agar pintu rapat dulu sebelum servo mengunci

// Parameter ADC & Sensor Processing (LDR 4-Pin)
const uint8_t  LDR_FILTER_SAMPLES     = 8;     // Moving average 8 sampel
const uint16_t LDR_SAMPLE_INTERVAL_MS = 200;   // Sampling periodik 5 Hz (non-blocking)
const uint16_t DEFAULT_LDR_THRESHOLD  = 2000;  // Ambang batas ADC awal (0-4095)
const bool     DEFAULT_LDR_BRIGHT_LOW = true;  // Umumnya modul LDR 4-pin: terang = ADC rendah
const uint8_t  LDR_DARK_ARM_STREAK    = 10;    // 10 x 200ms = 2 detik gelap -> ARMED
const uint8_t  LDR_BRIGHT_TRIP_STREAK = 3;     // 3 x 200ms = 600ms terang -> ALARM

// ===================== OBJEK PERIFERAL =====================
LiquidCrystal_I2C lcd(LCD_ADDRESS, 16, 2);
Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);
Servo lockServo;
Preferences prefs;

// ===================== INTERNAL TIMER ISR (1 Hz) =====================
hw_timer_t *sysTimer = NULL;
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool flagOneSecTick = false;
volatile uint32_t isrTickCount = 0;

void IRAM_ATTR onTimer1SecISR() {
  portENTER_CRITICAL_ISR(&timerMux);
  flagOneSecTick = true;
  isrTickCount = isrTickCount + 1;
  portEXIT_CRITICAL_ISR(&timerMux);
}

// ===================== EXTERNAL INTERRUPT ISR (MC-38) =====================
portMUX_TYPE doorMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool flagDoorInterrupt = false;
volatile uint32_t doorIntCount = 0;

void IRAM_ATTR onDoorSensorISR() {
  portENTER_CRITICAL_ISR(&doorMux);
  flagDoorInterrupt = true;
  doorIntCount = doorIntCount + 1;
  portEXIT_CRITICAL_ISR(&doorMux);
}

// ===================== VARIABEL STATE, SENSOR & DATA NVS =====================
SafeState currentState           = STATE_LOCKED;
SafeState nextStateAfterFeedback = STATE_LOCKED;

String   savedPin               = DEFAULT_PIN;
String   inputPin               = "";
uint16_t autoLockSec            = DEFAULT_AUTOLOCK_S;
uint16_t autoLockRemainSec      = 0;
uint16_t alarmRemainSec         = 0;
uint16_t idleSec                = 0;
uint8_t  wrongAttempts          = 0;
int      currentServoAngle      = SERVO_LOCK_ANGLE;
bool     waitingDoorCloseToLock = false;
uint8_t  doorWarnBeepDiv        = 0;

// Status & keamanan MC-38 (Door Sensor)
bool          doorOpen               = false;
bool          doorPendingDebounce    = false;
unsigned long doorLastEdgeMs         = 0;
unsigned long doorLastClosedMs       = 0;
bool          doorCloseSettlePending = false;
unsigned long doorCloseSettleStartMs = 0;
uint32_t      doorIsrTotal           = 0;
bool          tamperEnabled       = true;
bool          doorTamperArmed     = false;
char          tamperTitle[17]     = "ALARM: DIBOBOL!";

// Status & filter ADC LDR 4-Pin
uint16_t      ldrBuffer[LDR_FILTER_SAMPLES];
uint8_t       ldrBufIdx           = 0;
uint32_t      ldrBufSum           = 0;
uint16_t      ldrAdcRaw           = 0;
uint16_t      ldrAdcAvg           = 0;
float         ldrVoltage          = 0.0f;
uint8_t       ldrLightPct         = 0;
uint16_t      ldrThreshold        = DEFAULT_LDR_THRESHOLD;
bool          ldrBrightIsLow      = DEFAULT_LDR_BRIGHT_LOW;
bool          ldrTamperArmed      = false;
uint8_t       ldrDarkStreak       = 0;
uint8_t       ldrBrightStreak     = 0;
bool          ldrLiveMonitor      = false;
unsigned long lastLdrSampleMs     = 0;

// Statistik persisten (tersimpan di NVS Flash)
uint32_t statUnlockSuccess = 0;
uint32_t statPinFailed     = 0;
uint32_t statAlarmCount    = 0;
uint32_t statTamperCount   = 0;
uint32_t uptimeSec         = 0;

// Status periferal
bool lcdReady       = false;
bool lcdBacklightOn = true;

// Non-blocking feedback timer
unsigned long feedbackStartMs    = 0;
unsigned long feedbackDurationMs = 0;

// Non-blocking buzzer engine
const uint8_t MAX_BEEP_STEPS = 4;
BeepStep beepQueue[MAX_BEEP_STEPS];
uint8_t  beepQueueLen    = 0;
uint8_t  beepIndex       = 0;
bool     buzzerPlaying   = false;
unsigned long beepStepMs = 0;

// Pola bunyi buzzer
const BeepStep BEEP_KEY[]     = { {1800, 100} };
const BeepStep BEEP_LOCK[]    = { {1500, 120} };
const BeepStep BEEP_SUCCESS[] = { {2200, 90}, {0, 70}, {2800, 140} };
const BeepStep BEEP_ERROR[]   = { {600, 320} };
const BeepStep BEEP_ALARM[]   = { {2400, 180} };
const BeepStep BEEP_TAMPER[]  = { {2600, 180}, {0, 80}, {2000, 180} };

// Non-blocking UART command buffer
char   uartBuf[48];
size_t uartIdx = 0;

// ===================== 1. MODUL BUZZER NON-BLOCKING =====================
void buzzerHardwareOff() {
  if (BUZZER_PASSIVE) {
    noTone(PIN_BUZZER);
  } else {
    digitalWrite(PIN_BUZZER, LOW);
  }
}

void startBeepStep(uint8_t idx) {
  beepStepMs = millis();
  if (beepQueue[idx].freq == 0) {
    buzzerHardwareOff();
  } else if (BUZZER_PASSIVE) {
    tone(PIN_BUZZER, beepQueue[idx].freq);
  } else {
    digitalWrite(PIN_BUZZER, HIGH);
  }
}

void playBeepPattern(const BeepStep *pattern, uint8_t len) {
  if (len == 0) return;
  if (len > MAX_BEEP_STEPS) len = MAX_BEEP_STEPS;
  for (uint8_t i = 0; i < len; i++) {
    beepQueue[i] = pattern[i];
  }
  beepQueueLen  = len;
  beepIndex     = 0;
  buzzerPlaying = true;
  startBeepStep(0);
}

void updateBuzzer() {
  if (!buzzerPlaying) return;
  if (millis() - beepStepMs >= beepQueue[beepIndex].durationMs) {
    beepIndex++;
    if (beepIndex >= beepQueueLen) {
      buzzerHardwareOff();
      buzzerPlaying = false;
    } else {
      startBeepStep(beepIndex);
    }
  }
}

// ===================== 2. MODUL LCD I2C & POWER MGMT =====================
bool checkI2CDevice(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

void lcdPrintLine(uint8_t row, const char *text) {
  if (!lcdReady) return;
  char lineBuf[17];
  snprintf(lineBuf, sizeof(lineBuf), "%-16.16s", text);
  lcd.setCursor(0, row);
  lcd.print(lineBuf);
}

void setLcdBacklight(bool on) {
  if (!lcdReady || lcdBacklightOn == on) return;
  lcdBacklightOn = on;
  if (on) {
    lcd.backlight();
    Serial.println("[POWER] LCD Backlight ON (Aktif)");
  } else {
    lcd.noBacklight();
    Serial.println("[POWER] LCD Backlight OFF (Idle Power Saving)");
  }
}

void updatePinLine() {
  char buf[17] = "PIN: ";
  for (unsigned int i = 0; i < inputPin.length() && i < MAX_PIN_LEN; i++) {
    buf[5 + i] = '*';
    buf[6 + i] = '\0';
  }
  lcdPrintLine(1, buf);
}

void updateLockedHeader() {
  if (doorOpen) {
    lcdPrintLine(0, "KUNCI [PINTU:OP]");
  } else {
    lcdPrintLine(0, "BRANKAS TERKUNCI");
  }
}

void updateUnlockedScreen() {
  char buf[17];
  if (doorCloseSettlePending && !doorOpen) {
    lcdPrintLine(0, "PINTU TERTUTUP");
    lcdPrintLine(1, "Mengunci...");
    return;
  }
  if (waitingDoorCloseToLock && doorOpen) {
    lcdPrintLine(0, "TUTUP PINTU!");
    lcdPrintLine(1, "Menunggu tutup..");
    return;
  }
  if (doorOpen) {
    if (autoLockSec > 0) {
      snprintf(buf, sizeof(buf), "PINTU BUKA (%us)", autoLockRemainSec);
    } else {
      snprintf(buf, sizeof(buf), "PINTU TERBUKA");
    }
  } else {
    if (autoLockSec > 0) {
      snprintf(buf, sizeof(buf), "TERBUKA (%us)", autoLockRemainSec);
    } else {
      snprintf(buf, sizeof(buf), "BRANKAS TERBUKA");
    }
  }
  lcdPrintLine(0, buf);
  lcdPrintLine(1, "*:Kunci  A:PIN");
}

// ===================== 3. MODUL SERVO PWM =====================
void setServoAngle(int angle) {
  currentServoAngle = angle;
  lockServo.write(angle);
  int pulseUs   = map(angle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  float dutyPct = (pulseUs / 20000.0f) * 100.0f; // Periode 50 Hz = 20.000 us
  Serial.printf("[PWM] Servo -> %d deg | freq=50Hz | pulse=%d us | duty=%.2f%%\n",
                angle, pulseUs, dutyPct);
}

// ===================== 4. MODUL NVS (NONVOLATILE MEMORY) =====================
void loadConfigFromNVS() {
  prefs.begin("brankas", false);
  savedPin          = prefs.getString("pin", DEFAULT_PIN);
  autoLockSec       = prefs.getUShort("autolock", DEFAULT_AUTOLOCK_S);
  ldrThreshold      = prefs.getUShort("ldr_th", DEFAULT_LDR_THRESHOLD);
  ldrBrightIsLow    = prefs.getBool("ldr_low", DEFAULT_LDR_BRIGHT_LOW);
  tamperEnabled     = prefs.getBool("tamper_en", true);
  statUnlockSuccess = prefs.getUInt("ok_cnt", 0);
  statPinFailed     = prefs.getUInt("fail_cnt", 0);
  statAlarmCount    = prefs.getUInt("alm_cnt", 0);
  statTamperCount   = prefs.getUInt("tmp_cnt", 0);
  Serial.printf("[NVS] Dimuat: AutoLock=%us | LDR_Th=%u (%s) | Tamper=%s\n",
                autoLockSec, ldrThreshold,
                ldrBrightIsLow ? "Terang=LOW" : "Terang=HIGH",
                tamperEnabled ? "ON" : "OFF");
  Serial.printf("[NVS] Statistik: Sukses=%lu | Gagal=%lu | Alarm=%lu | Tamper=%lu\n",
                (unsigned long)statUnlockSuccess,
                (unsigned long)statPinFailed,
                (unsigned long)statAlarmCount,
                (unsigned long)statTamperCount);
}

void saveStatsToNVS() {
  prefs.putUInt("ok_cnt", statUnlockSuccess);
  prefs.putUInt("fail_cnt", statPinFailed);
  prefs.putUInt("alm_cnt", statAlarmCount);
  prefs.putUInt("tmp_cnt", statTamperCount);
}

// ===================== 5. MODUL SENSOR MC-38 & LDR (ADC) =====================
bool readDoorRawOpen() {
  bool levelHigh = (digitalRead(PIN_DOOR_SENSOR) == HIGH);
  return DOOR_OPEN_IS_HIGH ? levelHigh : !levelHigh;
}

bool isLdrBrightNow() {
  if (ldrBrightIsLow) {
    return (ldrAdcAvg < ldrThreshold);
  }
  return (ldrAdcAvg > ldrThreshold);
}

void computeLdrMetrics() {
  ldrAdcAvg  = (uint16_t)(ldrBufSum / LDR_FILTER_SAMPLES);
  ldrVoltage = (ldrAdcAvg / 4095.0f) * 3.3f;
  int pct = ldrBrightIsLow ? map(ldrAdcAvg, 4095, 0, 0, 100)
                           : map(ldrAdcAvg, 0, 4095, 0, 100);
  ldrLightPct = (uint8_t)constrain(pct, 0, 100);
}

void initLdrFilter() {
  ldrBufSum = 0;
  for (uint8_t i = 0; i < LDR_FILTER_SAMPLES; i++) {
    uint16_t sample = (uint16_t)analogRead(PIN_LDR_AO);
    ldrBuffer[i] = sample;
    ldrBufSum += sample;
  }
  ldrAdcRaw = ldrBuffer[LDR_FILTER_SAMPLES - 1];
  ldrBufIdx = 0;
  computeLdrMetrics();
}

// ===================== 6. MODUL FSM & LOGIKA BRANKAS =====================
const char *stateToString(SafeState st) {
  switch (st) {
    case STATE_LOCKED:        return "LOCKED";
    case STATE_UNLOCKED:      return "UNLOCKED";
    case STATE_CHANGE_PIN:    return "CHANGE_PIN";
    case STATE_ALARM_LOCKOUT: return "ALARM_LOCKOUT";
    case STATE_ALARM_TAMPER:  return "ALARM_TAMPER";
    case STATE_FEEDBACK:      return "FEEDBACK";
    default:                  return "UNKNOWN";
  }
}

void enterState(SafeState newState) {
  currentState = newState;
  idleSec = 0;
  setLcdBacklight(true);
  Serial.printf("[FSM] State -> %s\n", stateToString(newState));

  switch (newState) {
    case STATE_LOCKED:
      inputPin = "";
      waitingDoorCloseToLock = false;
      doorCloseSettlePending = false;
      doorOpen = readDoorRawOpen();
      doorTamperArmed = !doorOpen;
      ldrTamperArmed  = false;
      ldrDarkStreak   = 0;
      ldrBrightStreak = 0;
      updateLockedHeader();
      updatePinLine();
      Serial.printf("[SECURITY] MC-38 Anti-Tamper: %s | LDR: menunggu gelap 2 dtk\n",
                    doorTamperArmed ? "ARMED (Pintu tertutup)" : "STANDBY (Tutup pintu dulu)");
      break;

    case STATE_UNLOCKED:
      inputPin = "";
      doorTamperArmed = false;
      ldrTamperArmed  = false;
      updateUnlockedScreen();
      break;

    case STATE_CHANGE_PIN:
      inputPin = "";
      waitingDoorCloseToLock = false;
      doorCloseSettlePending = false;
      lcdPrintLine(0, "PIN BARU (4-6):");
      updatePinLine();
      break;

    case STATE_ALARM_LOCKOUT: {
      inputPin = "";
      alarmRemainSec = ALARM_LOCKOUT_SEC;
      lcdPrintLine(0, "ALARM! TERKUNCI");
      char buf[17];
      snprintf(buf, sizeof(buf), "Tunggu: %2u dtk", alarmRemainSec);
      lcdPrintLine(1, buf);
      playBeepPattern(BEEP_ALARM, 1);
      break;
    }

    case STATE_ALARM_TAMPER:
      inputPin = "";
      lcdPrintLine(0, tamperTitle);
      updatePinLine();
      playBeepPattern(BEEP_TAMPER, 3);
      break;

    case STATE_FEEDBACK:
      break;
  }
}

void showFeedback(const char *line0, const char *line1,
                  unsigned long durationMs, SafeState nextState) {
  currentState           = STATE_FEEDBACK;
  nextStateAfterFeedback = nextState;
  feedbackStartMs        = millis();
  feedbackDurationMs     = durationMs;
  setLcdBacklight(true);
  lcdPrintLine(0, line0);
  lcdPrintLine(1, line1);
}

void unlockSafe() {
  wrongAttempts          = 0;
  waitingDoorCloseToLock = false;
  doorCloseSettlePending = false;
  autoLockRemainSec      = autoLockSec;
  doorTamperArmed        = false;
  ldrTamperArmed         = false;
  statUnlockSuccess++;
  saveStatsToNVS();

  Serial.printf("[EVENT] Akses DITERIMA (Total sukses: %lu)\n",
                (unsigned long)statUnlockSuccess);
  setServoAngle(SERVO_UNLOCK_ANGLE);
  playBeepPattern(BEEP_SUCCESS, 3);
  showFeedback("AKSES DITERIMA!", "Membuka kunci...", 1200, STATE_UNLOCKED);
}

void lockSafe(const char *reason) {
  waitingDoorCloseToLock = false;
  doorCloseSettlePending = false;
  Serial.printf("[EVENT] Mengunci brankas (Alasan: %s)\n", reason);
  setServoAngle(SERVO_LOCK_ANGLE);
  playBeepPattern(BEEP_LOCK, 1);
  showFeedback("MENGUNCI...", "Brankas aman", 900, STATE_LOCKED);
}

void triggerTamperAlarm(const char *lcdHeader, const char *logDetail) {
  if (currentState == STATE_ALARM_TAMPER) return;
  statTamperCount++;
  statAlarmCount++;
  saveStatsToNVS();
  snprintf(tamperTitle, sizeof(tamperTitle), "%-16.16s", lcdHeader);
  Serial.printf("[SECURITY][ALARM] %s (Total tamper: %lu)\n",
                logDetail, (unsigned long)statTamperCount);
  enterState(STATE_ALARM_TAMPER);
}

void startDoorCloseSettle() {
  doorCloseSettlePending = true;
  doorCloseSettleStartMs = millis();
  Serial.printf("[SECURITY] Pintu terdeteksi tutup -> jeda %u ms sebelum mengunci...\n",
                DOOR_LOCK_SETTLE_MS);
  if (currentState == STATE_UNLOCKED) {
    updateUnlockedScreen();
  }
}

// ===================== 7. PROSES EVENT SENSOR (MC-38 & LDR) =====================
void onDoorStateChanged(bool isOpenNow) {
  Serial.printf("[EXT_INT] MC-38 Pintu -> %s (Total ISR: %lu)\n",
                isOpenNow ? "TERBUKA" : "TERTUTUP",
                (unsigned long)doorIsrTotal);

  if (!isOpenNow) {
    doorLastClosedMs = millis();
  } else {
    // Jika pintu terbuka lagi saat sedang menunggu jeda kunci, batalkan jeda kunci
    if (doorCloseSettlePending) {
      doorCloseSettlePending = false;
      Serial.println("[SECURITY] Pintu dibuka kembali -> jeda penguncian dibatalkan");
    }
  }

  if (currentState == STATE_LOCKED) {
    if (!isOpenNow) {
      if (!doorTamperArmed) {
        doorTamperArmed = true;
        Serial.println("[SECURITY] Pintu ditutup -> Anti-Tamper MC-38 ARMED");
      }
      updateLockedHeader();
    } else {
      updateLockedHeader();
      if (tamperEnabled && doorTamperArmed) {
        triggerTamperAlarm("ALARM: PINTU!", "MC-38 mendeteksi pintu dibuka paksa saat LOCKED!");
      }
    }
  } else if (currentState == STATE_UNLOCKED) {
    if (!isOpenNow && waitingDoorCloseToLock) {
      startDoorCloseSettle();
    } else {
      updateUnlockedScreen();
    }
  } else if (currentState == STATE_FEEDBACK && nextStateAfterFeedback == STATE_UNLOCKED) {
    if (!isOpenNow && waitingDoorCloseToLock) {
      startDoorCloseSettle();
    }
  }
}

void updateDoorSensor() {
  bool edgeDetected = false;
  portENTER_CRITICAL(&doorMux);
  if (flagDoorInterrupt) {
    flagDoorInterrupt = false;
    edgeDetected = true;
    doorIsrTotal = doorIntCount;
  }
  portEXIT_CRITICAL(&doorMux);

  if (edgeDetected) {
    doorPendingDebounce = true;
    doorLastEdgeMs = millis();
  }

  if (doorPendingDebounce && (millis() - doorLastEdgeMs >= DOOR_DEBOUNCE_MS)) {
    doorPendingDebounce = false;
    bool nowOpen = readDoorRawOpen();
    if (nowOpen != doorOpen) {
      doorOpen = nowOpen;
      onDoorStateChanged(doorOpen);
    }
  }

  // Jalankan penguncian otomatis hanya setelah pintu tetap tertutup selama DOOR_LOCK_SETTLE_MS
  if (doorCloseSettlePending) {
    if (doorOpen) {
      doorCloseSettlePending = false;
    } else if (millis() - doorCloseSettleStartMs >= DOOR_LOCK_SETTLE_MS) {
      doorCloseSettlePending = false;
      lockSafe("DOOR_CLOSED_AUTOLOCK");
    }
  }
}

void updateLdrSensor() {
  if (millis() - lastLdrSampleMs < LDR_SAMPLE_INTERVAL_MS) return;
  lastLdrSampleMs = millis();

  // Moving average filter (ring buffer)
  ldrAdcRaw = (uint16_t)analogRead(PIN_LDR_AO);
  ldrBufSum -= ldrBuffer[ldrBufIdx];
  ldrBuffer[ldrBufIdx] = ldrAdcRaw;
  ldrBufSum += ldrAdcRaw;
  ldrBufIdx = (ldrBufIdx + 1) % LDR_FILTER_SAMPLES;
  computeLdrMetrics();

  if (currentState == STATE_LOCKED && tamperEnabled) {
    bool bright = isLdrBrightNow();
    if (!ldrTamperArmed) {
      if (!bright) {
        ldrDarkStreak++;
        if (ldrDarkStreak >= LDR_DARK_ARM_STREAK) {
          ldrTamperArmed  = true;
          ldrBrightStreak = 0;
          Serial.printf("[LDR] Kondisi gelap stabil -> Anti-Cahaya ARMED (ADC=%u, %.2fV, Th=%u)\n",
                        ldrAdcAvg, ldrVoltage, ldrThreshold);
        }
      } else {
        ldrDarkStreak = 0;
      }
    } else {
      if (bright) {
        ldrBrightStreak++;
        if (ldrBrightStreak >= LDR_BRIGHT_TRIP_STREAK) {
          char detail[72];
          snprintf(detail, sizeof(detail),
                   "LDR deteksi cahaya masuk! ADC=%u (%.2fV, %u%%, Th=%u)",
                   ldrAdcAvg, ldrVoltage, ldrLightPct, ldrThreshold);
          triggerTamperAlarm("ALARM: CAHAYA!", detail);
        }
      } else {
        ldrBrightStreak = 0;
      }
    }
  } else {
    ldrDarkStreak   = 0;
    ldrBrightStreak = 0;
  }
}

// ===================== 8. HANDLER INPUT KEYPAD =====================
void handleKeypad() {
  char key = keypad.getKey();
  if (!key) return;

  idleSec = 0;

  // Bangunkan backlight LCD tanpa mengetik angka bila sedang mode hemat daya
  if (!lcdBacklightOn) {
    setLcdBacklight(true);
    playBeepPattern(BEEP_KEY, 1);
    return;
  }

  // Abaikan tombol saat feedback singkat atau lockout salah PIN 3x
  if (currentState == STATE_FEEDBACK || currentState == STATE_ALARM_LOCKOUT) {
    return;
  }

  if (currentState != STATE_ALARM_TAMPER || !buzzerPlaying) {
    playBeepPattern(BEEP_KEY, 1);
  }
  Serial.printf("[KEYPAD] Tombol='%c' | State=%s\n", key, stateToString(currentState));

  // ---------- STATE: LOCKED atau ALARM_TAMPER ----------
  if (currentState == STATE_LOCKED || currentState == STATE_ALARM_TAMPER) {
    if (key >= '0' && key <= '9') {
      if (inputPin.length() < MAX_PIN_LEN) {
        inputPin += key;
        updatePinLine();
      }
    } else if (key == '*') {
      inputPin = "";
      updatePinLine();
    } else if (key == '#') {
      if (inputPin.length() == 0) return;

      if (inputPin == savedPin) {
        unlockSafe();
      } else {
        inputPin = "";
        statPinFailed++;

        if (currentState == STATE_ALARM_TAMPER) {
          saveStatsToNVS();
          playBeepPattern(BEEP_ERROR, 1);
          updatePinLine();
          Serial.println("[EVENT] PIN salah saat ALARM_TAMPER -> alarm tetap aktif");
          return;
        }

        wrongAttempts++;
        playBeepPattern(BEEP_ERROR, 1);

        if (wrongAttempts >= MAX_WRONG_ATTEMPTS) {
          statAlarmCount++;
          saveStatsToNVS();
          Serial.printf("[EVENT] ALARM! Salah PIN %ux (Total alarm: %lu)\n",
                        wrongAttempts, (unsigned long)statAlarmCount);
          enterState(STATE_ALARM_LOCKOUT);
        } else {
          saveStatsToNVS();
          char buf[17];
          snprintf(buf, sizeof(buf), "Sisa coba: %u", MAX_WRONG_ATTEMPTS - wrongAttempts);
          Serial.printf("[EVENT] PIN SALAH (%u/%u)\n", wrongAttempts, MAX_WRONG_ATTEMPTS);
          showFeedback("PIN SALAH!", buf, 1300, STATE_LOCKED);
        }
      }
    }
  }

  // ---------- STATE: UNLOCKED ----------
  else if (currentState == STATE_UNLOCKED) {
    if (key == '*') {
      if (doorOpen) {
        waitingDoorCloseToLock = true;
        playBeepPattern(BEEP_ERROR, 1);
        Serial.println("[SECURITY] Tidak bisa mengunci saat pintu masih terbuka -> menunggu tutup");
        showFeedback("TUTUP PINTU!", "Kunci otomatis..", 1200, STATE_UNLOCKED);
      } else {
        lockSafe("MANUAL_KEYPAD");
      }
    } else if (key == 'A') {
      enterState(STATE_CHANGE_PIN);
    }
  }

  // ---------- STATE: CHANGE_PIN ----------
  else if (currentState == STATE_CHANGE_PIN) {
    if (key >= '0' && key <= '9') {
      if (inputPin.length() < MAX_PIN_LEN) {
        inputPin += key;
        updatePinLine();
      }
    } else if (key == '*') {
      showFeedback("GANTI PIN BATAL", "Kembali terbuka", 900, STATE_UNLOCKED);
    } else if (key == '#') {
      if (inputPin.length() < MIN_PIN_LEN) {
        playBeepPattern(BEEP_ERROR, 1);
        showFeedback("PIN TERLALU", "PENDEK (4-6)!", 1200, STATE_CHANGE_PIN);
      } else {
        savedPin = inputPin;
        prefs.putString("pin", savedPin);
        Serial.println("[NVS] PIN baru berhasil disimpan ke memori nonvolatile");
        playBeepPattern(BEEP_SUCCESS, 3);
        showFeedback("PIN TERSIMPAN!", "Tersimpan di NVS", 1300, STATE_UNLOCKED);
      }
    }
  }
}

// ===================== 9. HANDLER TICK 1 DETIK (HARDWARE TIMER ISR) =====================
void handleOneSecondTick(uint32_t ticks) {
  uptimeSec = ticks;

  // Opsional: cetak data ADC LDR tiap 1 detik untuk bahan grafik/tabel laporan
  if (ldrLiveMonitor) {
    Serial.printf("[ADC_MON] t=%lus | Raw=%u | Avg=%u | V=%.2fV | Cahaya=%u%% | Pintu=%s\n",
                  (unsigned long)uptimeSec, ldrAdcRaw, ldrAdcAvg, ldrVoltage,
                  ldrLightPct, doorOpen ? "TERBUKA" : "TERTUTUP");
  }

  if (currentState == STATE_ALARM_LOCKOUT) {
    if (alarmRemainSec > 1) {
      alarmRemainSec--;
      char buf[17];
      snprintf(buf, sizeof(buf), "Tunggu: %2u dtk", alarmRemainSec);
      lcdPrintLine(1, buf);
      playBeepPattern(BEEP_ALARM, 1);
    } else {
      alarmRemainSec = 0;
      wrongAttempts  = 0;
      Serial.println("[EVENT] Lockout alarm selesai -> kembali ke STATE_LOCKED");
      enterState(STATE_LOCKED);
    }
  } else if (currentState == STATE_ALARM_TAMPER) {
    playBeepPattern(BEEP_TAMPER, 3);
  } else if (currentState == STATE_UNLOCKED && autoLockSec > 0) {
    if (waitingDoorCloseToLock) {
      if (doorOpen) {
        doorWarnBeepDiv++;
        if (doorWarnBeepDiv >= 3) {
          doorWarnBeepDiv = 0;
          playBeepPattern(BEEP_KEY, 1);
        }
      } else if (!doorCloseSettlePending) {
        startDoorCloseSettle();
      }
    } else if (autoLockRemainSec > 1) {
      autoLockRemainSec--;
      updateUnlockedScreen();
    } else {
      if (!doorOpen && (millis() - doorLastClosedMs >= DOOR_LOCK_SETTLE_MS)) {
        lockSafe("AUTO_LOCK_TIMER");
      } else if (!doorOpen) {
        waitingDoorCloseToLock = true;
        startDoorCloseSettle();
      } else {
        waitingDoorCloseToLock = true;
        doorWarnBeepDiv = 0;
        Serial.println("[SECURITY] Waktu Auto-Lock habis, menunggu pintu ditutup...");
        playBeepPattern(BEEP_ERROR, 1);
        updateUnlockedScreen();
      }
    }
  } else if (currentState == STATE_LOCKED) {
    if (lcdBacklightOn) {
      idleSec++;
      if (idleSec >= LCD_IDLE_SLEEP_SEC) {
        setLcdBacklight(false);
      }
    }
  }
}

// ===================== 10. MODUL UART COMMAND CONSOLE =====================
const char *resetReasonToString(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_POWERON:  return "POWER_ON";
    case ESP_RST_EXT:      return "EXTERNAL_PIN_RESET";
    case ESP_RST_SW:       return "SOFTWARE_RESET";
    case ESP_RST_PANIC:    return "EXCEPTION_PANIC";
    case ESP_RST_INT_WDT:  return "INTERRUPT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT (Pemulihan Watchdog)";
    case ESP_RST_WDT:      return "OTHER_WDT";
    case ESP_RST_BROWNOUT: return "BROWNOUT (Tegangan Drop)";
    default:               return "OTHER";
  }
}

void printSensorStatus() {
  Serial.println("---------- DATA SENSOR ----------");
  Serial.printf("MC-38 Pintu : %s | Ext-ISR=%lu | Armed=%s\n",
                doorOpen ? "TERBUKA (HIGH)" : "TERTUTUP (LOW)",
                (unsigned long)doorIsrTotal,
                doorTamperArmed ? "YES" : "NO");
  Serial.printf("LDR ADC     : Raw=%u | Avg(%u)=%u | Tegangan=%.2fV | Cahaya=%u%%\n",
                ldrAdcRaw, LDR_FILTER_SAMPLES, ldrAdcAvg, ldrVoltage, ldrLightPct);
  Serial.printf("LDR Config  : Threshold=%u | Mode=%s | Status=%s | Armed=%s\n",
                ldrThreshold,
                ldrBrightIsLow ? "Terang=LOW" : "Terang=HIGH",
                isLdrBrightNow() ? "TERANG" : "GELAP",
                ldrTamperArmed ? "YES" : "NO");
  Serial.println("---------------------------------");
}

void processUartCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  String upper = cmd;
  upper.toUpperCase();

  if (upper == "HELP") {
    Serial.println("========== PERINTAH UART BRANKAS ==========");
    Serial.println("STATUS             : Info lengkap sistem, PWM, sensor, uptime");
    Serial.println("SENSORS            : Baca detail sensor MC-38 & ADC LDR");
    Serial.println("STATS              : Statistik akses & tamper dari NVS Flash");
    Serial.println("I2CCHECK           : Uji koneksi I2C ke LCD 16x2");
    Serial.println("LDRMON             : Toggle log live ADC LDR tiap 1 detik");
    Serial.println("CALLDR             : Kalibrasi otomatis LDR saat kotak tertutup");
    Serial.println("LDRTH <0-4095>     : Atur threshold ADC LDR manual (NVS)");
    Serial.println("LDRMODE LOW|HIGH   : Atur polaritas modul LDR (NVS)");
    Serial.println("TAMPER ON|OFF      : Aktif/nonaktifkan sensor anti-tamper");
    Serial.println("AUTOLOCK <detik>   : Atur auto-lock (0=OFF, 5-300 dtk)");
    Serial.println("RESETPIN           : Reset PIN kembali ke default (1234)");
    Serial.println("RESETALARM         : Matikan alarm aktif & kembali ke LOCKED");
    Serial.println("RESETSTATS         : Reset counter statistik di NVS");
    Serial.println("TESTWDT            : Uji pemulihan otomatis Watchdog Timer");
    Serial.println("===========================================");
  } else if (upper == "STATUS") {
    int pulseUs = map(currentServoAngle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
    Serial.println("---------- STATUS SISTEM ----------");
    Serial.printf("FSM State   : %s\n", stateToString(currentState));
    Serial.printf("CPU Clock   : %lu MHz\n", (unsigned long)getCpuFrequencyMhz());
    Serial.printf("Uptime (ISR): %lu detik\n", (unsigned long)uptimeSec);
    Serial.printf("LCD I2C     : %s (0x%02X) | Backlight=%s\n",
                  lcdReady ? "OK" : "ERROR", LCD_ADDRESS, lcdBacklightOn ? "ON" : "OFF");
    Serial.printf("Servo PWM   : %d deg (%d us @ 50Hz)\n", currentServoAngle, pulseUs);
    Serial.printf("Auto-Lock   : %u detik | Tamper=%s\n",
                  autoLockSec, tamperEnabled ? "ON" : "OFF");
    Serial.printf("Salah PIN   : %u / %u\n", wrongAttempts, MAX_WRONG_ATTEMPTS);
    printSensorStatus();
  } else if (upper == "SENSORS" || upper == "LDR") {
    printSensorStatus();
  } else if (upper == "STATS") {
    Serial.printf("[NVS STATS] Sukses=%lu | Gagal=%lu | Alarm=%lu | Tamper=%lu\n",
                  (unsigned long)statUnlockSuccess,
                  (unsigned long)statPinFailed,
                  (unsigned long)statAlarmCount,
                  (unsigned long)statTamperCount);
  } else if (upper == "I2CCHECK") {
    lcdReady = checkI2CDevice(LCD_ADDRESS);
    Serial.printf("[I2C] Alamat 0x%02X -> %s\n",
                  LCD_ADDRESS, lcdReady ? "TERDETEKSI (ACK)" : "TIDAK MERESPONS (NACK)");
  } else if (upper == "LDRMON") {
    ldrLiveMonitor = !ldrLiveMonitor;
    Serial.printf("[LDR] Live monitor 1 Hz -> %s\n", ldrLiveMonitor ? "ON" : "OFF");
  } else if (upper == "CALLDR") {
    uint16_t newTh;
    if (ldrBrightIsLow) {
      newTh = (ldrAdcAvg > 700) ? (ldrAdcAvg - 700) : 500;
    } else {
      newTh = (ldrAdcAvg + 700 < 3800) ? (ldrAdcAvg + 700) : 3500;
    }
    ldrThreshold = newTh;
    prefs.putUShort("ldr_th", ldrThreshold);
    Serial.printf("[NVS][LDR] Kalibrasi gelap=%u (%.2fV) -> Threshold baru=%u tersimpan!\n",
                  ldrAdcAvg, ldrVoltage, ldrThreshold);
  } else if (upper.startsWith("LDRTH ")) {
    int val = cmd.substring(6).toInt();
    if (val >= 100 && val <= 3995) {
      ldrThreshold = (uint16_t)val;
      prefs.putUShort("ldr_th", ldrThreshold);
      Serial.printf("[NVS][LDR] Threshold manual disimpan: %u\n", ldrThreshold);
    } else {
      Serial.println("[UART][ERROR] Nilai threshold harus 100 - 3995");
    }
  } else if (upper == "LDRMODE LOW") {
    ldrBrightIsLow = true;
    prefs.putBool("ldr_low", true);
    Serial.println("[NVS][LDR] Mode polaritas: Terang = ADC RENDAH (LOW)");
  } else if (upper == "LDRMODE HIGH") {
    ldrBrightIsLow = false;
    prefs.putBool("ldr_low", false);
    Serial.println("[NVS][LDR] Mode polaritas: Terang = ADC TINGGI (HIGH)");
  } else if (upper == "TAMPER ON") {
    tamperEnabled = true;
    prefs.putBool("tamper_en", true);
    Serial.println("[NVS] Sensor Anti-Tamper (MC-38 & LDR) -> ON");
  } else if (upper == "TAMPER OFF") {
    tamperEnabled = false;
    prefs.putBool("tamper_en", false);
    Serial.println("[NVS] Sensor Anti-Tamper (MC-38 & LDR) -> OFF");
  } else if (upper.startsWith("AUTOLOCK ")) {
    int val = cmd.substring(9).toInt();
    if (val == 0 || (val >= 5 && val <= 300)) {
      autoLockSec = (uint16_t)val;
      prefs.putUShort("autolock", autoLockSec);
      Serial.printf("[NVS] Auto-lock diperbarui menjadi %u detik\n", autoLockSec);
    } else {
      Serial.println("[UART][ERROR] Nilai harus 0 (nonaktif) atau 5-300 detik");
    }
  } else if (upper == "RESETPIN") {
    savedPin = DEFAULT_PIN;
    prefs.putString("pin", savedPin);
    Serial.println("[NVS] PIN berhasil di-reset ke default (1234)");
  } else if (upper == "RESETALARM") {
    wrongAttempts = 0;
    buzzerHardwareOff();
    buzzerPlaying = false;
    enterState(STATE_LOCKED);
    Serial.println("[EVENT] Alarm dimatikan via UART -> kembali ke STATE_LOCKED");
  } else if (upper == "RESETSTATS") {
    statUnlockSuccess = 0;
    statPinFailed     = 0;
    statAlarmCount    = 0;
    statTamperCount   = 0;
    saveStatsToNVS();
    Serial.println("[NVS] Statistik akses & tamper telah dinolkan");
  } else if (upper == "TESTWDT") {
    Serial.printf("[WDT] Simulasi hang dimulai! Reset otomatis dalam %lu detik...\n",
                  (unsigned long)WDT_TIMEOUT_SEC);
    lcdPrintLine(0, "UJI WATCHDOG...");
    lcdPrintLine(1, "Reset otomatis..");
    Serial.flush();
    while (true) {
      // Sengaja macet tanpa esp_task_wdt_reset() untuk uji pemulihan WDT
    }
  } else {
    Serial.printf("[UART] Perintah tidak dikenal: '%s' (ketik HELP)\n", cmd.c_str());
  }
}

void updateSerialConsole() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (uartIdx > 0) {
        uartBuf[uartIdx] = '\0';
        processUartCommand(String(uartBuf));
        uartIdx = 0;
      }
    } else if (uartIdx < sizeof(uartBuf) - 1) {
      uartBuf[uartIdx++] = c;
    }
  }
}

// ===================== SETUP SISTEM =====================
void setup() {
  Serial.begin(115200);
  delay(200);

  Serial.println("\n================================================");
  Serial.println(" SMART DIGITAL SAFE BOX - ESP32 (CCE61307 FULL)");
  Serial.println("================================================");
  Serial.printf("[BOOT] CPU Clock    : %lu MHz\n", (unsigned long)getCpuFrequencyMhz());
  Serial.printf("[BOOT] Reset Reason : %s\n", resetReasonToString(esp_reset_reason()));

  // 1. Konfigurasi GPIO Buzzer (via Driver BC547), Keypad & MC-38 Door Switch
  pinMode(PIN_BUZZER, OUTPUT);
  gpio_set_drive_capability((gpio_num_t)PIN_BUZZER, GPIO_DRIVE_CAP_3);
  buzzerHardwareOff();
  keypad.setDebounceTime(KEYPAD_DEBOUNCE_MS);

  pinMode(PIN_DOOR_SENSOR, INPUT_PULLUP);
  doorOpen = readDoorRawOpen();
  attachInterrupt(digitalPinToInterrupt(PIN_DOOR_SENSOR), onDoorSensorISR, CHANGE);
  Serial.printf("[EXT_INT] MC-38 (D23) aktif | Status awal pintu: %s\n",
                doorOpen ? "TERBUKA" : "TERTUTUP");

  // 2. Konfigurasi ADC 12-bit untuk Sensor LDR 4-Pin (D34 / ADC1)
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_LDR_AO, ADC_11db);
  initLdrFilter();
  Serial.printf("[ADC] LDR (D34) aktif | Awal: ADC=%u (%.2fV, %u%% cahaya)\n",
                ldrAdcAvg, ldrVoltage, ldrLightPct);

  // 3. Inisialisasi Bus I2C (100 kHz) & Deteksi LCD
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);
  lcdReady = checkI2CDevice(LCD_ADDRESS);
  if (lcdReady) {
    lcd.init();
    lcd.backlight();
    lcdBacklightOn = true;
    Serial.printf("[I2C] LCD 16x2 terdeteksi di alamat 0x%02X\n", LCD_ADDRESS);
  } else {
    Serial.printf("[I2C][ERROR] LCD tidak merespons di 0x%02X! Mode fallback UART aktif.\n",
                  LCD_ADDRESS);
  }

  // 4. Inisialisasi PWM Servo SG90 (Safe State = TERKUNCI saat boot/reset)
  ESP32PWM::allocateTimer(0);
  lockServo.setPeriodHertz(50);
  lockServo.attach(PIN_SERVO, SERVO_MIN_US, SERVO_MAX_US);
  setServoAngle(SERVO_LOCK_ANGLE);

  // 5. Muat konfigurasi & statistik dari NVS Flash
  loadConfigFromNVS();

  // 6. Inisialisasi Hardware Timer Interrupt 1 Hz (kompatibel Core v2.x & v3.x)
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  sysTimer = timerBegin(1000000);
  timerAttachInterrupt(sysTimer, &onTimer1SecISR);
  timerAlarm(sysTimer, 1000000, true, 0);
#else
  sysTimer = timerBegin(0, 80, true);
  timerAttachInterrupt(sysTimer, &onTimer1SecISR, true);
  timerAlarmWrite(sysTimer, 1000000, true);
  timerAlarmEnable(sysTimer);
#endif
  Serial.println("[TIMER] Hardware Timer Interrupt 1 Hz aktif");

  // 7. Inisialisasi Task Watchdog Timer (TWDT) 5 detik
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t twdtConfig = {};
  twdtConfig.timeout_ms     = WDT_TIMEOUT_SEC * 1000;
  twdtConfig.idle_core_mask = (1 << portNUM_PROCESSORS) - 1;
  twdtConfig.trigger_panic  = true;
  if (esp_task_wdt_reconfigure(&twdtConfig) != ESP_OK) {
    esp_task_wdt_init(&twdtConfig);
  }
#else
  esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
#endif
  esp_task_wdt_add(NULL);
  Serial.printf("[WDT] Task Watchdog Timer aktif (timeout=%lu detik)\n",
                (unsigned long)WDT_TIMEOUT_SEC);

  // Pesan pembuka non-blocking -> otomatis masuk STATE_LOCKED
  playBeepPattern(BEEP_KEY, 1);
  showFeedback("BRANKAS DIGITAL", "Sistem Siap...", 1200, STATE_LOCKED);
  Serial.println("[INFO] Ketik HELP atau SENSORS di Serial Monitor.");
}

// ===================== LOOP UTAMA (100% NON-BLOCKING) =====================
void loop() {
  // 1. Reset Watchdog Timer agar sistem tidak dianggap hang
  esp_task_wdt_reset();

  // 2. Proses flag dari Hardware Timer ISR (1 Hz)
  bool tickNow = false;
  uint32_t ticksSnapshot = 0;
  portENTER_CRITICAL(&timerMux);
  if (flagOneSecTick) {
    flagOneSecTick = false;
    tickNow = true;
    ticksSnapshot = isrTickCount;
  }
  portEXIT_CRITICAL(&timerMux);

  if (tickNow) {
    handleOneSecondTick(ticksSnapshot);
  }

  // 3. Cek transisi pesan feedback non-blocking
  if (currentState == STATE_FEEDBACK) {
    if (millis() - feedbackStartMs >= feedbackDurationMs) {
      enterState(nextStateAfterFeedback);
    }
  }

  // 4. Jalankan seluruh modul sensor, input, dan output secara paralel non-blocking
  updateDoorSensor();
  updateLdrSensor();
  updateBuzzer();
  handleKeypad();
  updateSerialConsole();

  // Yield ringan 1 ms untuk FreeRTOS idle task
  delay(1);
}