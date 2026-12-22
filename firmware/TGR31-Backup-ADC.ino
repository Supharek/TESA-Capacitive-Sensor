/*
 * ============================================================================
 * TESA TOP GUN RALLY 2026 - TGR-31 (BACKUP PLAN: Method 3 - Fixed Time + ADC)
 * ไม่ใช้ LM393 และไม่ใช้ Trimpot — ใช้เฉพาะ ESP32 + R1 (1 MOhm) + กล่องเซ็นเซอร์
 * ============================================================================
 *
 * การต่อสาย (แผนสำรองฉุกเฉินกรณี LM393 มีปัญหา):
 *   - ESP32 GPIO 18 (Charge)  --> ตัวต้านทาน R1 (1 MOhm) --> จุด Vc (แผ่นทองแดงขั้วที่ 1)
 *   - ESP32 GPIO 34 (ADC)     --> จัมพ์เข้าจุด Vc โดยตรง
 *   - แผ่นทองแดงขั้วที่ 2       --> GND
 *   - สวิตช์ปุ่มกด             --> GPIO 23 กับ GND (ขาเดิม)
 *   - ไฟ LED บนบอร์ด          --> GPIO 2 (ขาเดิม, ติด 200 ms ทุกครั้งที่ส่งค่า)
 *
 * หลักการคำนวณ (Day2.pdf หน้า 20):
 *   Cx = -t_ch / (R1 * ln(1 - Vc / Vcc))
 *   (ชาร์จเวลาคงที่ 30 us ด้วย CPU Cycle -> ตัดขาชาร์จเป็น High-Z -> อ่านแรงดันด้วย ADC)
 *
 * คำสั่งผ่าน Serial Monitor / PuTTY (9600 baud, Flow control = None):
 *   - MOIST    : แสดงผล "Moisture Level = XX.XX %" (ค่าเริ่มต้นสำหรับวันแข่ง)
 *   - CAP      : แสดงผล "Capacitance = XX.XX pF"
 *   - BOTH     : แสดงทั้ง C (pF), Vc (mV) และ Moisture (%)
 *   - BOXZERO  : วัดกล่องเปล่า (อ้างอิงที่ 8.30 pF) เพื่อชดเชยความจุแฝงของขา GPIO 34
 *   - ZERO     : วัดแบบถอดกล่อง/คาปาออก (ตั้งจุด 0.00 pF)
 *   - SHOW     : ดูสถานะแรงดัน Vc, ค่า C และค่าความชื้นปัจจุบัน
 *   - RAW      : เปิด/ปิด การแสดงค่า Vc (mV) และ C (pF) หลังกดปุ่ม
 *   - RESETCAL : ล้างค่า NVS กลับสู่ค่าเริ่มต้น
 * ============================================================================
 */

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include "soc/soc.h"
#include "soc/gpio_reg.h"

#if !defined(__XTENSA__)
  #include "esp_cpu.h"
#endif

// ------------------------- 1. Pin Configuration -------------------------
#define PIN_CHARGE            18
#define PIN_ADC               34         // ADC1_CH6 (Input-only)
#define PIN_BUTTON            23
#define PIN_LED               2

#define TEAM_ID               "TGR-31"
#define SERIAL_BAUD           9600
#define LED_ACTIVE_HIGH       1

// โหมดแสดงผลเริ่มต้น: 0 = CAP, 1 = MOIST (วันแข่ง), 2 = BOTH
#define DEFAULT_OUTPUT_MODE   1

// ------------------------- 2. Circuit & Calibration Parameters ----------
#define R1_MEGAOHMS           1.000000   // ตัวต้านทานชาร์จ 1 MOhm
#define VCC_MV                3300.0     // แรงดันขา GPIO HIGH (3.3 V = 3300 mV)
#define FIXED_CHARGE_US       30.0       // เวลาชาร์จคงที่ 30 us (เหมาะกับช่วง 5 - 40 pF)

// ค่าอ้างอิงเมล็ดกาแฟจริงจากการสอบเทียบ (1 ช่อง = 1.00 cm)
#define REF_C_EMPTY_PF        8.3000000000
#define POUR_C1_PF            15.2000000000
#define POUR_M1_PCT           7.2000000000
#define POUR_C2_PF            24.4000000000
#define POUR_M2_PCT           11.2000000000
#define POUR_C3_PF            28.8000000000
#define POUR_M3_PCT           14.5000000000

// ------------------------- 3. Measurement Parameters --------------------
#define DISCHARGE_US          2000       // เวลาคายประจุต่อรอบ (2 ms)
#define WARMUP_SAMPLES        8
#define MAX_SAMPLES           64         // 64 * 2 ms ≈ 0.13 วินาที (เร็วมาก < 3 วินาที)
#define DEBOUNCE_PRESS_MS     25
#define DEBOUNCE_RELEASE_MS   150
#define LED_ON_MS             200
#define CAL_PASSES            3

#define NVS_NAMESPACE         "tgr_bak_adc1"

Preferences prefs;
portMUX_TYPE timingMux = portMUX_INITIALIZER_UNLOCKED;

enum OutputMode : uint8_t {
  OUT_MODE_CAP   = 0,
  OUT_MODE_MOIST = 1,
  OUT_MODE_BOTH  = 2
};

struct BackupCal {
  double  c_offset_pf;     // ค่าชดเชยความจุแฝงของขา ADC และสายไฟ
  double  c_gain;          // ตัวคูณชดเชยความชัน (ค่าเริ่มต้น 1.0)
  uint8_t output_mode;
};

struct AdcMeasureResult {
  double   vc_mV;
  double   rawC_pF;
  double   capacitance_pF;
  double   moisture_pct;
  double   stdDev_mV;
  uint16_t validSamples;
};

BackupCal cal;
bool rawDebugMode = false;

// ------------------------- 4. Fast Cycle Helpers ------------------------
static inline uint32_t IRAM_ATTR readCpuCycles() {
#if defined(__XTENSA__)
  uint32_t value;
  __asm__ __volatile__("rsr %0, ccount" : "=a"(value));
  return value;
#else
  return (uint32_t)esp_cpu_get_cycle_count();
#endif
}

static inline void IRAM_ATTR pinHighFast(uint8_t pin) {
  REG_WRITE(GPIO_OUT_W1TS_REG, (1UL << pin));
}

static inline void IRAM_ATTR pinLowFast(uint8_t pin) {
  REG_WRITE(GPIO_OUT_W1TC_REG, (1UL << pin));
}

static void setLed(bool on) {
#if LED_ACTIVE_HIGH
  digitalWrite(PIN_LED, on ? HIGH : LOW);
#else
  digitalWrite(PIN_LED, on ? LOW : HIGH);
#endif
}

static void sortValues(double *a, uint16_t n) {
  for (uint16_t i = 1; i < n; i++) {
    double v = a[i];
    int j = (int)i - 1;
    while (j >= 0 && a[j] > v) {
      a[j + 1] = a[j];
      j--;
    }
    a[j + 1] = v;
  }
}

// ------------------------- 5. Core Fixed-Time ADC Engine ----------------
uint32_t measureOneSampleMv(uint32_t chargeCycles) {
  // 1. คายประจุให้เป็น 0V
  pinMode(PIN_CHARGE, OUTPUT);
  pinLowFast(PIN_CHARGE);
  delayMicroseconds(DISCHARGE_US);

  // 2. ชาร์จด้วยเวลาคงที่เป๊ะๆ โดยปิด Interrupt ชั่วคราว
  portENTER_CRITICAL(&timingMux);
  uint32_t start = readCpuCycles();
  pinHighFast(PIN_CHARGE);
  while ((uint32_t)(readCpuCycles() - start) < chargeCycles) {
    // รอให้ครบเวลา FIXED_CHARGE_US พอดี
  }
  // ตัดขาชาร์จเป็น High-Z (INPUT) เพื่อกักแรงดันบนตัวเก็บประจุไว้ขณะอ่าน ADC
  REG_WRITE(GPIO_ENABLE_W1TC_REG, (1UL << PIN_CHARGE));
  portEXIT_CRITICAL(&timingMux);

  // 3. อ่านแรงดัน Vc ที่ค้างอยู่ด้วย ADC ที่สอบเทียบจากโรงงาน (mV)
  uint32_t mv = analogReadMilliVolts(PIN_ADC);

  // 4. กลับมาคายประจุทันที
  pinMode(PIN_CHARGE, OUTPUT);
  pinLowFast(PIN_CHARGE);

  return mv;
}

static double voltageMvToRawCapPf(double vc_mV) {
  if (vc_mV <= 10.0) return 999.99;
  if (vc_mV >= VCC_MV - 20.0) return 0.0;
  double ratio = vc_mV / VCC_MV;
  double denom = R1_MEGAOHMS * log(1.0 - ratio);
  if (denom >= 0.0) return 0.0;
  return -FIXED_CHARGE_US / denom;
}

static double computeMoistureFromC(double c_pf) {
  double m = 0.0;
  if (c_pf <= POUR_C2_PF) {
    const double slope12 = (POUR_M2_PCT - POUR_M1_PCT) / (POUR_C2_PF - POUR_C1_PF);
    m = POUR_M1_PCT + slope12 * (c_pf - POUR_C1_PF);
  } else {
    const double slope23 = (POUR_M3_PCT - POUR_M2_PCT) / (POUR_C3_PF - POUR_C2_PF);
    m = POUR_M2_PCT + slope23 * (c_pf - POUR_C2_PF);
  }
  if (m < 0.0) m = 0.0;
  if (m > 100.0) m = 100.0;
  return m;
}

AdcMeasureResult measureBackupAdc() {
  AdcMeasureResult res = {};
  const double cpuMHz = (double)ESP.getCpuFreqMHz();
  const uint32_t chargeCycles = (uint32_t)(FIXED_CHARGE_US * cpuMHz);

  // Warmup
  for (uint8_t i = 0; i < WARMUP_SAMPLES; i++) {
    measureOneSampleMv(chargeCycles);
  }

  double samples[MAX_SAMPLES];
  for (uint16_t i = 0; i < MAX_SAMPLES; i++) {
    samples[i] = (double)measureOneSampleMv(chargeCycles);
  }

  sortValues(samples, MAX_SAMPLES);
  uint16_t first = MAX_SAMPLES / 4;
  uint16_t last  = MAX_SAMPLES - first;
  uint16_t used  = last - first;

  double sum = 0.0;
  for (uint16_t i = first; i < last; i++) sum += samples[i];
  double meanMv = sum / (double)used;

  double varSum = 0.0;
  for (uint16_t i = first; i < last; i++) {
    double d = samples[i] - meanMv;
    varSum += d * d;
  }

  res.vc_mV          = meanMv;
  res.stdDev_mV      = (used > 1) ? sqrt(varSum / (double)(used - 1)) : 0.0;
  res.validSamples   = used;
  res.rawC_pF        = voltageMvToRawCapPf(meanMv);
  res.capacitance_pF = (res.rawC_pF - cal.c_offset_pf) * cal.c_gain;
  if (res.capacitance_pF < 0.0) res.capacitance_pF = 0.0;
  res.moisture_pct   = computeMoistureFromC(res.capacitance_pF);
  return res;
}

// ------------------------- 6. Calibration & NVS -------------------------
void saveCalibration() {
  prefs.begin(NVS_NAMESPACE, false);
  prefs.putDouble("c_off", cal.c_offset_pf);
  prefs.putDouble("c_gain", cal.c_gain);
  prefs.putUChar("out_mode", cal.output_mode);
  prefs.end();
}

void loadCalibration() {
  prefs.begin(NVS_NAMESPACE, true);
  cal.c_offset_pf = prefs.getDouble("c_off", 0.0);
  cal.c_gain      = prefs.getDouble("c_gain", 1.90);
  cal.output_mode = prefs.getUChar("out_mode", DEFAULT_OUTPUT_MODE);
  prefs.end();

  if (cal.c_gain <= 0.0) cal.c_gain = 1.90;
  if (cal.output_mode > OUT_MODE_BOTH) cal.output_mode = DEFAULT_OUTPUT_MODE;
}

void resetCalibration() {
  prefs.begin(NVS_NAMESPACE, false);
  prefs.clear();
  prefs.end();
  loadCalibration();
}

String readLine() {
  String line;
  while (true) {
    while (Serial.available()) {
      char c = (char)Serial.read();
      if (c == '\r' || c == '\n') {
        if (line.length() == 0) continue;
        Serial.println();
        line.trim();
        return line;
      }
      if (c == '\b' || c == 127) {
        if (line.length() > 0) {
          line.remove(line.length() - 1);
          Serial.print(F("\b \b"));
        }
        continue;
      }
      Serial.print(c);
      line += c;
    }
    delay(5);
  }
}

void commandBoxZero() {
  Serial.println(F("\n[BOXZERO] วางกล่องเปล่า (ห่าง 1 ช่อง) นิ่งๆ แล้วพิมพ์ GO กด Enter:"));
  readLine();
  delay(150);

  double sumRaw = 0.0;
  for (uint8_t i = 0; i < CAL_PASSES; i++) {
    AdcMeasureResult r = measureBackupAdc();
    sumRaw += r.rawC_pF;
  }
  double avgRaw = sumRaw / CAL_PASSES;

  // ปรับ Offset ให้กล่องเปล่าอ่านได้เท่ากับค่าอ้างอิง 8.30 pF พอดี
  cal.c_offset_pf = avgRaw - (REF_C_EMPTY_PF / cal.c_gain);
  saveCalibration();
  Serial.printf("[BOXZERO] สำเร็จ! Raw = %.2f pF -> ตั้ง Offset = %.2f pF (กล่องเปล่า = 8.30 pF / 4.20 %%)\n\n",
                avgRaw, cal.c_offset_pf);
}

void commandZero() {
  Serial.println(F("\n[ZERO] ถอดกล่อง/คาปาออกให้ว่าง แล้วพิมพ์ GO กด Enter:"));
  readLine();
  delay(150);

  double sumRaw = 0.0;
  for (uint8_t i = 0; i < CAL_PASSES; i++) {
    AdcMeasureResult r = measureBackupAdc();
    sumRaw += r.rawC_pF;
  }
  cal.c_offset_pf = sumRaw / CAL_PASSES;
  saveCalibration();
  Serial.printf("[ZERO] บันทึกค่าฐาน c_offset = %.2f pF สำเร็จ!\n\n", cal.c_offset_pf);
}

void commandShow() {
  AdcMeasureResult r = measureBackupAdc();
  Serial.println(F("\n=== TGR-31 BACKUP ADC (METHOD 3) STATUS ==="));
  Serial.printf("Charge Time : %.1f us | R1 = %.2f MOhm\n", FIXED_CHARGE_US, R1_MEGAOHMS);
  Serial.printf("Offset/Gain : %.2f pF | %.4f\n", cal.c_offset_pf, cal.c_gain);
  Serial.printf("Live        : Vc = %.1f mV (std %.1f mV) | RawC = %.2f pF | C = %.2f pF | Moisture = %.2f %%\n",
                r.vc_mV, r.stdDev_mV, r.rawC_pF, r.capacitance_pF, r.moisture_pct);
  Serial.println(F("===========================================\n"));
}

void processSerialCommands() {
  static String rxBuf;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (rxBuf.length() == 0) continue;
      Serial.println();
      String cmd = rxBuf;
      rxBuf = "";
      cmd.trim();
      cmd.toUpperCase();

      if (cmd == "MOIST") {
        cal.output_mode = OUT_MODE_MOIST;
        saveCalibration();
        Serial.println(F("[MODE] MOIST: Moisture Level = XX.XX %"));
      } else if (cmd == "CAP") {
        cal.output_mode = OUT_MODE_CAP;
        saveCalibration();
        Serial.println(F("[MODE] CAP: Capacitance = XX.XX pF"));
      } else if (cmd == "BOTH") {
        cal.output_mode = OUT_MODE_BOTH;
        saveCalibration();
        Serial.println(F("[MODE] BOTH: Vc + C + Moisture"));
      } else if (cmd == "BOXZERO" || cmd == "TARE") {
        commandBoxZero();
      } else if (cmd == "ZERO") {
        commandZero();
      } else if (cmd == "SHOW") {
        commandShow();
      } else if (cmd == "RAW") {
        rawDebugMode = !rawDebugMode;
        Serial.printf("[RAW] %s\n", rawDebugMode ? "ON" : "OFF");
      } else if (cmd == "RESETCAL") {
        resetCalibration();
        Serial.println(F("[RESETCAL] คืนค่าเริ่มต้นเรียบร้อยแล้ว"));
      }
      continue;
    }

    if (c == '\b' || c == 127) {
      if (rxBuf.length() > 0) {
        rxBuf.remove(rxBuf.length() - 1);
        Serial.print(F("\b \b"));
      }
      continue;
    }

    if (rxBuf.length() < 32 && c >= 32 && c <= 126) {
      rxBuf += c;
      Serial.print(c);
    }
  }
}

// ------------------------- 7. Competition Output & Button ---------------
void performMeasurement() {
  AdcMeasureResult r = measureBackupAdc();

  uint32_t ledStart = millis();
  setLed(true);

  Serial.println(TEAM_ID);
  if (cal.output_mode == OUT_MODE_MOIST) {
    Serial.print(F("Moisture Level = "));
    Serial.print(r.moisture_pct, 2);
    Serial.println(F(" %"));
  } else if (cal.output_mode == OUT_MODE_BOTH) {
    Serial.print(F("Vc = "));
    Serial.print(r.vc_mV, 1);
    Serial.print(F(" mV | C = "));
    Serial.print(r.capacitance_pF, 2);
    Serial.print(F(" pF | Moisture Level = "));
    Serial.print(r.moisture_pct, 2);
    Serial.println(F(" %"));
  } else {
    Serial.print(F("Capacitance = "));
    Serial.print(r.capacitance_pF, 2);
    Serial.println(F(" pF"));
  }
  Serial.println();

  if (rawDebugMode) {
    Serial.printf("[RAW] Vc=%.1f mV (std=%.1f mV), RawC=%.2f pF, C=%.2f pF, M=%.2f %%\n",
                  r.vc_mV, r.stdDev_mV, r.rawC_pF, r.capacitance_pF, r.moisture_pct);
  }

  Serial.flush();

  uint32_t elapsed = millis() - ledStart;
  if (elapsed < LED_ON_MS) delay(LED_ON_MS - elapsed);
  setLed(false);
}

enum ButtonState {
  WAIT_RELEASE_AT_BOOT,
  IDLE_ARMED,
  DEBOUNCE_PRESS,
  WAIT_RELEASE_AFTER_MEASURE
};

ButtonState buttonState = WAIT_RELEASE_AT_BOOT;
uint32_t buttonStateSince = 0;

void handleButton() {
  bool pressed = (digitalRead(PIN_BUTTON) == LOW);
  uint32_t now = millis();

  switch (buttonState) {
    case WAIT_RELEASE_AT_BOOT:
      if (!pressed) {
        if (now - buttonStateSince >= DEBOUNCE_RELEASE_MS) buttonState = IDLE_ARMED;
      } else {
        buttonStateSince = now;
      }
      break;

    case IDLE_ARMED:
      if (pressed) {
        buttonState = DEBOUNCE_PRESS;
        buttonStateSince = now;
      }
      break;

    case DEBOUNCE_PRESS:
      if (!pressed) {
        buttonState = IDLE_ARMED;
      } else if (now - buttonStateSince >= DEBOUNCE_PRESS_MS) {
        performMeasurement();
        buttonState = WAIT_RELEASE_AFTER_MEASURE;
        buttonStateSince = millis();
      }
      break;

    case WAIT_RELEASE_AFTER_MEASURE:
      if (!pressed) {
        if (now - buttonStateSince >= DEBOUNCE_RELEASE_MS) buttonState = IDLE_ARMED;
      } else {
        buttonStateSince = now;
      }
      break;
  }
}

// ------------------------- 8. Setup & Loop ------------------------------
void setup() {
  setCpuFrequencyMhz(240);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_ADC, ADC_11db);

  pinMode(PIN_CHARGE, OUTPUT);
  digitalWrite(PIN_CHARGE, LOW);

  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  setLed(false);

  Serial.begin(SERIAL_BAUD);
  Serial.setTimeout(50);
  delay(100);

  loadCalibration();

  buttonState = WAIT_RELEASE_AT_BOOT;
  buttonStateSince = millis();

  Serial.println();
  Serial.println(F("TGR-31 BACKUP ADC Meter Ready (Method 3: Fixed Charging Time 30us + ADC GPIO34)"));
  Serial.println(F("Commands: MOIST, CAP, BOTH, BOXZERO, ZERO, SHOW, RAW, RESETCAL"));
}

void loop() {
  handleButton();
  processSerialCommands();
  delay(2);
}
