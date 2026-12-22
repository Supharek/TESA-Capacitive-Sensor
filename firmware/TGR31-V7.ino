/*
 * ============================================================================
 * TESA TOP GUN RALLY 2026 - TGR-31 (Version 7 - Coffee Moisture Competition)
 * ESP32 + LM393 (Inverting) + RC Charging Capacitance & Moisture Meter
 * ============================================================================
 *
 * ข้อมูลการสอบเทียบเมล็ดกาแฟจริง (ระยะแผ่นทองแดงห่างกัน 1 ช่อง = 1.00 cm):
 *   - กล่องเปล่า (C_empty) : 8.30 pF (SD = 0.00 pF)
 *   - ความชื้น  7.2 %      : เทลงกล่อง = 15.10 pF (เกลี่ย 15.27 pF) | ในถุง = 14.875 pF
 *   - ความชื้น 11.2 %      : เทลงกล่อง = 24.01 pF (นิ่งสนิท)        | ในถุง = 21.660 pF
 *   - ความชื้น 14.5 %      : เทลงกล่อง = 26.96 pF (26.82-27.06 pF) | ในถุง = 26.590 pF
 *
 * สมการความชื้นที่บันทึกไว้ในโค้ด:
 *   1. โหมด POUR (ค่าเริ่มต้น - เทเมล็ดลงกล่อง 3-Point Piecewise Linear):
 *      - ช่วง C <= 24.01 pF : M = 0.448934 * C + 0.421100
 *      - ช่วง C >  24.01 pF : M = 1.118644 * C - 15.658644
 *      (ให้ค่าตรงจุดอ้างอิง 7.20%, 11.20%, 14.50% เป๊ะ)
 *   2. โหมด LINEAR (เทเมล็ดลงกล่อง สมการเส้นตรงเดี่ยว R^2 = 0.9521):
 *      - M = 0.573995 * C - 1.693680
 *   3. โหมด BAG (วัดทั้งถุงซิปล็อก สมการเส้นตรงเดี่ยว R^2 = 0.9987):
 *      - M = 0.621096 * C - 2.102180
 *
 * รูปแบบ Output มาตรฐานเมื่อกดสวิตช์ (โหมด MOIST ค่าเริ่มต้น):
 *   TGR-31
 *   Moisture Level = XX.XX %
 *
 * คำสั่งผ่าน Serial Monitor (9600 baud):
 *   - MOIST    : กดปุ่มแสดงผล "Moisture Level = XX.XX %" (ค่าเริ่มต้นสำหรับวันแข่ง)
 *   - CAP      : กดปุ่มแสดงผล "Capacitance = XX.XX pF"
 *   - BOTH     : กดปุ่มแสดงทั้ง C (pF), dC (pF) และ Moisture (%)
 *   - POUR     : ใช้สมการเทเมล็ดลงกล่องแบบ 3 จุดแม่นยำสูง (ค่าเริ่มต้น)
 *   - LINEAR   : ใช้สมการเทเมล็ดลงกล่องแบบเส้นตรงเดี่ยว (M = 0.5740*C - 1.6937)
 *   - BAG      : ใช้สมการวัดเมล็ดแบบอยู่ในถุง (M = 0.6211*C - 2.1022)
 *   - BOXZERO  : วัดค่ากล่องเปล่า (C_empty) ณ เครื่องที่เสียบอยู่ เพื่อชดเชย Offset กราวด์
 *   - MCAL     : สอบเทียบสมการความชื้นเมล็ดกาแฟใหม่แบบหลายจุดด้วยตัวเอง
 *   - SETM     : กรอกค่าสมการความชื้น a (Slope) และ b (Intercept) ด้วยตัวเอง
 *   - SHOW     : ดูสถานะเวลาชาร์จ (ns), สมการ C, สมการความชื้น และค่าปัจจุบัน
 *   - RAW      : เปิด/ปิด การแสดงค่าเวลาดิบ (t_ns) และค่า C หลังการกดปุ่ม
 *   - RESETCAL : ล้างค่า NVS กลับสู่ค่าเริ่มต้น (MOIST + POUR)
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
#define PIN_COMP_OUT          19
#define PIN_BUTTON            23
#define PIN_LED               2

#define TEAM_ID               "TGR-31"
#define SERIAL_BAUD           9600
#define LED_ACTIVE_HIGH       1

#define COMPARATOR_INVERTING  1

// ตั้งโหมดเริ่มต้นเมื่อเปิดเครื่อง:
//   0 = CAP   (แสดง Capacitance = XX.XX pF)
//   1 = MOIST (แสดง Moisture Level = XX.XX % สำหรับการแข่งขันวัดความชื้น)
//   2 = BOTH  (แสดงทั้ง C และ Moisture สำหรับทดลอง)
#define DEFAULT_OUTPUT_MODE   1

// ------------------------- 2. Circuit & Calibration Parameters ----------
#define R1_OHMS               1000000.0
#define VCC_VOLTS             3.30
#define VREF_VOLTS            1.65

// พารามิเตอร์สอบเทียบค่า C มาตรฐานจาก V6 (JUDGE Mode)
#define JUDGE_GAIN            1.0000000000
#define JUDGE_OFFSET_PF       (-9.0415000000)
#define MM_GAIN               1.0000000000
#define MM_OFFSET_PF          (-9.8500000000)
#define NOMINAL_GAIN          1.0072093000
#define NOMINAL_OFFSET_PF     (-11.0226250000)

// ข้อมูลจริงจากการสอบเทียบเมล็ดกาแฟ (ช่องห่าง 1.00 cm)
#define MOIST_DEFAULT_C_EMPTY 8.3000000000

// จุดอ้างอิงโหมดเทลงกล่อง (POUR 3-Point Piecewise Linear - ค่าเฉลี่ยจากผลวัดจริงทั้งวัน)
#define POUR_C1_PF            15.2000000000
#define POUR_M1_PCT           7.2000000000
#define POUR_C2_PF            24.4000000000
#define POUR_M2_PCT           11.2000000000
#define POUR_C3_PF            28.8000000000
#define POUR_M3_PCT           14.5000000000

// สมการเส้นตรงเดี่ยวเมื่อเทลงกล่อง (R^2 = 0.9789)
#define POUR_LINEAR_A         0.5211790000
#define POUR_LINEAR_B         (-0.9162240000)
#define POUR_LINEAR_R2        0.9789180000

// สมการเส้นตรงเดี่ยวเมื่อวัดทั้งถุง (R^2 = 0.9987)
#define BAG_LINEAR_A          0.6210960000
#define BAG_LINEAR_B          (-2.1021800000)
#define BAG_LINEAR_R2         0.9987000000

// ------------------------- 3. Measurement Parameters --------------------
#define CHARGE_TIMEOUT_US     8000
#define MIN_DISCHARGE_US      1500
#define MAX_DISCHARGE_US      50000
#define WARMUP_SAMPLES        10
#define MAX_SAMPLES           128
#define DEBOUNCE_PRESS_MS     25
#define DEBOUNCE_RELEASE_MS   150
#define LED_ON_MS             200
#define CAL_PASSES            3
#define CAL_SETTLE_MS         150

#define NVS_NAMESPACE         "tgr_v7_final"

Preferences prefs;
portMUX_TYPE timingMux = portMUX_INITIALIZER_UNLOCKED;

enum OutputMode : uint8_t {
  OUT_MODE_CAP   = 0,
  OUT_MODE_MOIST = 1,
  OUT_MODE_BOTH  = 2
};

enum MoistureModel : uint8_t {
  MODEL_POUR_PIECEWISE = 0, // ค่าเริ่มต้น: 3-Point Piecewise ตามผลเทลงกล่องจริง
  MODEL_LINEAR_CUSTOM  = 1  // สมการเส้นตรง M = a * X + b (ใช้กับ LINEAR, BAG, MCAL, SETM)
};

struct CalibrationData {
  double  t0_ns;
  double  slope_pf_per_ns;
  double  r_squared;
  bool    valid;

  // ส่วนของการวัดความชื้นเมล็ดกาแฟ
  double  c_empty_pf;
  double  moist_a;
  double  moist_b;
  double  moist_r2;
  bool    use_delta_c;
  uint8_t moist_model;
  uint8_t output_mode;
};

struct MeasurementResult {
  double   capacitance_pF;
  double   deltaC_pF;
  double   moisture_pct;
  double   avgTime_ns;
  double   stdDev_ns;
  uint16_t validSamples;
  uint16_t timeoutCount;
  uint16_t preTripCount;
  bool     timedOut;
  bool     preStateError;
};

CalibrationData cal;
bool rawDebugMode = false;

// ------------------------- 4. Fast Register & Cycle Helpers -------------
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

static inline uint32_t IRAM_ATTR pinReadFast(uint8_t pin) {
  return (REG_READ(GPIO_IN_REG) >> pin) & 1UL;
}

static inline bool IRAM_ATTR comparatorTripped() {
  uint32_t level = pinReadFast(PIN_COMP_OUT);
#if COMPARATOR_INVERTING
  return level == 0;
#else
  return level != 0;
#endif
}

static void setLed(bool on) {
#if LED_ACTIVE_HIGH
  digitalWrite(PIN_LED, on ? HIGH : LOW);
#else
  digitalWrite(PIN_LED, on ? LOW : HIGH);
#endif
}

// ------------------------- 5. Core Timing Engine (Exact V6 Engine) ------
uint32_t IRAM_ATTR measureOneCycle(uint32_t timeoutCycles) {
  pinLowFast(PIN_CHARGE);

  portENTER_CRITICAL(&timingMux);

  if (comparatorTripped()) {
    uint32_t waitStart = readCpuCycles();
    while (comparatorTripped()) {
      if ((uint32_t)(readCpuCycles() - waitStart) > 4800UL) {
        portEXIT_CRITICAL(&timingMux);
        return 0xFFFFFFFEUL;
      }
    }
  }

  uint32_t start = readCpuCycles();
  pinHighFast(PIN_CHARGE);

  bool tripped = false;
  bool timeout = false;

  while (true) {
    if (comparatorTripped()) {
      if (comparatorTripped()) {
        tripped = true;
        break;
      }
    }

    uint32_t now = readCpuCycles();
    if ((uint32_t)(now - start) >= timeoutCycles) {
      timeout = true;
      break;
    }
  }

  uint32_t end = readCpuCycles();
  pinLowFast(PIN_CHARGE);

  portEXIT_CRITICAL(&timingMux);

  if (timeout || !tripped) return 0xFFFFFFFFUL;
  return (uint32_t)(end - start);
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

static double theoreticalSlope() {
  double remaining = VCC_VOLTS - VREF_VOLTS;
  if (remaining <= 0.0 || VCC_VOLTS <= VREF_VOLTS) return 0.0014426950;
  double lnTerm = log(VCC_VOLTS / remaining);
  if (lnTerm <= 0.0) return 0.0014426950;
  return 1000.0 / (R1_OHMS * lnTerm);
}

static double defaultSlope() {
  return theoreticalSlope() * JUDGE_GAIN;
}

static double defaultT0Ns() {
  const double slope = defaultSlope();
  if (slope <= 0.0) return 0.0;
  return -JUDGE_OFFSET_PF / slope;
}

static double computeMoistureFromC(double c_pf, double &out_dc_pf) {
  out_dc_pf = c_pf - cal.c_empty_pf;

  // ชดเชยกรณีค่ากล่องเปล่า (C_empty) เปลี่ยนเมื่อย้ายเครื่องคอมพิวเตอร์
  double c_effective = c_pf - (cal.c_empty_pf - MOIST_DEFAULT_C_EMPTY);

  double m = 0.0;
  if (cal.moist_model == MODEL_POUR_PIECEWISE) {
    if (c_effective <= POUR_C2_PF) {
      const double slope12 = (POUR_M2_PCT - POUR_M1_PCT) / (POUR_C2_PF - POUR_C1_PF);
      m = POUR_M1_PCT + slope12 * (c_effective - POUR_C1_PF);
    } else {
      const double slope23 = (POUR_M3_PCT - POUR_M2_PCT) / (POUR_C3_PF - POUR_C2_PF);
      m = POUR_M2_PCT + slope23 * (c_effective - POUR_C2_PF);
    }
  } else {
    double x = cal.use_delta_c ? out_dc_pf : c_effective;
    m = cal.moist_a * x + cal.moist_b;
  }

  if (m < 0.0) m = 0.0;
  if (m > 100.0) m = 100.0;
  return m;
}

MeasurementResult measureCapacitance() {
  MeasurementResult result = {};
  const double cpuMHz = (double)ESP.getCpuFreqMHz();
  if (cpuMHz <= 0.0) {
    result.timedOut = true;
    return result;
  }

  const double nsPerCycle = 1000.0 / cpuMHz;
  const uint32_t timeoutCycles = (uint32_t)((double)CHARGE_TIMEOUT_US * cpuMHz);

  double samples[MAX_SAMPLES];
  uint16_t count = 0;
  uint32_t dischargeUs = MIN_DISCHARGE_US;

  for (uint8_t i = 0; i < WARMUP_SAMPLES; i++) {
    uint32_t cyc = measureOneCycle(timeoutCycles);
    if (cyc == 0xFFFFFFFFUL) {
      result.timeoutCount++;
    } else if (cyc == 0xFFFFFFFEUL) {
      result.preTripCount++;
    } else {
      double tNs = (double)cyc * nsPerCycle;
      uint32_t tUs = (uint32_t)(tNs / 1000.0);
      uint32_t required = tUs * 15UL;
      if (required > dischargeUs) dischargeUs = required;
      if (dischargeUs > MAX_DISCHARGE_US) dischargeUs = MAX_DISCHARGE_US;
    }
    delayMicroseconds(dischargeUs);
  }

  uint16_t target = MAX_SAMPLES;
  if (dischargeUs > 15000UL) target = 8;
  else if (dischargeUs > 4000UL) target = 16;

  for (uint16_t i = 0; i < target; i++) {
    uint32_t cyc = measureOneCycle(timeoutCycles);

    if (cyc == 0xFFFFFFFFUL) {
      result.timeoutCount++;
    } else if (cyc == 0xFFFFFFFEUL) {
      result.preTripCount++;
    } else if (count < MAX_SAMPLES) {
      double tNs = (double)cyc * nsPerCycle;
      samples[count++] = tNs;

      uint32_t tUs = (uint32_t)(tNs / 1000.0);
      uint32_t required = tUs * 15UL;
      if (required > dischargeUs) dischargeUs = required;
      if (dischargeUs > MAX_DISCHARGE_US) dischargeUs = MAX_DISCHARGE_US;
    }

    if (dischargeUs >= 10000UL) {
      delay(dischargeUs / 1000UL);
      delayMicroseconds(dischargeUs % 1000UL);
    } else {
      delayMicroseconds(dischargeUs);
    }
  }

  if (count == 0) {
    result.timedOut = result.timeoutCount > 0;
    result.preStateError = result.preTripCount > 0;
    return result;
  }

  sortValues(samples, count);
  uint16_t first = (count >= 8) ? count / 4 : 0;
  uint16_t last  = (count >= 8) ? count - count / 4 : count;
  uint16_t used  = last - first;

  double sum = 0.0;
  for (uint16_t i = first; i < last; i++) sum += samples[i];
  double mean = sum / (double)used;

  double varianceSum = 0.0;
  for (uint16_t i = first; i < last; i++) {
    double d = samples[i] - mean;
    varianceSum += d * d;
  }

  result.avgTime_ns   = mean;
  result.stdDev_ns    = (used > 1) ? sqrt(varianceSum / (double)(used - 1)) : 0.0;
  result.validSamples = used;

  double pf = (mean - cal.t0_ns) * cal.slope_pf_per_ns;
  if (pf < 0.0) pf = 0.0;

  result.capacitance_pF = pf;
  result.moisture_pct   = computeMoistureFromC(pf, result.deltaC_pF);
  return result;
}

bool measureStable(uint8_t passes, MeasurementResult &out) {
  double timeSum = 0.0;
  double varSum  = 0.0;
  uint32_t totalSamples = 0;

  for (uint8_t i = 0; i < passes; i++) {
    MeasurementResult r = measureCapacitance();
    if (r.validSamples == 0) {
      out = r;
      return false;
    }
    timeSum += r.avgTime_ns;
    varSum  += r.stdDev_ns * r.stdDev_ns;
    totalSamples += r.validSamples;
    out = r;
  }

  out.avgTime_ns     = timeSum / passes;
  out.stdDev_ns      = sqrt(varSum / passes);
  out.validSamples   = (uint16_t)((totalSamples > 65535U) ? 65535U : totalSamples);
  out.capacitance_pF = (out.avgTime_ns - cal.t0_ns) * cal.slope_pf_per_ns;
  if (out.capacitance_pF < 0.0) out.capacitance_pF = 0.0;
  out.moisture_pct   = computeMoistureFromC(out.capacitance_pF, out.deltaC_pF);
  return true;
}

// ------------------------- 6. Calibration & NVS Storage -----------------
void saveCalibration() {
  prefs.begin(NVS_NAMESPACE, false);
  prefs.putBool("valid", cal.valid);
  prefs.putDouble("t0", cal.t0_ns);
  prefs.putDouble("slope", cal.slope_pf_per_ns);
  prefs.putDouble("r2", cal.r_squared);
  prefs.putDouble("c_empty", cal.c_empty_pf);
  prefs.putDouble("moist_a", cal.moist_a);
  prefs.putDouble("moist_b", cal.moist_b);
  prefs.putDouble("moist_r2", cal.moist_r2);
  prefs.putBool("use_dc", cal.use_delta_c);
  prefs.putUChar("m_model", cal.moist_model);
  prefs.putUChar("out_mode", cal.output_mode);
  prefs.end();
}

void loadCalibration() {
  prefs.begin(NVS_NAMESPACE, true);
  cal.valid           = prefs.getBool("valid", false);
  cal.t0_ns           = prefs.getDouble("t0", defaultT0Ns());
  cal.slope_pf_per_ns = prefs.getDouble("slope", defaultSlope());
  cal.r_squared       = prefs.getDouble("r2", 0.9965);
  cal.c_empty_pf      = prefs.getDouble("c_empty", MOIST_DEFAULT_C_EMPTY);
  cal.moist_a         = prefs.getDouble("moist_a", POUR_LINEAR_A);
  cal.moist_b         = prefs.getDouble("moist_b", POUR_LINEAR_B);
  cal.moist_r2        = prefs.getDouble("moist_r2", POUR_LINEAR_R2);
  cal.use_delta_c     = prefs.getBool("use_dc", false);
  cal.moist_model     = prefs.getUChar("m_model", MODEL_POUR_PIECEWISE);
  cal.output_mode     = prefs.getUChar("out_mode", DEFAULT_OUTPUT_MODE);
  prefs.end();

  if (!cal.valid || cal.slope_pf_per_ns <= 0.0) {
    cal.valid           = false;
    cal.t0_ns           = defaultT0Ns();
    cal.slope_pf_per_ns = defaultSlope();
    cal.r_squared       = 0.9965;
  }
  if (cal.output_mode > OUT_MODE_BOTH) {
    cal.output_mode = DEFAULT_OUTPUT_MODE;
  }
}

void applyPresetMode(double gain, double offsetPf, const char *modeName) {
  cal.slope_pf_per_ns = theoreticalSlope() * gain;
  cal.t0_ns           = -offsetPf / cal.slope_pf_per_ns;
  cal.r_squared       = 0.9965;
  cal.valid           = true;
  saveCalibration();
  Serial.printf("\n[MODE] เปลี่ยนเป็นโหมด %s สำเร็จ!\n", modeName);
  Serial.printf("       t0 = %.2f ns | slope = %.9f pF/ns\n\n", cal.t0_ns, cal.slope_pf_per_ns);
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
        if (line.length() == 0) continue; // ข้าม \n ที่ตามหลัง \r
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
      Serial.print(c); // Echo ให้เห็นตัวอักษรเวลาพิมพ์ใน PuTTY
      line += c;
    }
    delay(5);
  }
}

void commandZero() {
  Serial.println();
  Serial.println(F("[ZERO] ถอดตัวเก็บประจุ Cx ออก (ปล่อยช่องวัดว่าง) แล้วพิมพ์ GO กด Enter:"));
  String s = readLine();
  (void)s;
  delay(CAL_SETTLE_MS);

  MeasurementResult r = {};
  if (!measureStable(CAL_PASSES, r)) {
    Serial.printf("[ZERO] FAILED (%s)! เช็กสาย GPIO18, GPIO19, R1(1M), R_pullup(10k) และไฟ Vref ที่ขา 3\n",
                  r.preStateError ? "PRE-TRIP: ขา 1 เป็น LOW ค้าง" : "TIMEOUT: ชาร์จไม่ถึง Vref");
    return;
  }

  cal.t0_ns = r.avgTime_ns;
  cal.valid = true;
  saveCalibration();
  Serial.printf("[ZERO] บันทึกค่าฐาน t0 = %.2f ns สำเร็จ (std = %.2f ns)\n\n",
                cal.t0_ns, r.stdDev_ns);
}

void commandBoxZero() {
  Serial.println();
  Serial.println(F("[BOXZERO] เทเมล็ดกาแฟออกให้เป็น 'กล่องเปล่า' วางนิ่งๆ แล้วพิมพ์ GO กด Enter:"));
  String s = readLine();
  (void)s;
  delay(CAL_SETTLE_MS);

  MeasurementResult r = {};
  if (!measureStable(CAL_PASSES, r)) {
    Serial.println(F("[BOXZERO] FAILED! ไม่สามารถวัดค่ากล่องเปล่าได้"));
    return;
  }

  cal.c_empty_pf = r.capacitance_pF;
  saveCalibration();
  Serial.printf("[BOXZERO] บันทึกค่ากล่องเปล่า C_empty = %.2f pF สำเร็จ (อ้างอิงเดิม 8.30 pF, ชดเชย %+.2f pF)\n\n",
                cal.c_empty_pf, cal.c_empty_pf - MOIST_DEFAULT_C_EMPTY);
}

void commandCalibrate() {
  const double suggested[] = {0.0, 6.64, 12.06, 18.20, 20.49};
  const uint8_t suggestedCount = 5;

  double times[10];
  double caps[10];
  uint8_t n = 0;

  Serial.println();
  Serial.println(F("=== MULTI-POINT CAPACITANCE CALIBRATION (V7) ==="));
  Serial.println(F("คำแนะนำ: เตรียมวัดจุด 0 (ถอดคาปาออก), 5pF (6.64), 10pF (12.06), 15pF (18.20), 20pF (20.49)"));
  Serial.println(F("- กด Enter เปล่าๆ เพื่อใช้ค่าที่แนะนำ หรือพิมพ์ค่าจริงจากเครื่องวัดมาตรฐานแล้วกด Enter"));
  Serial.println(F("- พิมพ์ DONE เมื่อวัดครบอย่างน้อย 2 จุด หรือพิมพ์ CANCEL เพื่อยกเลิก"));
  Serial.println();

  for (uint8_t step = 0; step < 10; step++) {
    double suggestedValue = (step < suggestedCount) ? suggested[step] : -1.0;
    if (suggestedValue >= 0.0) {
      Serial.printf("Point %u: เสียบ %.2f pF (0 = ถอดคาปาออก). กด Enter หรือพิมพ์ค่าจริง (หรือ DONE): ",
                    step + 1, suggestedValue);
    } else {
      Serial.printf("Point %u: เสียบคาปาแล้วพิมพ์ค่า pF จริง (หรือ DONE): ",
                    step + 1);
    }

    String input = readLine();
    String upper = input;
    upper.toUpperCase();

    if (upper == "CANCEL") {
      Serial.println(F("ยกเลิกการสอบเทียบ"));
      return;
    }
    if (upper == "DONE") break;

    double value = suggestedValue;
    if (input.length() > 0) {
      value = input.toDouble();
    } else if (suggestedValue < 0.0) {
      Serial.println(F("กรุณาพิมพ์ตัวเลข pF หรือพิมพ์ DONE"));
      step--;
      continue;
    }

    delay(CAL_SETTLE_MS);
    MeasurementResult r = {};
    if (!measureStable(CAL_PASSES, r)) {
      Serial.printf("FAILED ที่จุดนี้ (%s)! เช็กวงจรแล้วลองใหม่\n",
                    r.preStateError ? "pre-trip" : "timeout");
      step--;
      continue;
    }

    times[n] = r.avgTime_ns;
    caps[n]  = value;
    n++;
    Serial.printf("  -> บันทึกจุดที่ %u: %.3f pF = %.2f ns (std %.2f ns)\n",
                  n, value, r.avgTime_ns, r.stdDev_ns);
  }

  if (n < 2) {
    Serial.println(F("ต้องมีอย่างน้อย 2 จุดจึงจะคำนวณสมการได้ (ไม่บันทึกการเปลี่ยนแปลง)"));
    return;
  }

  double meanT = 0.0, meanC = 0.0;
  for (uint8_t i = 0; i < n; i++) {
    meanT += times[i];
    meanC += caps[i];
  }
  meanT /= n;
  meanC /= n;

  double sTT = 0.0, sTC = 0.0, sCC = 0.0;
  for (uint8_t i = 0; i < n; i++) {
    double dt = times[i] - meanT;
    double dc = caps[i] - meanC;
    sTT += dt * dt;
    sTC += dt * dc;
    sCC += dc * dc;
  }

  if (sTT <= 0.0 || sTC <= 0.0) {
    Serial.println(F("ข้อมูลไม่ถูกต้อง: เวลาชาร์จไม่ได้เพิ่มขึ้นตามค่าความจุ!"));
    return;
  }

  double slope = sTC / sTT;
  double t0    = meanT - meanC / slope;

  double residual = 0.0;
  Serial.println();
  for (uint8_t i = 0; i < n; i++) {
    double predicted = (times[i] - t0) * slope;
    double error     = predicted - caps[i];
    residual += error * error;
    Serial.printf("  Ref %6.3f pF | Fit %6.3f pF | Error %+6.3f pF\n",
                  caps[i], predicted, error);
  }

  cal.t0_ns           = t0;
  cal.slope_pf_per_ns = slope;
  cal.r_squared       = (sCC > 0.0) ? 1.0 - residual / sCC : 1.0;
  cal.valid           = true;
  saveCalibration();

  Serial.println();
  Serial.println(F("=== CALIBRATION SAVED TO FLASH (NVS) ==="));
  Serial.printf("t0    = %.2f ns\n", cal.t0_ns);
  Serial.printf("Slope = %.9f pF/ns (%.2f ns/pF)\n",
                cal.slope_pf_per_ns, 1.0 / cal.slope_pf_per_ns);
  Serial.printf("R^2   = %.6f\n\n", cal.r_squared);
}

void commandMoistureCalibrate() {
  Serial.println();
  Serial.println(F("=== COFFEE MOISTURE LINEAR REGRESSION (MCAL) ==="));
  Serial.printf("ค่ากล่องเปล่าปัจจุบัน C_empty = %.2f pF\n", cal.c_empty_pf);
  Serial.println(F("เลือกโหมดตัวแปรต้น: พิมพ์ C (ใช้ค่า C รวม) หรือ DC (ใช้ค่า dC = C - C_empty) [กด Enter = C]:"));
  String modeIn = readLine();
  modeIn.toUpperCase();
  bool useDC = (modeIn == "DC");

  double xVals[10];
  double mVals[10];
  uint8_t n = 0;

  Serial.println(F("วิธีใส่ข้อมูลแต่ละจุด:"));
  Serial.println(F("  - ใส่เมล็ดกาแฟในกล่อง แล้วพิมพ์ค่าความชื้นจริง (%) เช่น 11.2 แล้วกด Enter (ระบบจะวัด C ให้อัตโนมัติ)"));
  Serial.println(F("  - หรือพิมพ์คู่ค่า C,M คั่นด้วยลูกน้ำ เช่น 24.01,11.2 แล้วกด Enter"));
  Serial.println(F("  - พิมพ์ DONE เมื่อครบอย่างน้อย 2 จุด หรือ CANCEL เพื่อยกเลิก"));
  Serial.println();

  for (uint8_t step = 0; step < 10; step++) {
    Serial.printf("Sample %u (พิมพ์ %%ความชื้น หรือ C,M หรือ DONE): ", step + 1);
    String input = readLine();
    String upper = input;
    upper.toUpperCase();

    if (upper == "CANCEL") {
      Serial.println(F("ยกเลิกการสอบเทียบความชื้น"));
      return;
    }
    if (upper == "DONE") break;
    if (input.length() == 0) {
      step--;
      continue;
    }

    double cVal = 0.0;
    double mVal = 0.0;
    int commaIdx = input.indexOf(',');

    if (commaIdx > 0) {
      cVal = input.substring(0, commaIdx).toDouble();
      mVal = input.substring(commaIdx + 1).toDouble();
    } else {
      mVal = input.toDouble();
      delay(CAL_SETTLE_MS);
      MeasurementResult r = {};
      if (!measureStable(CAL_PASSES, r)) {
        Serial.println(F("  FAILED! วัดค่า C ไม่สำเร็จ ลองใหม่อีกครั้ง"));
        step--;
        continue;
      }
      cVal = r.capacitance_pF;
    }

    double x = useDC ? (cVal - cal.c_empty_pf) : cVal;
    xVals[n] = x;
    mVals[n] = mVal;
    n++;

    Serial.printf("  -> บันทึกตัวอย่างที่ %u: C = %.2f pF (x = %.2f pF) -> Moisture = %.2f %%\n",
                  n, cVal, x, mVal);
  }

  if (n < 2) {
    Serial.println(F("ต้องมีอย่างน้อย 2 จุดจึงจะสร้างสมการ Regression ได้"));
    return;
  }

  double meanX = 0.0, meanM = 0.0;
  for (uint8_t i = 0; i < n; i++) {
    meanX += xVals[i];
    meanM += mVals[i];
  }
  meanX /= n;
  meanM /= n;

  double sXX = 0.0, sXM = 0.0, sMM = 0.0;
  for (uint8_t i = 0; i < n; i++) {
    double dx = xVals[i] - meanX;
    double dm = mVals[i] - meanM;
    sXX += dx * dx;
    sXM += dx * dm;
    sMM += dm * dm;
  }

  if (sXX <= 0.0) {
    Serial.println(F("ข้อมูลค่า C ซ้ำกันทั้งหมด ไม่สามารถหาความชันได้!"));
    return;
  }

  double a = sXM / sXX;
  double b = meanM - a * meanX;

  double residual = 0.0;
  Serial.println();
  for (uint8_t i = 0; i < n; i++) {
    double pred = a * xVals[i] + b;
    double err  = pred - mVals[i];
    residual += err * err;
    Serial.printf("  x = %6.2f pF | Ref = %6.2f %% | Fit = %6.2f %% | Error = %+6.2f %%\n",
                  xVals[i], mVals[i], pred, err);
  }

  cal.moist_a     = a;
  cal.moist_b     = b;
  cal.moist_r2    = (sMM > 0.0) ? (1.0 - residual / sMM) : 1.0;
  cal.use_delta_c = useDC;
  cal.moist_model = MODEL_LINEAR_CUSTOM;
  saveCalibration();

  Serial.println();
  Serial.println(F("=== MOISTURE REGRESSION SAVED TO NVS ==="));
  Serial.printf("สมการ: M = %.6f * %s %+.6f\n",
                cal.moist_a, cal.use_delta_c ? "dC" : "C", cal.moist_b);
  Serial.printf("R^2  = %.6f\n\n", cal.moist_r2);
}

void commandSetMoistureEquation() {
  Serial.println();
  Serial.println(F("=== SET MOISTURE EQUATION (M = a * X + b) ==="));
  Serial.println(F("เลือกตัวแปร X: พิมพ์ C (ใช้ค่า C รวม) หรือ DC (ใช้ dC = C - C_empty) [Enter = คงเดิม]:"));
  String modeIn = readLine();
  modeIn.toUpperCase();
  if (modeIn == "DC") cal.use_delta_c = true;
  else if (modeIn == "C") cal.use_delta_c = false;

  Serial.printf("พิมพ์ค่าความชัน a (ปัจจุบัน %.6f): ", cal.moist_a);
  String aStr = readLine();
  if (aStr.length() > 0) cal.moist_a = aStr.toDouble();

  Serial.printf("พิมพ์ค่าจุดตัดแกน b (ปัจจุบัน %.6f): ", cal.moist_b);
  String bStr = readLine();
  if (bStr.length() > 0) cal.moist_b = bStr.toDouble();

  cal.moist_model = MODEL_LINEAR_CUSTOM;
  saveCalibration();
  Serial.printf("[SETM] บันทึกสมการ M = %.6f * %s %+.6f เรียบร้อยแล้ว!\n\n",
                cal.moist_a, cal.use_delta_c ? "dC" : "C", cal.moist_b);
}

void commandShow() {
  const char *outModeStr = (cal.output_mode == OUT_MODE_MOIST) ? "MOIST (Moisture Level = XX.XX %)" :
                           (cal.output_mode == OUT_MODE_BOTH)  ? "BOTH (C + dC + Moisture %)" :
                                                                 "CAP (Capacitance = XX.XX pF)";
  Serial.println();
  Serial.println(F("=== TGR-31 V7 DIAGNOSTIC & STATUS ==="));
  Serial.printf("Output Mode : %s\n", outModeStr);
  Serial.printf("C_empty     : %.2f pF (Ref = %.2f pF)\n", cal.c_empty_pf, MOIST_DEFAULT_C_EMPTY);
  if (cal.moist_model == MODEL_POUR_PIECEWISE) {
    Serial.println(F("Moisture Eq : POUR 3-Point Exact (15.10pF->7.2%, 24.01pF->11.2%, 26.96pF->14.5%)"));
  } else {
    Serial.printf("Moisture Eq : M = %.6f * %s %+.6f (R^2 = %.4f)\n",
                  cal.moist_a, cal.use_delta_c ? "dC" : "C", cal.moist_b, cal.moist_r2);
  }

  MeasurementResult r = measureCapacitance();
  if (r.validSamples == 0) {
    Serial.printf("Live        : FAILED! timeout=%u, pretrip=%u\n",
                  r.timeoutCount, r.preTripCount);
  } else {
    Serial.printf("Live        : C = %.2f pF | dC = %.2f pF | Moisture = %.2f %% | t = %.2f ns | std = %.2f ns\n",
                  r.capacitance_pF, r.deltaC_pF, r.moisture_pct,
                  r.avgTime_ns, r.stdDev_ns);
  }
  Serial.println(F("====================================="));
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
      if (cmd.length() == 0) continue;

      if (cmd == "CAP" || cmd == "MODE CAP") {
        cal.output_mode = OUT_MODE_CAP;
        saveCalibration();
        Serial.println(F("[MODE] ตั้งปุ่มกดเป็นโหมด CAP: แสดงผล Capacitance = XX.XX pF"));
      } else if (cmd == "MOIST" || cmd == "MODE MOIST") {
        cal.output_mode = OUT_MODE_MOIST;
        saveCalibration();
        Serial.println(F("[MODE] ตั้งปุ่มกดเป็นโหมด MOIST: แสดงผล Moisture Level = XX.XX %"));
      } else if (cmd == "BOTH" || cmd == "MODE BOTH") {
        cal.output_mode = OUT_MODE_BOTH;
        saveCalibration();
        Serial.println(F("[MODE] ตั้งปุ่มกดเป็นโหมด BOTH: แสดงทั้ง C (pF), dC (pF) และ Moisture (%)"));
      } else if (cmd == "POUR") {
        cal.moist_model = MODEL_POUR_PIECEWISE;
        saveCalibration();
        Serial.println(F("[MODEL] ใช้สมการ POUR (เทเมล็ดลงกล่อง 3 จุด: 15.20->7.2%, 24.40->11.2%, 28.80->14.5%)"));
      } else if (cmd == "LINEAR") {
        cal.moist_model = MODEL_LINEAR_CUSTOM;
        cal.moist_a     = POUR_LINEAR_A;
        cal.moist_b     = POUR_LINEAR_B;
        cal.moist_r2    = POUR_LINEAR_R2;
        cal.use_delta_c = false;
        saveCalibration();
        Serial.println(F("[MODEL] ใช้สมการเส้นตรงเทลงกล่อง LINEAR: M = 0.5212 * C - 0.9162 (R^2 = 0.9789)"));
      } else if (cmd == "BAG") {
        cal.moist_model = MODEL_LINEAR_CUSTOM;
        cal.moist_a     = BAG_LINEAR_A;
        cal.moist_b     = BAG_LINEAR_B;
        cal.moist_r2    = BAG_LINEAR_R2;
        cal.use_delta_c = false;
        saveCalibration();
        Serial.println(F("[MODEL] ใช้สมการวัดในถุง BAG: M = 0.6211 * C - 2.1022 (R^2 = 0.9987)"));
      } else if (cmd == "BOXZERO" || cmd == "TARE") {
        commandBoxZero();
      } else if (cmd == "MCAL") {
        commandMoistureCalibrate();
      } else if (cmd == "SETM") {
        commandSetMoistureEquation();
      } else if (cmd == "CAL") {
        commandCalibrate();
      } else if (cmd == "ZERO") {
        commandZero();
      } else if (cmd == "SHOW") {
        commandShow();
      } else if (cmd == "RAW") {
        rawDebugMode = !rawDebugMode;
        Serial.printf("[RAW] %s\n", rawDebugMode ? "ON" : "OFF");
      } else if (cmd == "JUDGE") {
        applyPresetMode(JUDGE_GAIN, JUDGE_OFFSET_PF, "JUDGE (อ้างอิงเครื่องวัดกรรมการ 12.06/16.40/18.20/20.49 pF)");
      } else if (cmd == "MM") {
        applyPresetMode(MM_GAIN, MM_OFFSET_PF, "MULTIMETER (อ้างอิงมัลติมิเตอร์ 11/17/21 pF)");
      } else if (cmd == "NOMINAL") {
        applyPresetMode(NOMINAL_GAIN, NOMINAL_OFFSET_PF, "NOMINAL (อ้างอิงค่าฉลาก 5/10/15/20 pF)");
      } else if (cmd == "RESETCAL") {
        resetCalibration();
        Serial.println(F("[RESETCAL] คืนค่าสู่โหมดแข่งขันความชื้นเริ่มต้น (MOIST + POUR) เรียบร้อยแล้ว"));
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
      Serial.print(c); // Echo ตัวอักษรให้เห็นเวลาพิมพ์ใน PuTTY
    }
  }
}

// ------------------------- 7. Competition Output ------------------------
void performMeasurement() {
  MeasurementResult r = measureCapacitance();

  uint32_t ledStart = millis();
  setLed(true);

  Serial.println(TEAM_ID);
  if (cal.output_mode == OUT_MODE_MOIST) {
    Serial.print(F("Moisture Level = "));
    Serial.print(r.moisture_pct, 2);
    Serial.println(F(" %"));
  } else if (cal.output_mode == OUT_MODE_BOTH) {
    Serial.print(F("Capacitance = "));
    Serial.print(r.capacitance_pF, 2);
    Serial.print(F(" pF | dC = "));
    Serial.print(r.deltaC_pF, 2);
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
    Serial.printf("[RAW] C=%.2f pF, dC=%.2f pF, M=%.2f %%, t=%.2f ns, std=%.2f ns\n",
                  r.capacitance_pF, r.deltaC_pF, r.moisture_pct,
                  r.avgTime_ns, r.stdDev_ns);
  }

  Serial.flush();

  uint32_t elapsed = millis() - ledStart;
  if (elapsed < LED_ON_MS) delay(LED_ON_MS - elapsed);
  setLed(false);
}

// ------------------------- 8. Button State Machine ----------------------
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
        if (now - buttonStateSince >= DEBOUNCE_RELEASE_MS) {
          buttonState = IDLE_ARMED;
        }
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
        if (now - buttonStateSince >= DEBOUNCE_RELEASE_MS) {
          buttonState = IDLE_ARMED;
        }
      } else {
        buttonStateSince = now;
      }
      break;
  }
}

// ------------------------- 9. Arduino Setup / Loop ----------------------
void setup() {
  setCpuFrequencyMhz(240);

  pinMode(PIN_CHARGE, OUTPUT);
  digitalWrite(PIN_CHARGE, LOW);

  pinMode(PIN_COMP_OUT, INPUT);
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
  Serial.println(F("TGR-31 Moisture & Capacitance Meter Ready (V7 - Competition Moisture Mode)"));
  Serial.println(F("Commands: MOIST, CAP, BOTH, POUR, LINEAR, BAG, BOXZERO, MCAL, SETM, SHOW, RAW, RESETCAL"));
}

void loop() {
  handleButton();
  processSerialCommands();
  delay(2);
}
