/*
 * TESA TOP GUN RALLY 2026 - TGR-31
 * ESP32 + LM393 + RC charging capacitance meter
 *
 * Hardware assumed:
 *   GPIO18 -> R1 1M -> Vc node
 *   Vc node -> LM393 Pin 2 (IN1-)
 *   Vc node -> Cx socket J1.1; J1.2 -> GND
 *   LM393 Pin 3 (IN1+) -> Vref from 10k trimpot, adjusted to ~1.65V
 *   LM393 Pin 1 (OUT1) -> GPIO19 and 10k pull-up to 3.3V
 *   LM393 Pin 8 -> 3.3V; Pin 4 -> GND
 *   Button GPIO23 -> GND; optional 0.1uF from GPIO23 to GND
 *   LED GPIO2
 *
 * CALIBRATION NOTE (V4):
 *   - The default uses a piecewise-linear correction based on the latest
 *     user test groups: 5, 10, 15 and 20 pF.
 *   - The four anchors are the mean displayed readings from V3, mapped
 *     to nominal standards. Keep the same socket, wiring, R1 and Vref.
 *   - This empirical mapping is intended for the 5-20 pF range.
 *   - CAL replaces the empirical map with a direct time-based calibration.
 *   - ZERO is disabled in this build because zeroing alone would invalidate
 *     the four-point empirical map. Use CAL with open, 5, 10, 15 and 20 pF.
 *
 * Serial: 9600 baud
 * Commands: CAL, SHOW, RAW, RESETCAL
 */

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include "soc/soc.h"
#include "soc/gpio_reg.h"

#if !defined(__XTENSA__)
  #include "esp_cpu.h"
#endif

// ------------------------- Pin configuration -------------------------
#define PIN_CHARGE       18
#define PIN_COMP_OUT     19
#define PIN_BUTTON       23
#define PIN_LED          2

#define TEAM_ID          "“TGR-31”"
#define SERIAL_BAUD      9600
#define LED_ACTIVE_HIGH  1

// Comparator polarity: Pin 3 = Vref (+), Pin 2 = Vc (-)
// OUT1 is HIGH while Vc < Vref, then FALLS LOW when Vc >= Vref.
#define COMPARATOR_INVERTING  1

// ------------------------- Circuit parameters -------------------------
#define R1_OHMS              1000000.0
#define VCC_VOLTS            3.30
#define VREF_VOLTS           1.65

// V3 baseline transform (preserved) plus V4 piecewise correction.
// First, this model reproduces V3's displayed pF values from raw timing.
#define EMPIRICAL_GAIN       1.0210799220
#define EMPIRICAL_OFFSET_PF  (-11.8561597396)

// Mean V3 readings from the latest validation batch, mapped to nominal
// standards. Values are in pF and each mean is based on 10-11 readings.
static const double V4_MEASURED_ANCHORS_PF[4] = {
  4.6510000000,
  9.9054545455,
  15.3680000000,
  19.3572727273
};
static const double V4_TRUE_ANCHORS_PF[4] = {
  5.0, 10.0, 15.0, 20.0
};

// ------------------------- Measurement parameters --------------------
#define CHARGE_TIMEOUT_US    8000
#define MIN_DISCHARGE_US     1500
#define MAX_DISCHARGE_US     50000
#define WARMUP_SAMPLES       8
#define MAX_SAMPLES          128
#define DEBOUNCE_PRESS_MS    25
#define DEBOUNCE_RELEASE_MS  150
#define LED_ON_MS            200
#define CAL_PASSES           3
#define CAL_SETTLE_MS        150

// New namespace prevents accidentally using old calibration values
// saved by the earlier sketch.
#define NVS_NAMESPACE        "tgr_cap_v4"

Preferences prefs;

struct CalibrationData {
  double t0_ns;
  double slope_pf_per_ns;
  double r_squared;
  bool valid;
};

struct MeasurementResult {
  double capacitance_pF;
  double avgTime_ns;
  double stdDev_ns;
  uint16_t validSamples;
  uint16_t timeoutCount;
  uint16_t preTripCount;
  bool timedOut;
  bool preStateError;
};

CalibrationData cal;
bool rawDebugMode = false;

portMUX_TYPE timingMux = portMUX_INITIALIZER_UNLOCKED;

// ------------------------- Fast GPIO / cycle helpers -----------------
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

// Returns:
//   normal cycle count = valid measurement
//   0xFFFFFFFF         = timeout
//   0xFFFFFFFE         = comparator already tripped before charging
uint32_t measureOneCycle(uint32_t timeoutCycles) {
  // Discharge Cx before each timing interval.
  pinLowFast(PIN_CHARGE);

  portENTER_CRITICAL(&timingMux);

  if (comparatorTripped()) {
    portEXIT_CRITICAL(&timingMux);
    return 0xFFFFFFFEUL;
  }

  uint32_t start = readCpuCycles();
  pinHighFast(PIN_CHARGE);

  bool tripped = false;
  bool timeout = false;

  while (true) {
    if (comparatorTripped()) {
      tripped = true;
      break;
    }

    uint32_t now = readCpuCycles();
    if ((uint32_t)(now - start) >= timeoutCycles) {
      timeout = true;
      break;
    }
  }

  // Capture time AFTER detecting the comparator edge.
  // This avoids returning the previous polling-loop timestamp.
  uint32_t end = readCpuCycles();

  // Start discharge immediately.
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
  if (remaining <= 0.0 || VCC_VOLTS <= VREF_VOLTS) return 0.0;
  double lnTerm = log(VCC_VOLTS / remaining);
  if (lnTerm <= 0.0) return 0.0;
  // pF/ns = 1000 / (R[ohm] * ln(Vcc/(Vcc-Vref)))
  return 1000.0 / (R1_OHMS * lnTerm);
}

// Convert the fitted gain/offset in pF into the timing model used below.
// Existing raw default: raw_pF = time_ns * theoreticalSlope().
// New default: corrected_pF = (time_ns - defaultT0Ns()) * defaultSlope().
static double defaultSlope() {
  return theoreticalSlope() * EMPIRICAL_GAIN;
}

static double defaultT0Ns() {
  const double slope = defaultSlope();
  if (slope <= 0.0) return 0.0;
  return -EMPIRICAL_OFFSET_PF / slope;
}

// Piecewise-linear mapping from the latest V3 display scale to the
// nominal 5/10/15/20 pF reference values. The first/last segment is
// extrapolated outside the anchor range; accuracy there is not validated.
static double applyV4PiecewiseCorrection(double measuredPf) {
  uint8_t segment = 0;

  if (measuredPf <= V4_MEASURED_ANCHORS_PF[0]) {
    segment = 0;
  } else if (measuredPf >= V4_MEASURED_ANCHORS_PF[3]) {
    segment = 2;
  } else {
    for (uint8_t i = 0; i < 3; i++) {
      if (measuredPf <= V4_MEASURED_ANCHORS_PF[i + 1]) {
        segment = i;
        break;
      }
    }
  }

  const double x0 = V4_MEASURED_ANCHORS_PF[segment];
  const double x1 = V4_MEASURED_ANCHORS_PF[segment + 1];
  const double y0 = V4_TRUE_ANCHORS_PF[segment];
  const double y1 = V4_TRUE_ANCHORS_PF[segment + 1];

  if (x1 <= x0) return measuredPf;
  return y0 + (measuredPf - x0) * (y1 - y0) / (x1 - x0);
}

MeasurementResult measureCapacitance() {
  MeasurementResult result = {};
  const double cpuMHz = (double)ESP.getCpuFreqMHz();
  if (cpuMHz <= 0.0) {
    result.timedOut = true;
    return result;
  }

  const double nsPerCycle = 1000.0 / cpuMHz;
  const uint32_t timeoutCycles =
      (uint32_t)((double)CHARGE_TIMEOUT_US * cpuMHz);

  double samples[MAX_SAMPLES];
  uint16_t count = 0;
  uint32_t dischargeUs = MIN_DISCHARGE_US;

  // Warm-up measurements are discarded.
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

  // Trim the lowest and highest 25% when enough samples exist.
  uint16_t first = (count >= 8) ? count / 4 : 0;
  uint16_t last  = (count >= 8) ? count - count / 4 : count;
  uint16_t used = last - first;

  double sum = 0.0;
  for (uint16_t i = first; i < last; i++) sum += samples[i];
  double mean = sum / (double)used;

  double varianceSum = 0.0;
  for (uint16_t i = first; i < last; i++) {
    double d = samples[i] - mean;
    varianceSum += d * d;
  }

  result.avgTime_ns = mean;
  result.stdDev_ns = (used > 1)
      ? sqrt(varianceSum / (double)(used - 1))
      : 0.0;
  result.validSamples = used;

  double pf = (mean - cal.t0_ns) * cal.slope_pf_per_ns;
  if (pf < 0.0) pf = 0.0;

  // cal.valid == false means the V3-derived default timing model is active.
  // In that mode, convert its V3-scale pF result through the V4 4-point map.
  // A successful CAL stores a direct time-based calibration and bypasses it.
  if (!cal.valid) {
    pf = applyV4PiecewiseCorrection(pf);
  }

  result.capacitance_pF = pf;
  return result;
}

// ------------------------- Calibration storage -----------------------
void loadCalibration() {
  prefs.begin(NVS_NAMESPACE, true);
  cal.valid = prefs.getBool("valid", false);
  cal.t0_ns = prefs.getDouble("t0", defaultT0Ns());
  cal.slope_pf_per_ns = prefs.getDouble("slope", defaultSlope());
  cal.r_squared = prefs.getDouble("r2", 0.0);
  prefs.end();

  if (!cal.valid || cal.slope_pf_per_ns <= 0.0) {
    cal.valid = false;
    cal.t0_ns = defaultT0Ns();
    cal.slope_pf_per_ns = defaultSlope();
    cal.r_squared = 0.0;
  }
}

void saveCalibration() {
  prefs.begin(NVS_NAMESPACE, false);
  prefs.putBool("valid", cal.valid);
  prefs.putDouble("t0", cal.t0_ns);
  prefs.putDouble("slope", cal.slope_pf_per_ns);
  prefs.putDouble("r2", cal.r_squared);
  prefs.end();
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
      if (c == '\r') continue;
      if (c == '\n') {
        line.trim();
        return line;
      }
      line += c;
    }
    delay(5);
  }
}

bool measureStable(uint8_t passes, MeasurementResult &out) {
  double timeSum = 0.0;
  double varSum = 0.0;
  uint32_t totalSamples = 0;

  for (uint8_t i = 0; i < passes; i++) {
    MeasurementResult r = measureCapacitance();
    if (r.validSamples == 0) {
      out = r;
      return false;
    }
    timeSum += r.avgTime_ns;
    varSum += r.stdDev_ns * r.stdDev_ns;
    totalSamples += r.validSamples;
    out = r;
  }

  out.avgTime_ns = timeSum / passes;
  out.stdDev_ns = sqrt(varSum / passes);
  out.validSamples = (uint16_t)((totalSamples > 65535U) ? 65535U : totalSamples);
  out.capacitance_pF =
      (out.avgTime_ns - cal.t0_ns) * cal.slope_pf_per_ns;
  if (out.capacitance_pF < 0.0) out.capacitance_pF = 0.0;
  if (!cal.valid) {
    out.capacitance_pF = applyV4PiecewiseCorrection(out.capacitance_pF);
  }
  return true;
}

void commandZero() {
  Serial.println();
  Serial.println(F("[ZERO] Disabled in V4 empirical-map mode."));
  Serial.println(F("[ZERO] A zero-only adjustment would invalidate the 5/10/15/20 pF mapping."));
  Serial.println(F("[ZERO] Use CAL with open, 5, 10, 15 and 20 pF references instead."));
}

void commandCalibrate() {
  const double suggested[] = {0.0, 5.0, 10.0, 15.0, 20.0};
  const uint8_t suggestedCount = 5;

  double times[10];
  double caps[10];
  uint8_t n = 0;

  Serial.println();
  Serial.println(F("=== MULTI-POINT CALIBRATION ==="));
  Serial.println(F("Use the SAME socket and wiring. Suggested points: open, 5, 10, 15, 20 pF."));
  Serial.println(F("At each point, connect the capacitor, then press Enter."));
  Serial.println(F("You may type the actual capacitance instead of the suggested value."));
  Serial.println(F("Type DONE after at least 2 points, or CANCEL."));
  Serial.println();

  for (uint8_t step = 0; step < 10; step++) {
    double suggestedValue = (step < suggestedCount) ? suggested[step] : -1.0;
    if (suggestedValue >= 0.0) {
      Serial.printf("Point %u: connect %.2f pF (open for 0 pF). Enter=accept, or type actual pF: ",
                    step + 1, suggestedValue);
    } else {
      Serial.printf("Point %u: connect reference capacitor and enter pF, or DONE: ",
                    step + 1);
    }

    String input = readLine();
    String upper = input;
    upper.toUpperCase();

    if (upper == "CANCEL") {
      Serial.println(F("Calibration cancelled."));
      return;
    }
    if (upper == "DONE") break;

    double value = suggestedValue;
    if (input.length() > 0) {
      value = input.toDouble();
    } else if (suggestedValue < 0.0) {
      Serial.println(F("Enter a numeric pF value or DONE."));
      step--;
      continue;
    }

    delay(CAL_SETTLE_MS);
    MeasurementResult r = {};
    if (!measureStable(CAL_PASSES, r)) {
      Serial.printf("FAILED at this point: %s. Check circuit and retry.\n",
                    r.preStateError ? "pre-trip" : "timeout");
      step--;
      continue;
    }

    times[n] = r.avgTime_ns;
    caps[n] = value;
    n++;
    Serial.printf("Recorded: %.3f pF -> %.2f ns (std %.2f ns)\n",
                  value, r.avgTime_ns, r.stdDev_ns);
  }

  if (n < 2) {
    Serial.println(F("Need at least two valid calibration points. No changes saved."));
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
    Serial.println(F("Calibration invalid: measured time did not increase with capacitance."));
    return;
  }

  double slope = sTC / sTT;
  double t0 = meanT - meanC / slope;

  double residual = 0.0;
  for (uint8_t i = 0; i < n; i++) {
    double predicted = (times[i] - t0) * slope;
    double error = predicted - caps[i];
    residual += error * error;
    Serial.printf("Ref %.3f pF | Fit %.3f pF | Error %+.3f pF\n",
                  caps[i], predicted, error);
  }

  cal.t0_ns = t0;
  cal.slope_pf_per_ns = slope;
  cal.r_squared = (sCC > 0.0) ? 1.0 - residual / sCC : 1.0;
  cal.valid = true;
  saveCalibration();

  Serial.println();
  Serial.println(F("CALIBRATION SAVED"));
  Serial.printf("t0 = %.2f ns\n", cal.t0_ns);
  Serial.printf("Slope = %.9f pF/ns (%.2f ns/pF)\n",
                cal.slope_pf_per_ns, 1.0 / cal.slope_pf_per_ns);
  Serial.printf("R^2 = %.6f\n\n", cal.r_squared);
}

void commandShow() {
  Serial.println();
  Serial.println(F("=== CALIBRATION STATUS ==="));
  if (cal.valid) {
    Serial.println(F("Mode  : Direct time-based calibration (NVS)"));
    Serial.printf("t0    : %.2f ns\n", cal.t0_ns);
    Serial.printf("Slope : %.9f pF/ns (%.2f ns/pF)\n",
                  cal.slope_pf_per_ns, 1.0 / cal.slope_pf_per_ns);
    Serial.printf("R^2   : %.6f\n", cal.r_squared);
  } else {
    Serial.println(F("Mode  : V4 piecewise empirical correction"));
    Serial.println(F("Anchors: V3 4.651 / 9.905 / 15.368 / 19.357 pF"));
    Serial.println(F("Targets: 5.000 / 10.000 / 15.000 / 20.000 pF"));
    Serial.printf("Base t0: %.2f ns\n", cal.t0_ns);
    Serial.printf("Base slope: %.9f pF/ns\n", cal.slope_pf_per_ns);
  }
  Serial.printf("CPU   : %u MHz\n", ESP.getCpuFreqMHz());

  MeasurementResult r = measureCapacitance();
  if (r.validSamples == 0) {
    Serial.printf("Live  : FAILED; timeout=%u, pretrip=%u\n",
                  r.timeoutCount, r.preTripCount);
  } else {
    Serial.printf("Live  : %.2f pF; t=%.2f ns; std=%.2f ns; n=%u\n",
                  r.capacitance_pF, r.avgTime_ns,
                  r.stdDev_ns, r.validSamples);
  }
  Serial.println(F("=========================="));
}

void processSerialCommands() {
  if (!Serial.available()) return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toUpperCase();

  if (cmd == "CAL") {
    commandCalibrate();
  } else if (cmd == "ZERO") {
    commandZero();
  } else if (cmd == "SHOW") {
    commandShow();
  } else if (cmd == "RAW") {
    rawDebugMode = !rawDebugMode;
    Serial.printf("[RAW] %s\n", rawDebugMode ? "ON" : "OFF");
  } else if (cmd == "RESETCAL") {
    resetCalibration();
    Serial.println(F("[RESETCAL] Direct calibration cleared. V4 four-point empirical correction restored."));
  }
}

// ------------------------- Competition output ------------------------
void performMeasurement() {
  MeasurementResult r = measureCapacitance();

  uint32_t ledStart = millis();
  setLed(true);

  Serial.println(TEAM_ID);
  Serial.print(F("Capacitance = "));
  Serial.print(r.capacitance_pF, 2);
  Serial.println(F(" pF"));
  Serial.println();

  if (rawDebugMode) {
    Serial.printf("[RAW] t=%.2f ns, std=%.2f ns, n=%u, timeout=%u, pretrip=%u\n",
                  r.avgTime_ns, r.stdDev_ns, r.validSamples,
                  r.timeoutCount, r.preTripCount);
  }

  Serial.flush();

  uint32_t elapsed = millis() - ledStart;
  if (elapsed < LED_ON_MS) delay(LED_ON_MS - elapsed);
  setLed(false);
}

// ------------------------- Button state machine ----------------------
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

// ------------------------- Arduino setup / loop ----------------------
void setup() {
  // Lock CPU frequency so cycle-to-time conversion remains consistent.
  setCpuFrequencyMhz(240);

  pinMode(PIN_CHARGE, OUTPUT);
  digitalWrite(PIN_CHARGE, LOW);

  pinMode(PIN_COMP_OUT, INPUT);       // External 10k pull-up to 3.3V
  pinMode(PIN_BUTTON, INPUT_PULLUP);  // Button to GND
  pinMode(PIN_LED, OUTPUT);
  setLed(false);

  Serial.begin(SERIAL_BAUD);
  Serial.setTimeout(50);
  delay(100);

  loadCalibration();

  buttonState = WAIT_RELEASE_AT_BOOT;
  buttonStateSince = millis();

  Serial.println();
  Serial.println(F("TGR-31 Capacitance Meter Ready"));
  Serial.println(F("Serial 9600 baud | Commands: CAL, SHOW, RAW, RESETCAL"));
  Serial.println(cal.valid
      ? F("Direct time-based calibration loaded from NVS.")
      : F("V4 piecewise correction loaded for 5/10/15/20 pF standards."));
}

void loop() {
  handleButton();
  processSerialCommands();
  delay(2);
}
