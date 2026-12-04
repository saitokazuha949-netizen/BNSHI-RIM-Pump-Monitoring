/*
  RIM IoT-Based Submersible Water Pump Monitoring System
  ESP32-WROOM-32 + YF-S201 + INA219 + cable-type float switch + Blynk

  MONITORING ONLY: reads sensors, classifies selected conditions locally,
  checks available sensor signals/communication, and reports to Blynk.
  It does not start, stop, or control the pump.

  PIN ASSIGNMENTS
  INA219 SDA       GPIO 21
  INA219 SCL       GPIO 22
  YF-S201 pulse    GPIO 27
  Float switch     GPIO 26

  Thresholds below are provisional and must be calibrated against actual
  baseline measurements before formal testing.
*/

#define BLYNK_TEMPLATE_ID   "TMPL_REPLACE_WITH_TEMPLATE_ID"
#define BLYNK_TEMPLATE_NAME "RIM Pump Monitoring System"
#define BLYNK_AUTH_TOKEN    "REPLACE_WITH_DEVICE_AUTH_TOKEN"
#define BLYNK_PRINT Serial

#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <BlynkSimpleEsp32.h>
#include <math.h>

// Enter credentials locally. Do not publish them in the manuscript.
const char WIFI_SSID[] = "REPLACE_WITH_WIFI_NAME";
const char WIFI_PASSWORD[] = "REPLACE_WITH_WIFI_PASSWORD";

// ESP32 pin assignments
constexpr uint8_t PIN_INA219_SDA = 21;
constexpr uint8_t PIN_INA219_SCL = 22;
constexpr uint8_t PIN_FLOW = 27;
constexpr uint8_t PIN_FLOAT = 26;
constexpr uint8_t INA219_I2C_ADDRESS = 0x40;

// Provisional calibration values
constexpr float FLOW_PULSES_PER_LITER = 450.0f;
constexpr float FLOW_NORMAL_MIN_LPM = 1.00f;
constexpr float CURRENT_PUMP_ON_LIMIT_MA = 30.0f;
constexpr float CURRENT_NORMAL_MIN_MA = 70.0f;
constexpr float CURRENT_NORMAL_MAX_MA = 250.0f;

// Assumes the selected dry-contact float-switch connection closes to GND
// when water is below the switch threshold. Verify contact logic first.
constexpr bool FLOAT_LOW_IS_ACTIVE_LOW = true;

// Timing intervals
constexpr uint32_t CURRENT_SAMPLE_INTERVAL_MS = 1000UL;
constexpr uint32_t FLOAT_SAMPLE_INTERVAL_MS = 100UL;
constexpr uint32_t FLOW_WINDOW_INTERVAL_MS = 5000UL;
constexpr uint32_t EVALUATION_INTERVAL_MS = 5000UL;
constexpr uint32_t BLYNK_UPDATE_INTERVAL_MS = 1000UL;
constexpr uint32_t WIFI_RETRY_INTERVAL_MS = 15000UL;
constexpr uint32_t BLYNK_RETRY_INTERVAL_MS = 5000UL;
constexpr uint32_t EVENT_COOLDOWN_MS = 60000UL;
constexpr uint32_t INA219_HEALTH_CHECK_INTERVAL_MS = 5000UL;
constexpr uint8_t FLOW_NO_PULSE_WARNING_WINDOWS = 2;

// Condition bit flags sent to Blynk V8
constexpr uint16_t FLAG_LOW_WATER = 1U << 0;
constexpr uint16_t FLAG_PUMP_NOT_RUNNING = 1U << 1;
constexpr uint16_t FLAG_NO_FLOW = 1U << 2;
constexpr uint16_t FLAG_REDUCED_FLOW = 1U << 3;
constexpr uint16_t FLAG_LOW_CURRENT = 1U << 4;
constexpr uint16_t FLAG_HIGH_CURRENT = 1U << 5;
constexpr uint16_t FLAG_REVERSE_CURRENT = 1U << 6;
constexpr uint16_t FLAG_SENSOR_ERROR = 1U << 7;

Adafruit_INA219 ina219(INA219_I2C_ADDRESS);
volatile uint32_t flowPulseCount = 0;

bool ina219Ready = false;
bool haveCurrentSample = false;
bool haveFlowWindow = false;
bool floatLowWater = false;
bool pumpCurrentDetected = false;
bool wifiBeginIssued = false;

// Sensor-health monitoring states. These checks do not independently prove
// that a sensor is defective; they report communication/signal conditions.
bool flowSignalWarning = false;
uint8_t consecutiveNoPulseWindows = 0;
int floatPinState = HIGH;

String ina219HealthText = "NOT CHECKED";
String flowHealthText = "WAITING FOR FIRST FLOW WINDOW";
String floatHealthText = "INPUT NOT CHECKED";
String overallSensorHealthText = "CHECKING SENSORS";

float currentRaw_mA = 0.0f;
float currentFiltered_mA = 0.0f;
float pumpBusVoltage_V = 0.0f;
float pumpFlow_Lmin = 0.0f;

uint32_t pulsesInLastWindow = 0;
uint16_t currentConditionFlags = 0;
String currentStatusText = "STARTING";
String lastNotifiedStatus = "";

uint32_t lastCurrentSampleMs = 0;
uint32_t lastFloatSampleMs = 0;
uint32_t lastFlowWindowMs = 0;
uint32_t lastEvaluationMs = 0;
uint32_t lastBlynkUpdateMs = 0;
uint32_t lastWiFiAttemptMs = 0;
uint32_t lastBlynkAttemptMs = 0;
uint32_t lastEventMs = 0;
uint32_t lastINA219HealthCheckMs = 0;

bool timeDue(uint32_t now, uint32_t previous, uint32_t interval) {
  return static_cast<uint32_t>(now - previous) >= interval;
}

bool currentIsWithinNormalRange(float current_mA) {
  return current_mA >= CURRENT_NORMAL_MIN_MA &&
         current_mA <= CURRENT_NORMAL_MAX_MA;
}

void IRAM_ATTR flowPulseISR() {
  flowPulseCount++;
}

/*
  INA219 health check:
  - Checks whether the device acknowledges its I2C address.
  - If it becomes unavailable, current readings are marked unavailable.
  - If it reappears, the library is initialized and calibrated again.
  This checks I2C communication, not the accuracy of current measurements.
*/
void checkINA219Health(uint32_t now) {
  if (!timeDue(now, lastINA219HealthCheckMs,
               INA219_HEALTH_CHECK_INTERVAL_MS)) return;

  lastINA219HealthCheckMs = now;

  Wire.beginTransmission(INA219_I2C_ADDRESS);
  const uint8_t i2cResult = Wire.endTransmission();
  const bool deviceAcknowledged = (i2cResult == 0);

  if (!deviceAcknowledged) {
    if (ina219Ready) {
      Serial.println("INA219 communication lost.");
    }
    ina219Ready = false;
    haveCurrentSample = false;
    pumpCurrentDetected = false;
    ina219HealthText = "COMMUNICATION NOT DETECTED";
    return;
  }

  if (!ina219Ready) {
    if (ina219.begin()) {
      ina219.setCalibration_32V_2A();
      ina219Ready = true;
      haveCurrentSample = false;
      ina219HealthText = "COMMUNICATION RESTORED";
      Serial.println("INA219 communication restored and initialized.");
    } else {
      ina219HealthText = "I2C ACKNOWLEDGED; INITIALIZATION FAILED";
      Serial.println("INA219 acknowledged but library initialization failed.");
    }
  } else {
    ina219HealthText = "I2C COMMUNICATION OK";
  }
}

void updateOverallSensorHealth() {
  if (!ina219Ready) {
    overallSensorHealthText = "CHECK INA219 COMMUNICATION";
  } else if (flowSignalWarning) {
    overallSensorHealthText = "CHECK FLOW SIGNAL";
  } else {
    overallSensorHealthText = "NO COMMUNICATION/SIGNAL WARNING";
  }
}

void initializeSensors() {
  Wire.begin(PIN_INA219_SDA, PIN_INA219_SCL);
  ina219Ready = ina219.begin();

  if (ina219Ready) {
    // Intended for common INA219 breakouts with a 0.1-ohm shunt.
    // Confirm the actual module's shunt and calibration before testing.
    ina219.setCalibration_32V_2A();
    Serial.println("INA219 initialized.");
  } else {
    Serial.println("ERROR: INA219 not detected. Check sensor and I2C setup.");
  }

  // YF-S201 output must be electrically compatible with the ESP32 3.3-V GPIO.
  // Do not connect an unverified 5-V push-pull signal directly.
  pinMode(PIN_FLOW, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_FLOW), flowPulseISR, FALLING);

  // Assumes a dry-contact float-switch connection using the internal pull-up.
  pinMode(PIN_FLOAT, INPUT_PULLUP);
  floatPinState = digitalRead(PIN_FLOAT);
  floatLowWater = FLOAT_LOW_IS_ACTIVE_LOW
                    ? (floatPinState == LOW)
                    : (floatPinState == HIGH);
  floatHealthText = (floatPinState == LOW)
                      ? "GPIO INPUT READABLE: LOW"
                      : "GPIO INPUT READABLE: HIGH";

  Serial.println("Sensor initialization completed.");
}

void sampleCurrent(uint32_t now) {
  if (!timeDue(now, lastCurrentSampleMs, CURRENT_SAMPLE_INTERVAL_MS)) return;
  lastCurrentSampleMs = now;
  if (!ina219Ready) return;

  const float measuredCurrent = ina219.getCurrent_mA();
  const float measuredBusVoltage = ina219.getBusVoltage_V();
  if (!isfinite(measuredCurrent) || !isfinite(measuredBusVoltage)) {
    haveCurrentSample = false;
    pumpCurrentDetected = false;
    return;
  }

  currentRaw_mA = measuredCurrent;
  pumpBusVoltage_V = measuredBusVoltage;
  if (!haveCurrentSample) {
    currentFiltered_mA = currentRaw_mA;
    haveCurrentSample = true;
  } else {
    currentFiltered_mA = (0.70f * currentFiltered_mA) +
                         (0.30f * currentRaw_mA);
  }
  pumpCurrentDetected = currentFiltered_mA >= CURRENT_PUMP_ON_LIMIT_MA;
}

void sampleFloatSwitch(uint32_t now) {
  if (!timeDue(now, lastFloatSampleMs, FLOAT_SAMPLE_INTERVAL_MS)) return;
  lastFloatSampleMs = now;
  floatPinState = digitalRead(PIN_FLOAT);
  floatLowWater = FLOAT_LOW_IS_ACTIVE_LOW
                    ? (floatPinState == LOW)
                    : (floatPinState == HIGH);

  // A digital input always resolves to HIGH or LOW. This confirms that the
  // ESP32 can read a logic level, but cannot prove the mechanical contact
  // is healthy or detect every open/short/stuck-contact fault.
  floatHealthText = (floatPinState == LOW)
                      ? "GPIO INPUT READABLE: LOW"
                      : "GPIO INPUT READABLE: HIGH";
}

void calculateFlowWindow(uint32_t now) {
  if (!timeDue(now, lastFlowWindowMs, FLOW_WINDOW_INTERVAL_MS)) return;

  const uint32_t elapsedMs = now - lastFlowWindowMs;
  lastFlowWindowMs = now;

  noInterrupts();
  const uint32_t pulseSnapshot = flowPulseCount;
  flowPulseCount = 0;
  interrupts();

  pulsesInLastWindow = pulseSnapshot;
  const float elapsedSeconds = elapsedMs / 1000.0f;
  if (elapsedSeconds <= 0.0f || FLOW_PULSES_PER_LITER <= 0.0f) {
    pumpFlow_Lmin = 0.0f;
    haveFlowWindow = false;
    return;
  }

  // L/min = (pulses / pulses per litre) / elapsed minutes.
  pumpFlow_Lmin = (pulseSnapshot * 60.0f) /
                  (FLOW_PULSES_PER_LITER * elapsedSeconds);
  haveFlowWindow = true;

  // A missing pulse signal while pump current is detected may indicate
  // absent flow OR a flow-sensor/wiring problem. It is not labelled a
  // confirmed sensor failure because those causes cannot be distinguished
  // from these sensors alone.
  if (pulseSnapshot > 0) {
    consecutiveNoPulseWindows = 0;
    flowSignalWarning = false;
    flowHealthText = "PULSE SIGNAL DETECTED";
  } else if (!pumpCurrentDetected) {
    consecutiveNoPulseWindows = 0;
    flowSignalWarning = false;
    flowHealthText = "NOT EVALUATED: PUMP CURRENT NOT DETECTED";
  } else if (floatLowWater) {
    consecutiveNoPulseWindows = 0;
    flowSignalWarning = false;
    flowHealthText = "NOT EVALUATED: LOW WATER INDICATED";
  } else {
    if (consecutiveNoPulseWindows < FLOW_NO_PULSE_WARNING_WINDOWS) {
      consecutiveNoPulseWindows++;
    }

    if (consecutiveNoPulseWindows >= FLOW_NO_PULSE_WARNING_WINDOWS) {
      flowSignalWarning = true;
      flowHealthText =
        "NO PULSES WHILE CURRENT DETECTED: CHECK FLOW PATH/SENSOR";
    } else {
      flowSignalWarning = false;
      flowHealthText = "NO PULSES: WAITING FOR CONFIRMATION";
    }
  }

  updateOverallSensorHealth();
}

/*
  Classification priority:
  1. Sensor data unavailable / reversed current polarity
  2. Low water: float indicates low AND flow is reduced/absent
  3. No flow: sufficient water, no flow, current detected
  4. Pump not operating: sufficient water, no flow, no current detected
  5. Abnormal electrical operation
  6. Reduced flow
  7. Normal operation
  8. Unclassified readings (never treated as NORMAL)

  UNCLASSIFIED READINGS is a fallback display state, not an additional
  researcher-defined operating condition in Table 3.
*/
void evaluatePumpCondition(uint32_t now) {
  if (!timeDue(now, lastEvaluationMs, EVALUATION_INTERVAL_MS)) return;
  lastEvaluationMs = now;

  uint16_t flags = 0;
  String status = "UNCLASSIFIED READINGS";

  if (!ina219Ready || !haveCurrentSample || !haveFlowWindow) {
    flags |= FLAG_SENSOR_ERROR;
    status = "SENSOR DATA UNAVAILABLE";
  } else if (currentFiltered_mA < -5.0f) {
    flags |= FLAG_SENSOR_ERROR | FLAG_REVERSE_CURRENT;
    status = "CHECK INA219 CURRENT POLARITY";
  } else {
    const float positiveCurrent_mA =
      (currentFiltered_mA > 0.0f) ? currentFiltered_mA : 0.0f;
    const bool currentDetected =
      positiveCurrent_mA >= CURRENT_PUMP_ON_LIMIT_MA;
    // A zero pulse count is treated as no flow. Any nonzero reading below
    // the normal-flow threshold is treated as reduced flow; this low-flow
    // region must be validated because the YF-S201 is rated from about 1 L/min.
    const bool noFlow = (pulsesInLastWindow == 0);
    const bool reducedFlow = !noFlow &&
                             pumpFlow_Lmin < FLOW_NORMAL_MIN_LPM;
    const bool normalCurrent = currentIsWithinNormalRange(positiveCurrent_mA);

    // Low water: current may be normal or outside the normal range.
    if (floatLowWater && (noFlow || reducedFlow)) {
      flags |= FLAG_LOW_WATER;
      status = "LOW-WATER CONDITION";
    }
    // Sufficient water + no flow + current detected.
    else if (!floatLowWater && noFlow && currentDetected) {
      flags |= FLAG_NO_FLOW;
      status = "NO-FLOW CONDITION";
    }
    // Sufficient water + no flow + no current detected.
    else if (!floatLowWater && noFlow && !currentDetected) {
      flags |= FLAG_PUMP_NOT_RUNNING;
      status = "PUMP NOT OPERATING";
    }
    // Abnormal current takes priority over reduced-flow classification.
    else if (!floatLowWater && !noFlow && !normalCurrent) {
      if (positiveCurrent_mA < CURRENT_NORMAL_MIN_MA) {
        flags |= FLAG_LOW_CURRENT;
        status = "ABNORMAL ELECTRICAL OPERATION - LOW CURRENT";
      } else if (positiveCurrent_mA > CURRENT_NORMAL_MAX_MA) {
        flags |= FLAG_HIGH_CURRENT;
        status = "ABNORMAL ELECTRICAL OPERATION - HIGH CURRENT";
      }
    }
    // Sufficient water + reduced flow + current within normal range.
    else if (!floatLowWater && reducedFlow && normalCurrent) {
      flags |= FLAG_REDUCED_FLOW;
      status = "REDUCED-FLOW CONDITION";
    }
    // Sufficient water + normal flow + current within normal range.
    else if (!floatLowWater &&
             pumpFlow_Lmin >= FLOW_NORMAL_MIN_LPM && normalCurrent) {
      status = "NORMAL OPERATION";
    }
    // Any unmatched combination remains unclassified, not NORMAL.
  }

  currentConditionFlags = flags;
  currentStatusText = status;
}

// Create these Blynk event codes: pump_abnormal, low_water, sensor_error.
void handleConditionEvents(uint32_t now) {
  if (!Blynk.connected()) return;

  const bool abnormal = currentConditionFlags != 0;
  if (!abnormal) {
    lastNotifiedStatus = "";
    return;
  }

  const bool statusChanged = currentStatusText != lastNotifiedStatus;
  const bool firstEvent = (lastEventMs == 0);
  const bool cooldownPassed = timeDue(now, lastEventMs, EVENT_COOLDOWN_MS);

  if (statusChanged && (firstEvent || cooldownPassed)) {
    Blynk.logEvent("pump_abnormal", currentStatusText.c_str());

    if ((currentConditionFlags & FLAG_LOW_WATER) != 0) {
      Blynk.logEvent("low_water",
        "Float switch and reduced/no-flow readings indicate low water.");
    }
    if ((currentConditionFlags & FLAG_SENSOR_ERROR) != 0) {
      Blynk.logEvent("sensor_error",
        "Sensor data unavailable or current polarity needs checking.");
    }
    if (flowSignalWarning) {
      Blynk.logEvent("sensor_error",
        "No flow pulses while pump current is detected. Check the flow path, sensor, and wiring; this does not confirm sensor failure.");
    }

    lastEventMs = now;
    lastNotifiedStatus = currentStatusText;
  }
}

/*
  Blynk datastreams:
  V0 Flow rate (Double, L/min)
  V1 Pump current (Double, mA)
  V2 Low-water state (Integer: 1=low, 0=not low)
  V3 Operating-condition status (String)
  V4 INA219 bus voltage (Double, V)
  V5 Pump-current-detected state (Integer: 1=detected, 0=not detected)
  V6 Flow pulses in latest window (Integer)
  V7 Wi-Fi signal strength (Integer, dBm)
  V8 Condition flags (Integer bitmask)
  V9 Overall sensor-health summary (String)
  V10 INA219 communication status (String)
  V11 YF-S201 pulse-signal status (String)
  V12 Float-switch GPIO input status (String; not a contact self-test)
*/
void updateBlynkDashboard(uint32_t now) {
  if (!timeDue(now, lastBlynkUpdateMs, BLYNK_UPDATE_INTERVAL_MS)) return;
  lastBlynkUpdateMs = now;
  if (!Blynk.connected()) return;

  Blynk.virtualWrite(V0, pumpFlow_Lmin);
  Blynk.virtualWrite(V1, currentFiltered_mA);
  Blynk.virtualWrite(V2, floatLowWater ? 1 : 0);
  Blynk.virtualWrite(V3, currentStatusText);
  Blynk.virtualWrite(V4, pumpBusVoltage_V);
  Blynk.virtualWrite(V5, pumpCurrentDetected ? 1 : 0);
  Blynk.virtualWrite(V6, pulsesInLastWindow);
  Blynk.virtualWrite(V7, WiFi.RSSI());
  Blynk.virtualWrite(V8, currentConditionFlags);
  Blynk.virtualWrite(V9, overallSensorHealthText);
  Blynk.virtualWrite(V10, ina219HealthText);
  Blynk.virtualWrite(V11, flowHealthText);
  Blynk.virtualWrite(V12, floatHealthText);
}

void maintainNetwork(uint32_t now) {
  if (WiFi.status() != WL_CONNECTED) {
    if (!wifiBeginIssued ||
        timeDue(now, lastWiFiAttemptMs, WIFI_RETRY_INTERVAL_MS)) {
      lastWiFiAttemptMs = now;
      wifiBeginIssued = true;
      Serial.println("Attempting Wi-Fi connection...");
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
    return;
  }

  if (!Blynk.connected() &&
      timeDue(now, lastBlynkAttemptMs, BLYNK_RETRY_INTERVAL_MS)) {
    lastBlynkAttemptMs = now;
    Serial.println("Attempting Blynk connection...");
    Blynk.connect(100);
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("RIM IoT Pump Monitoring System");
  Serial.println("Monitoring-only firmware.");

  initializeSensors();

  const uint32_t now = millis();
  lastCurrentSampleMs = now;
  lastFloatSampleMs = now;
  lastFlowWindowMs = now;
  lastEvaluationMs = now;
  lastBlynkUpdateMs = now;
  lastWiFiAttemptMs = now;
  lastBlynkAttemptMs = now;
  lastINA219HealthCheckMs = now;

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  Blynk.config(BLYNK_AUTH_TOKEN);

  Serial.println("Setup completed.");
  Serial.println("Local sensor sampling and classification are active.");
  Serial.println("Sensor health checks: INA219 I2C, YF-S201 pulse signal,");
  Serial.println("and float-switch GPIO logic level.");
  Serial.println("NOTE: Flow signal warning is not proof of sensor failure.");
  Serial.println("NOTE: Float-switch contact faults cannot be self-tested here.");
}

void loop() {
  const uint32_t now = millis();

  // Local monitoring continues independently of Blynk availability.
  checkINA219Health(now);
  sampleCurrent(now);
  sampleFloatSwitch(now);
  calculateFlowWindow(now);
  evaluatePumpCondition(now);

  maintainNetwork(now);

  if (WiFi.status() == WL_CONNECTED && Blynk.connected()) {
    Blynk.run();
    handleConditionEvents(now);
    updateBlynkDashboard(now);
  }
}
