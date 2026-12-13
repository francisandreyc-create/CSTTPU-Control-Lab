#include <Arduino.h>
#include <Wire.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <VL53L1X.h>

// --- PIN DEFINITIONS ---
const uint8_t PIN_ONEWIRE = 2;       // DS18B20 Data
const uint8_t PIN_SOLENOID = 6;      // F5305S #2 -> Outlet Solenoid (TPC)
const uint8_t PIN_UTILITY_PUMP = 7;  // F5305S #1 -> Hot Water Utility Pump (PWM)

// --- SENSOR OBJECTS ---
OneWire oneWire(PIN_ONEWIRE);
DallasTemperature tempSensor(&oneWire);
VL53L1X tofSensor;

// --- CALIBRATION & SAFETY CONSTANTS ---
const float BENCH_OFFSET_MM = 85.50f;
const float RAW_EMPTY_MM = 190.0f;    // From Experiment 01 empty tank
const float RAW_FULL_MM  = 80.0f;     // From Experiment 01 full tank
const float TANK_HEIGHT_CM = 17.78f;  // Nominal internal height
const float HIGH_LEVEL_CUTOFF_CM = 15.5f; // Hard overflow protection

// --- PI CONTROLLER PARAMETERS (Conservative starting values) ---
// Temperature PI (Direct acting: higher temp error -> higher utility pump PWM)
float tempSetpoint = 60.0f;
float Kp_T = 25.0f, Ki_T = 0.8f;
float integral_T = 0.0f;

// Level PI (Reverse acting: tank too high -> open outlet solenoid more)
float levelSetpoint = 10.0f;
float Kp_L = 0.18f, Ki_L = 0.015f;
float integral_L = 0.0f;

// --- ACTUATOR & MODE STATE ---
bool autoMode = true;          // Start in SAFE MANUAL mode
float manualPumpPct = 50.0f;     // 0 to 100%
float manualValvePct = 100.0f;    // 0 to 100%
float u_pump = 0.0f;            // 0.0 to 1.0
float u_valve = 0.0f;           // 0.0 to 1.0

// --- TIME-PROPORTIONING CONTROL (TPC) FOR SOLENOID ---
const unsigned long TPC_WINDOW_MS = 4000; // 4-second cycle protects solenoid coil
unsigned long tpcWindowStart = 0;

// --- TIMING & FILTERING ---
unsigned long lastLoopMs = 0;
const unsigned long LOOP_INTERVAL_MS = 500;
const uint8_t MEDIAN_SAMPLES = 5;

float readMedianDistanceMM(bool &valid) {
  uint16_t readings[MEDIAN_SAMPLES];
  uint8_t validCount = 0;

  for (uint8_t i = 0; i < MEDIAN_SAMPLES; i++) {
    uint16_t d = tofSensor.read();
    if (!tofSensor.timeoutOccurred() && tofSensor.ranging_data.range_status == 0) {
      readings[validCount++] = d;
    }
    delay(15);
  }

  if (validCount == 0) {
    valid = false;
    return -1.0f;
  }

  // Simple insertion sort for median
  for (uint8_t i = 1; i < validCount; i++) {
    uint16_t key = readings[i];
    int8_t j = i - 1;
    while (j >= 0 && readings[j] > key) {
      readings[j + 1] = readings[j];
      j--;
    }
    readings[j + 1] = key;
  }

  valid = true;
  return (float)readings[validCount / 2];
}

float rawMmToLevelCm(float rawMm) {
  // Empirical span mapping from Experiment 01 (or linear with float)
  float level = ((RAW_EMPTY_MM - rawMm) / (RAW_EMPTY_MM - RAW_FULL_MM)) * TANK_HEIGHT_CM;
  return constrain(level, 0.0f, TANK_HEIGHT_CM + 2.0f);
}

void parseSerialCommands() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toUpperCase();

  if (cmd == "AUTO") {
    autoMode = true;
    integral_T = u_pump;   // Bumpless transfer
    integral_L = u_valve;  // Bumpless transfer
  } else if (cmd == "MAN") {
    autoMode = false;
  } else if (cmd == "STOP") {
    autoMode = false;
    manualPumpPct = 0.0f;
    manualValvePct = 0.0f;
  } else if (cmd.startsWith("TS=")) {
    tempSetpoint = constrain(cmd.substring(3).toFloat(), 25.0f, 60.0f);
  } else if (cmd.startsWith("LS=")) {
    levelSetpoint = constrain(cmd.substring(3).toFloat(), 3.0f, 14.5f);
  } else if (cmd.startsWith("PUMP=")) {
    autoMode = false;
    manualPumpPct = constrain(cmd.substring(5).toFloat(), 0.0f, 100.0f);
  } else if (cmd.startsWith("VALVE=")) {
    autoMode = false;
    manualValvePct = constrain(cmd.substring(6).toFloat(), 0.0f, 100.0f);
  } else if (cmd.startsWith("KPT=")) {
    Kp_T = cmd.substring(4).toFloat();
  } else if (cmd.startsWith("KIT=")) {
    Ki_T = cmd.substring(4).toFloat();
  } else if (cmd.startsWith("KPL=")) {
    Kp_L = cmd.substring(4).toFloat();
  } else if (cmd.startsWith("KIL=")) {
    Ki_L = cmd.substring(4).toFloat();
  }
}

void updateActuators() {
  // 1. Utility Pump PWM (R385 needs ~35% minimum duty cycle to overcome stall torque)
  uint8_t pwmOut = 0;
  if (u_pump > 0.02f) {
    pwmOut = (uint8_t)constrain(90.0f + (u_pump * 165.0f), 0.0f, 255.0f);
  }
  analogWrite(PIN_UTILITY_PUMP, pwmOut);

  // 2. Outlet Solenoid Time-Proportioning Control (TPC)
  unsigned long now = millis();
  if (now - tpcWindowStart >= TPC_WINDOW_MS) {
    tpcWindowStart = now;
  }
  unsigned long onTimeMs = (unsigned long)(u_valve * TPC_WINDOW_MS);
  if (u_valve >= 0.98f) {
    digitalWrite(PIN_SOLENOID, HIGH);
  } else if (u_valve <= 0.02f) {
    digitalWrite(PIN_SOLENOID, LOW);
  } else {
    digitalWrite(PIN_SOLENOID, (now - tpcWindowStart) < onTimeMs ? HIGH : LOW);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_SOLENOID, OUTPUT);
  pinMode(PIN_UTILITY_PUMP, OUTPUT);
  digitalWrite(PIN_SOLENOID, LOW);
  analogWrite(PIN_UTILITY_PUMP, 0);

  Wire.begin();
  Wire.setClock(100000);

  tempSensor.begin();
  tempSensor.setResolution(12);
  tempSensor.setWaitForConversion(false);
  tempSensor.requestTemperatures();

  tofSensor.setTimeout(500);
  if (tofSensor.init()) {
    tofSensor.setDistanceMode(VL53L1X::Short);
    tofSensor.setMeasurementTimingBudget(50000);
    tofSensor.setROISize(4, 4);
    tofSensor.setROICenter(199);
    tofSensor.startContinuous(50);
  }

  tpcWindowStart = millis();
  lastLoopMs = millis();
}

void loop() {
  parseSerialCommands();
  updateActuators();

  unsigned long now = millis();
  if (now - lastLoopMs < LOOP_INTERVAL_MS) return;

  float dt = (now - lastLoopMs) / 1000.0f;
  lastLoopMs = now;

  // --- READ SENSORS ---
  float tempC = tempSensor.getTempCByIndex(0);
  tempSensor.requestTemperatures(); // Non-blocking trigger for next cycle
  bool tempValid = (tempC > -20.0f && tempC < 100.0f && tempC != 85.0f);

  bool distValid = false;
  float rawDist = readMedianDistanceMM(distValid);
  float benchDist = distValid ? (rawDist + BENCH_OFFSET_MM) : -1.0f;
  float levelCm = distValid ? rawMmToLevelCm(rawDist) : -1.0f;

  // --- CONTROL EXECUTION ---
  if (autoMode && tempValid && distValid) {
    // 1. Temperature PI (Direct-acting)
    float errT = tempSetpoint - tempC;
    float pTermT = (Kp_T / 100.0f) * errT;
    float candidateIT = integral_T + (Ki_T / 100.0f) * errT * dt;
    float outT = pTermT + candidateIT;
    if (outT >= 0.0f && outT <= 1.0f) {
      integral_T = candidateIT; // Conditional anti-windup
    }
    u_pump = constrain(pTermT + integral_T, 0.0f, 1.0f);

    // 2. Liquid Level PI (Reverse-acting: level > setpoint -> open drain valve)
    float errL = levelCm - levelSetpoint;
    float pTermL = Kp_L * errL;
    float candidateIL = integral_L + Ki_L * errL * dt;
    float outL = pTermL + candidateIL;
    if (outL >= 0.0f && outL <= 1.0f) {
      integral_L = candidateIL; // Conditional anti-windup
    }
    u_valve = constrain(pTermL + integral_L, 0.0f, 1.0f);
  } else if (!autoMode) {
    u_pump = manualPumpPct / 100.0f;
    u_valve = manualValvePct / 100.0f;
  }

  // --- HARD HIGH-LEVEL OVERFLOW INTERLOCK ---
  if (distValid && levelCm >= HIGH_LEVEL_CUTOFF_CM) {
    u_valve = 1.0f; // Force drain wide open immediately
  }

  // --- TELEMETRY (Compatible with existing dashboard.py) ---
  Serial.print(now / 1000.0f, 3);
  Serial.print(',');
  Serial.print(tempValid ? tempC : -1.0f, 2);
  Serial.print(',');
  Serial.print(distValid ? rawDist : -1.0f, 0);
  Serial.print(',');
  Serial.print(distValid ? benchDist : -1.0f, 2);
  Serial.print(',');
  Serial.print(tempValid ? 1 : 0);
  Serial.print(',');
  Serial.println(distValid ? 1 : 0);
}
