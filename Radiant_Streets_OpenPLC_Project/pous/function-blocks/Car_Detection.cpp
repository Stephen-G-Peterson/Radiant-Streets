FUNCTION_BLOCK Car_Detection
  VAR_OUTPUT
    NS_Primary_Arrival : BOOL := 0;
    EW_Primary_Arrival : BOOL := 0;
    N_Departure : BOOL;
    S_Departure : BOOL;
    E_Departure : BOOL;
    W_Departure : BOOL;
    XSHUT_1 : BOOL;
    XSHUT_2 : BOOL;
    XSHUT_3 : BOOL;
    XSHUT_4 : BOOL;
    XSHUT_5 : BOOL;
    XSHUT_6 : BOOL;
    XSHUT_7 : BOOL;
    XSHUT_8 : BOOL;
    RAW_DATA_DEP : ULINT;
    RAW_DATA_ARR : ULINT;
  END_VAR
#include <Wire.h>
#include "Adafruit_VL53L0X.h"

#define SDA_PIN 21
#define SCL_PIN 22
#define NUM_SENSORS 8
#define NUM_DIRECTIONS 4

const uint8_t sensorAddresses[NUM_SENSORS] = {0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37};

Adafruit_VL53L0X sensors[NUM_SENSORS];
bool sensorOK[NUM_SENSORS];

// Liveness: a sensor is only trusted while it keeps returning valid readings.
// Covers sensors unplugged after boot (begin() succeeded, but data stops or turns to garbage).
const unsigned long SENSOR_TIMEOUT_MS = 2000;
unsigned long lastGoodMs[NUM_SENSORS] = {0};
bool sensorLive[NUM_SENSORS] = {false};

int distance_mm[NUM_SENSORS] = {8000, 8000, 8000, 8000, 8000, 8000, 8000, 8000}; // 8000 = nothing detected
int groundDistance[NUM_SENSORS]; // Stores individual baseline per sensor

// Parameters
const int DETECTION_DELTA_MM = 50; // New 50mm (5 cm) threshold
const unsigned long RESET_HOLD_MS = 50;
const unsigned long XSHUT_BOOT_DELAY_MS = 100;
const int CALIBRATION_SAMPLES = 20;

// State Machine
enum SystemState {
  STATE_HOLD_RESET = 0,
  STATE_BOOT_SENSORS = 1,
  STATE_CALIBRATING = 2,
  STATE_RUNNING = 3
};

SystemState currentState = STATE_HOLD_RESET;
uint8_t bootSensorIndex = 0;
unsigned long stateTimer = 0;

unsigned long sumDistance[NUM_SENSORS] = {0};
int validSamples[NUM_SENSORS] = {0};
int calibrationSampleCount = 0;

bool arrAlreadyHandled[NUM_DIRECTIONS] = {false, false, false, false};
bool depAlreadyHandled[NUM_DIRECTIONS] = {false, false, false, false};

// Helper to set XSHUT pins inline per OpenPLC scope rules
void setXshutPin(uint8_t idx, bool val, CAR_DETECTION_VARS *vars) {
  // Handled inline inside loop where vars is in scope
}

void setup() {
  Wire.begin(SDA_PIN, SCL_PIN);
  currentState = STATE_HOLD_RESET;
  bootSensorIndex = 0;
  stateTimer = millis();
}

void loop() {
  unsigned long now = millis();

  // Inline macro switcher for XSHUT pins
  auto setPin = [&](uint8_t idx, bool val) {
    switch(idx) {
      case 0: XSHUT_1 = val; break;
      case 1: XSHUT_2 = val; break;
      case 2: XSHUT_3 = val; break;
      case 3: XSHUT_4 = val; break;
      case 4: XSHUT_5 = val; break;
      case 5: XSHUT_6 = val; break;
      case 6: XSHUT_7 = val; break;
      case 7: XSHUT_8 = val; break;
    }
  };

  switch (currentState) {
    case STATE_HOLD_RESET:
      for (uint8_t i = 0; i < NUM_SENSORS; i++) {
        setPin(i, false);
        sensorOK[i] = false;
        groundDistance[i] = 400;
      }
      if (now - stateTimer >= RESET_HOLD_MS) {
        currentState = STATE_BOOT_SENSORS;
        bootSensorIndex = 0;
        setPin(bootSensorIndex, true);
        stateTimer = now;
      }
      break;

    case STATE_BOOT_SENSORS:
      if (now - stateTimer >= XSHUT_BOOT_DELAY_MS) {
        if (sensors[bootSensorIndex].begin(sensorAddresses[bootSensorIndex], false, &Wire)) {
          sensors[bootSensorIndex].startRangeContinuous();
          sensorOK[bootSensorIndex] = true;
        } else {
          sensorOK[bootSensorIndex] = false;
        }

        bootSensorIndex++;
        if (bootSensorIndex >= NUM_SENSORS) {
          currentState = STATE_CALIBRATING;
          calibrationSampleCount = 0;
          stateTimer = now;
        } else {
          setPin(bootSensorIndex, true);
          stateTimer = now;
        }
      }
      break;

    case STATE_CALIBRATING:
      if (now - stateTimer >= 50) {
        stateTimer = now;
        calibrationSampleCount++;

        for (uint8_t i = 0; i < NUM_SENSORS; i++) {
          if (!sensorOK[i]) continue;
          if (sensors[i].isRangeComplete()) {
            uint16_t range = sensors[i].readRangeResult();
            if (range > 30 && range < 8000) {
              sumDistance[i] += range;
              validSamples[i]++;
            }
          }
        }

        if (calibrationSampleCount >= CALIBRATION_SAMPLES) {
          for (uint8_t i = 0; i < NUM_SENSORS; i++) {
            if (validSamples[i] > 0) {
              groundDistance[i] = sumDistance[i] / validSamples[i];
            }
          }
          for (uint8_t i = 0; i < NUM_SENSORS; i++) {
            lastGoodMs[i] = now;  // grace period before the timeout starts counting
          }
          currentState = STATE_RUNNING;
        }
      }
      break;

    case STATE_RUNNING: {
      for (uint8_t i = 0; i < NUM_SENSORS; i++) {
        if (sensorOK[i] && sensors[i].isRangeComplete()) {
          uint16_t range = sensors[i].readRangeResult();
          if (range > 30 && range < 8000) {
            distance_mm[i] = range;
            lastGoodMs[i] = now;       // got a valid reading
          } else {
            distance_mm[i] = 8000;     // out of range / invalid
          }
        }

        // No valid reading for SENSOR_TIMEOUT_MS (or never started) -> treat as dead:
        // report "nothing there" so presence bits stay low, and flag FAIL in telemetry.
        sensorLive[i] = sensorOK[i] && (now - lastGoodMs[i] < SENSOR_TIMEOUT_MS);
        if (!sensorLive[i]) {
          distance_mm[i] = 8000;
        }
      }

      // Transient triggers for events/comms
      bool n_arr_trg = false, n_dep_trg = false;
      bool e_arr_trg = false, e_dep_trg = false;
      bool s_arr_trg = false, s_dep_trg = false;
      bool w_arr_trg = false, w_dep_trg = false;

      // --- North (0: Arrival, 1: Departure) ---
      int deltaArrN = groundDistance[0] - distance_mm[0];
      if (distance_mm[0] >= 7500 || deltaArrN < 10) arrAlreadyHandled[0] = false;
      else if (!arrAlreadyHandled[0] && deltaArrN > DETECTION_DELTA_MM) { n_arr_trg = true; arrAlreadyHandled[0] = true; }
      bool n_arr_present = (deltaArrN > DETECTION_DELTA_MM && distance_mm[0] < 7500);

      int deltaDepN = groundDistance[1] - distance_mm[1];
      if (distance_mm[1] >= 7500 || deltaDepN < 10) depAlreadyHandled[0] = false;
      else if (!depAlreadyHandled[0] && deltaDepN > DETECTION_DELTA_MM) { n_dep_trg = true; depAlreadyHandled[0] = true; }
      bool n_dep_present = (deltaDepN > DETECTION_DELTA_MM && distance_mm[1] < 7500);

      // --- East (2: Arrival, 3: Departure) ---
      int deltaArrE = groundDistance[2] - distance_mm[2];
      if (distance_mm[2] >= 7500 || deltaArrE < 10) arrAlreadyHandled[1] = false;
      else if (!arrAlreadyHandled[1] && deltaArrE > DETECTION_DELTA_MM) { e_arr_trg = true; arrAlreadyHandled[1] = true; }
      bool e_arr_present = (deltaArrE > DETECTION_DELTA_MM && distance_mm[2] < 7500);

      int deltaDepE = groundDistance[3] - distance_mm[3];
      if (distance_mm[3] >= 7500 || deltaDepE < 10) depAlreadyHandled[1] = false;
      else if (!depAlreadyHandled[1] && deltaDepE > DETECTION_DELTA_MM) { e_dep_trg = true; depAlreadyHandled[1] = true; }
      bool e_dep_present = (deltaDepE > DETECTION_DELTA_MM && distance_mm[3] < 7500);

      // --- South (4: Arrival, 5: Departure) ---
      int deltaArrS = groundDistance[4] - distance_mm[4];
      if (distance_mm[4] >= 7500 || deltaArrS < 10) arrAlreadyHandled[2] = false;
      else if (!arrAlreadyHandled[2] && deltaArrS > DETECTION_DELTA_MM) { s_arr_trg = true; arrAlreadyHandled[2] = true; }
      bool s_arr_present = (deltaArrS > DETECTION_DELTA_MM && distance_mm[4] < 7500);

      int deltaDepS = groundDistance[5] - distance_mm[5];
      if (distance_mm[5] >= 7500 || deltaDepS < 10) depAlreadyHandled[2] = false;
      else if (!depAlreadyHandled[2] && deltaDepS > DETECTION_DELTA_MM) { s_dep_trg = true; depAlreadyHandled[2] = true; }
      bool s_dep_present = (deltaDepS > DETECTION_DELTA_MM && distance_mm[5] < 7500);

      // --- West (6: Arrival, 7: Departure) ---
      int deltaArrW = groundDistance[6] - distance_mm[6];
      if (distance_mm[6] >= 7500 || deltaArrW < 10) arrAlreadyHandled[3] = false;
      else if (!arrAlreadyHandled[3] && deltaArrW > DETECTION_DELTA_MM) { w_arr_trg = true; arrAlreadyHandled[3] = true; }
      bool w_arr_present = (deltaArrW > DETECTION_DELTA_MM && distance_mm[6] < 7500);

      int deltaDepW = groundDistance[7] - distance_mm[7];
      if (distance_mm[7] >= 7500 || deltaDepW < 10) depAlreadyHandled[3] = false;
      else if (!depAlreadyHandled[3] && deltaDepW > DETECTION_DELTA_MM) { w_dep_trg = true; depAlreadyHandled[3] = true; }
      bool w_dep_present = (deltaDepW > DETECTION_DELTA_MM && distance_mm[7] < 7500);

    // Telemetry packet packing (keep raw distance values)
      uint16_t rawArrN = sensorLive[0] ? distance_mm[0] : 0xFFFF;
      uint16_t rawDepN = sensorLive[1] ? distance_mm[1] : 0xFFFF;
      uint16_t rawArrE = sensorLive[2] ? distance_mm[2] : 0xFFFF;
      uint16_t rawDepE = sensorLive[3] ? distance_mm[3] : 0xFFFF;
      uint16_t rawArrS = sensorLive[4] ? distance_mm[4] : 0xFFFF;
      uint16_t rawDepS = sensorLive[5] ? distance_mm[5] : 0xFFFF;
      uint16_t rawArrW = sensorLive[6] ? distance_mm[6] : 0xFFFF;
      uint16_t rawDepW = sensorLive[7] ? distance_mm[7] : 0xFFFF;

      RAW_DATA_ARR = ((uint64_t)rawArrN << 48) | ((uint64_t)rawArrE << 32) | ((uint64_t)rawArrS << 16) | ((uint64_t)rawArrW);
      RAW_DATA_DEP = ((uint64_t)rawDepN << 48) | ((uint64_t)rawDepE << 32) | ((uint64_t)rawDepS << 16) | ((uint64_t)rawDepW);

      // HMI Status bits tied to continuous presence so the HMI catches them
      NS_Primary_Arrival = (n_arr_present || s_arr_present);
      EW_Primary_Arrival = (e_arr_present || w_arr_present);
      N_Departure = n_dep_present;
      S_Departure = s_dep_present;
      E_Departure = e_dep_present;
      W_Departure = w_dep_present;
      break;
    }
  }
}

END_FUNCTION_BLOCK