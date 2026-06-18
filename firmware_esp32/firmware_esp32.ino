// --- TERGANE ESP32: UNIFIED FIRMWARE v3 FIXED ---
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

// ── Hardware ──────────────────────────────────────────────────────────────────
Adafruit_ADS1115 adsMain;

const int MASTER_ENABLE_PIN = 3;
const int MOTORS[5][2] = {
  {4,  5},   // Base
  {6,  7},   // Shoulder
  {15, 16},  // Elbow
  {17, 18},  // Wrist
  {10, 11}   // End Effector
};

// ── No Calibration Mapping (Direct Voltage) ───────────────────────────────────

// ── CRC-8 ─────────────────────────────────────────────────────────────────────
uint8_t crc8(const uint8_t* data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++)
      crc = (crc & 0x80) ? (crc << 1) ^ 0x07 : (crc << 1);
  }
  return crc;
}

// ── Shared state ──────────────────────────────────────────────────────────────
float   jointVoltages[4]  = {0};
float   jointSetpoints[4] = {0};
int16_t motorSpeeds[5]    = {0};

struct PIDParams {
  float kp, ki, kd;
  float ff_stiction;
  float deadband;
  float filter_n;
  bool  enabled;
  float maxLimit;
};
PIDParams pidParams[4] = {
  {0, 0, 0, 0, 0, 0, false, 255.0f},
  {0, 0, 0, 0, 0, 0, false, 255.0f},
  {0, 0, 0, 0, 0, 0, false, 255.0f},
  {0, 0, 0, 0, 0, 0, false, 255.0f},
};

float pidIntegral[4]  = {0};
float pidPrevError[4] = {0};
float pidPrevDTerm[4] = {0};
const float PID_DT    = 0.008f;
const float PID_OUTMAX = 255.0f;

// TWO separate mutexes — sensor and command never block each other
SemaphoreHandle_t sensorMutex;
SemaphoreHandle_t commandMutex;

// ── TASK 1: Sensors ───────────────────────────────────────────────────────────
// ── TASK 1: Sensors ───────────────────────────────────────────────────────────
void taskSendSensors(void* pv) {
  // NEW SIZE: 30 bytes (1 sync + 16 angles + 4 time + 8 pwm + 1 crc)
  uint8_t tx[30];
  tx[0] = 0xBB;

  while (true) {
    // Read 4 ADC channels with settling delay to prevent stale reads.
    // The ADS1115 needs time to clear its OS (conversion-start) bit after
    // each config write; without this gap the library can poll too fast
    // and return the previous conversion's result.
    int16_t raw[4];
    raw[0] = adsMain.readADC_SingleEnded(0); delayMicroseconds(50);
    raw[1] = adsMain.readADC_SingleEnded(1); delayMicroseconds(50);
    raw[2] = adsMain.readADC_SingleEnded(2); delayMicroseconds(50);
    raw[3] = adsMain.readADC_SingleEnded(3);

    // Timestamp AFTER all reads so it reflects actual measurement time
    uint32_t ts = (uint32_t)micros();

    float voltages[4];
    static float filtered_voltages[4] = {-1.0f, -1.0f, -1.0f, -1.0f};
    const float EMA_ALPHA = 1.0f; // EMA factor (1.0 = raw, 0.1 = heavy smooth)

    for (int i = 0; i < 4; i++) {
      float current_v = ((float)raw[i] / 16384.0f) * 3.3f;
      
      if (filtered_voltages[i] < 0.0f) {
        filtered_voltages[i] = current_v; // Initialize on first reading
      } else {
        // EMA Equation: New = (Alpha * Raw) + ((1 - Alpha) * Old)
        filtered_voltages[i] = (EMA_ALPHA * current_v) + ((1.0f - EMA_ALPHA) * filtered_voltages[i]);
      }
      voltages[i] = filtered_voltages[i];
    }


    // Write to shared sensor buffer
    if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
      memcpy(jointVoltages, voltages, sizeof(voltages));
      xSemaphoreGive(sensorMutex);
    }

    // --- NEW: Grab current PWM speeds ---
    int16_t current_pwms[4] = {0, 0, 0, 0};
    if (xSemaphoreTake(commandMutex, pdMS_TO_TICKS(1)) == pdTRUE) {
      memcpy(current_pwms, motorSpeeds, 8); // Copy first 4 joints (8 bytes)
      xSemaphoreGive(commandMutex);
    }

    // Send to MATLAB
    memcpy(&tx[1],  &voltages[0], 4);
    memcpy(&tx[5],  &voltages[1], 4);
    memcpy(&tx[9],  &voltages[2], 4);
    memcpy(&tx[13], &voltages[3], 4);
    memcpy(&tx[17], &ts,        4);
    memcpy(&tx[21], current_pwms, 8); // <-- New PWM payload
    tx[29] = crc8(&tx[1], 28);        // <-- Updated CRC length
    Serial.write(tx, 30);             // <-- Updated total packet length

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

// ── TASK 2: Receive commands ──────────────────────────────────────────────────
// UNIFIED Protocol: [0xAA] [Mode] [29 bytes Payload] [1 byte CRC] = 32 bytes total
void taskReceiveCommands(void* pv) {
  while (true) {
    // Wait for sync byte
    if (Serial.available() < 32) {
      vTaskDelay(pdMS_TO_TICKS(2));
      continue;
    }

    if (Serial.peek() != 0xAA) {
      Serial.read();  // discard non-sync byte
      vTaskDelay(pdMS_TO_TICKS(1));
      continue;
    }

    Serial.read();  // consume 0xAA
    uint8_t mode = Serial.read();

    uint8_t buf[30];
    Serial.readBytes(buf, 30);

    // Verify CRC
    uint8_t crcPayload[30];
    crcPayload[0] = mode;
    memcpy(&crcPayload[1], buf, 29);
    
    if (crc8(crcPayload, 30) != buf[29]) {
      continue; // CRC failed
    }

    // ── DATA MODE ────────────────────────────────────────────────────────────
    if (mode == 0x00) {
      int16_t* s = (int16_t*)buf;
      if (xSemaphoreTake(commandMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        // Disable PID — ESP32 passes MATLAB PWM directly to motors
        for (int i = 0; i < 4; i++) pidParams[i].enabled = false;
        // Updated protocol: MATLAB sends [grip, wrist, elbow, shoulder, base]
        // Convert signs on ESP32 so positive MATLAB command -> positive voltage change
        motorSpeeds[0] = s[4];   // Base
        motorSpeeds[1] = s[3];  // Shoulder (flipped so positive cmd -> positive V change)
        motorSpeeds[2] = s[2];   // Elbow
        motorSpeeds[3] = s[1];  // Wrist (flipped so positive cmd -> positive V change)
        motorSpeeds[4] = s[0];   // Grip
        xSemaphoreGive(commandMutex);
      }

    } else if (mode == 0x01) {
      uint8_t joint_idx = buf[0];
      if (joint_idx < 4) {
        float sp, kp, ki, kd, ff, db, filter_n;
        memcpy(&sp,       &buf[1],  4);
        memcpy(&kp,       &buf[5],  4);
        memcpy(&ki,       &buf[9],  4);
        memcpy(&kd,       &buf[13], 4);
        memcpy(&ff,       &buf[17], 4);
        memcpy(&db,       &buf[21], 4);
        memcpy(&filter_n, &buf[25], 4);

        if (xSemaphoreTake(commandMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
          if (fabsf(sp - jointSetpoints[joint_idx]) > 0.01f) {
            pidIntegral[joint_idx]  = 0;
            pidPrevError[joint_idx] = 0;
            pidPrevDTerm[joint_idx] = 0; // Reset derivative state
          }
          jointSetpoints[joint_idx]    = sp;
          pidParams[joint_idx].kp      = kp;
          pidParams[joint_idx].ki      = ki;
          pidParams[joint_idx].kd      = kd;
          pidParams[joint_idx].ff_stiction = ff;
          pidParams[joint_idx].deadband    = db;
          pidParams[joint_idx].filter_n    = filter_n;
          pidParams[joint_idx].enabled = true;
          xSemaphoreGive(commandMutex);
        }
      }
    }
  }
}

// ── TASK 3: PID ───────────────────────────────────────────────────────────────
void taskPID(void* pv) {
  // Joint Directions (1.0f for normal, -1.0f for reversed)
  // Shoulder has negative TF AND reversed motor wiring → -1.0f. Since sensor is flipped, we treat it as 1.0f.
  // Elbow has negative TF but normal motor wiring → 1.0f
  const float JOINT_DIR[4]   = {1.0f, 1.0f, 1.0f, 1.0f};

  while (true) {
    // 1. Read voltages (sensorMutex only)
    float voltages[4];
    if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      memcpy(voltages, jointVoltages, sizeof(voltages));
      xSemaphoreGive(sensorMutex);
    }

    // 2. Read setpoints+params, write motorSpeeds (commandMutex only — ONE lock)
    if (xSemaphoreTake(commandMutex, pdMS_TO_TICKS(5)) == pdTRUE) {

      for (int i = 0; i < 4; i++) {
        if (!pidParams[i].enabled) continue;

        // Calculate error and instantly correct the physical direction
        float error = JOINT_DIR[i] * (jointSetpoints[i] - voltages[i]);

        // --- NEW: DEADBAND LOGIC (Dynamic from MATLAB) ---
        if (abs(error) < pidParams[i].deadband) {
            // We are "close enough". Stop fighting to prevent hunting.
            pidIntegral[i]  = 0.0f; // Clear windup so it doesn't jump when it exits deadband
            pidPrevError[i] = 0.0f; 
            motorSpeeds[i]  = 0;    // Cut motor power entirely
        } else {
            // --- SIMULINK-MATCHED PID WITH BACK-CALCULATION ANTI-WINDUP ---
            // This exactly replicates the Simulink PID Controller block with:
            //   - Output limits: [-255, 255]
            //   - Anti-windup: back-calculation, Kb = 1.0
            
            // --- FILTERED DERIVATIVE TERM ---
            float filter_coef = pidParams[i].filter_n;
            float deriv_new;
            if (filter_coef > 0.0001f) {
                // Discrete filter formula (Backward Euler approximation):
                // D_k = (Kd * N * (E_k - E_k-1) + D_k-1) / (1 + N * Ts)
                deriv_new = (pidParams[i].kd * filter_coef * (error - pidPrevError[i]) + pidPrevDTerm[i]) / (1.0f + filter_coef * PID_DT);
            } else {
                // Pure derivative if N is 0
                deriv_new = pidParams[i].kd * (error - pidPrevError[i]) / PID_DT;
            }
            pidPrevDTerm[i] = deriv_new;
            pidPrevError[i] = error;

            // 1. Compute P, I, D terms (all in VOLTS domain — matches Simulink)
            float p_term = pidParams[i].kp * error;
            float i_term = pidIntegral[i];
            float d_term = deriv_new; // kd is already multiplied inside deriv_new

            // 2. Compute Raw Output in VOLTS (matches Simulink P(s) block output)
            float u_raw = (p_term + i_term + d_term);

            // 3. Add stiction feedforward (in VOLTS)
            float stiction_scale = min(1.0f, fabsf(error) / 0.05f); // fades to 0 within ~5.5°
            u_raw += stiction_scale * ((error >= 0) ? pidParams[i].ff_stiction : -pidParams[i].ff_stiction);

            // 4. Saturate to ±15V (matches Simulink Saturation block)
            float u_sat = constrain(u_raw, -15.0f, 15.0f);

            // 5. CLAMPING ANTI-WINDUP (Prevents Integrator Poisoning)
            if (pidParams[i].ki > 0.0001f) {
                bool is_sat = (u_raw > 15.0f && error > 0.0f) || (u_raw < -15.0f && error < 0.0f);
                if (!is_sat) {
                    pidIntegral[i] += pidParams[i].ki * error * PID_DT;
                }
            } else {
                pidIntegral[i] = 0.0f;
            }

            // 6. Convert Volts → PWM for motor driver (15V = 255 PWM)
            motorSpeeds[i] = (int16_t)(u_sat * (255.0f / 15.0f));
        }
      }

      xSemaphoreGive(commandMutex);  
    }

    vTaskDelay(pdMS_TO_TICKS(8));  // 125 Hz
  }
}
// ── TASK 4: Drive motors ──────────────────────────────────────────────────────
void taskDriveMotors(void* pv) {
  int16_t local[5];
  while (true) {
    if (xSemaphoreTake(commandMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
      memcpy(local, motorSpeeds, sizeof(local));
      xSemaphoreGive(commandMutex);
    }

    for (int j = 0; j < 5; j++) {
      int16_t pwm = constrain(local[j], -255, 255);
      
      // INVERSION: Shoulder (1), Elbow (2), Wrist (3) motor direction is flipped relative to sensor
      if (j == 1 || j == 2 || j == 3) pwm = -pwm; 

      int rpwmPin = MOTORS[j][0];
      int lpwmPin = MOTORS[j][1];

      if (pwm > 0) {
        // LPWM pin must be LOW
        ledcDetach(lpwmPin);
        pinMode(lpwmPin, OUTPUT);
        digitalWrite(lpwmPin, LOW);

        // RPWM pin gets PWM
        ledcAttach(rpwmPin, 20000, 8); // 20kHz, 8-bit
        ledcWrite(rpwmPin, pwm);
      } else if (pwm < 0) {
        // RPWM pin must be LOW
        ledcDetach(rpwmPin);
        pinMode(rpwmPin, OUTPUT);
        digitalWrite(rpwmPin, LOW);

        // LPWM pin gets PWM
        ledcAttach(lpwmPin, 20000, 8); // 20kHz, 8-bit
        ledcWrite(lpwmPin, abs(pwm));
      } else {
        // Both pins must be LOW
        ledcDetach(rpwmPin);
        pinMode(rpwmPin, OUTPUT);
        digitalWrite(rpwmPin, LOW);

        ledcDetach(lpwmPin);
        pinMode(lpwmPin, OUTPUT);
        digitalWrite(lpwmPin, LOW);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ── Setup ─────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(500000);
  Wire.begin(8, 9);
  Wire.setClock(400000);

  if (!adsMain.begin(0x48, &Wire)) {
    pinMode(38, OUTPUT);
    while (1) { digitalWrite(38, !digitalRead(38)); delay(100); }
  }
  adsMain.setDataRate(RATE_ADS1115_860SPS);

  pinMode(MASTER_ENABLE_PIN, OUTPUT);
  digitalWrite(MASTER_ENABLE_PIN, HIGH);

  for (int i = 0; i < 5; i++) {
    pinMode(MOTORS[i][0], OUTPUT);
    pinMode(MOTORS[i][1], OUTPUT);
    digitalWrite(MOTORS[i][0], LOW);
    digitalWrite(MOTORS[i][1], LOW);
  }

  sensorMutex  = xSemaphoreCreateMutex();
  commandMutex = xSemaphoreCreateMutex();

  xTaskCreatePinnedToCore(taskSendSensors,    "SensTX", 4096, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(taskReceiveCommands,"CmdRX",  4096, NULL, 3, NULL, 0);
  xTaskCreatePinnedToCore(taskDriveMotors,    "MtrDRV", 2048, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(taskPID,            "PID",    4096, NULL, 3, NULL, 1);
}

void loop() { vTaskDelay(portMAX_DELAY); }