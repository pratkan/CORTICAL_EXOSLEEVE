/*
 * CORTICAL EXOSLEEVE — Deterministic Peak-and-Hold Solenoid Driver & HIL Logger
 * Target: ESP32-S3 -> PN2222A Inverting Gate Driver -> IRLZ44N -> 2W025-08-NO (24V Boost)
 *
 * IMPORTANT GATE LOGIC NOTE:
 * If your PN2222A stage is inverting (ESP32 HIGH pulls MOSFET Gate LOW):
 *   set INVERTING_DRIVER = true  (Safe boot: GPIO HIGH = Valve OPEN / 0 W)
 * If non-inverting (ESP32 HIGH drives MOSFET Gate HIGH):
 *   set INVERTING_DRIVER = false (Safe boot: GPIO LOW  = Valve OPEN / 0 W)
 * Verify with multimeter on IRLZ44N Gate BEFORE connecting 24V solenoid!
 */

#include <Arduino.h>

// -------- HARDWARE PIN & PROFILE CONFIGURATION --------
static constexpr int PIN_VALVE_PWM     = 4;       // Confirm against your soldered PCB netlist
static constexpr int PIN_TRIGGER_BTN   = 0;       // Boot button or external microswitch (active LOW)
static constexpr int PIN_SHUNT_ADC     = 5;       // Optional current-sense / inflection tap
static constexpr bool INVERTING_DRIVER = false;   // Set true if PN2222A inverts MOSFET gate

static constexpr uint32_t PWM_FREQ_HZ  = 20000;   // 20 kHz (inaudible, crisp IRLZ44N switching)
static constexpr uint8_t  PWM_RES_BITS = 10;      // 0..1023 resolution
static constexpr uint32_t PWM_MAX      = (1U << PWM_RES_BITS) - 1U;

static constexpr uint32_t KICK_MS      = 15;      // 24V full kick (100% duty) -> <8.5 ms closure
static constexpr float    HOLD_DUTY    = 0.38f;   // 38% duty -> ~9.1V eff / ~3.7W safe hold
static constexpr uint32_t MAX_HOLD_MS  = 15000;   // 15 s hard thermal watchdog

enum ValveState { STATE_FREE_0W, STATE_KICK_24V, STATE_HOLD_PWM };
static ValveState state = STATE_FREE_0W;
static uint64_t t_lock_start_us = 0;
static uint32_t lock_duration_ms = 2000;
static uint32_t trial_counter = 0;

void applyDuty(float duty01) {
  duty01 = constrain(duty01, 0.0f, 1.0f);
  float hwDuty = INVERTING_DRIVER ? (1.0f - duty01) : duty01;
  uint32_t counts = (uint32_t)(hwDuty * PWM_MAX + 0.5f);
  ledcWrite(PIN_VALVE_PWM, counts);
}

void releaseValve(const char* reason) {
  applyDuty(0.0f);
  if (state != STATE_FREE_0W) {
    uint64_t held_us = esp_timer_get_time() - t_lock_start_us;
    Serial.printf("{\"event\":\"RELEASE\",\"trial\":%lu,\"held_ms\":%.2f,\"reason\":\"%s\"}\n",
                  (unsigned long)trial_counter, held_us / 1000.0, reason);
  }
  state = STATE_FREE_0W;
}

void triggerLock(uint32_t duration_ms) {
  trial_counter++;
  lock_duration_ms = min(duration_ms, MAX_HOLD_MS);
  t_lock_start_us = esp_timer_get_time();
  state = STATE_KICK_24V;
  applyDuty(1.0f);  // 24V full slam

  Serial.printf("{\"event\":\"LOCK_START\",\"trial\":%lu,\"kick_ms\":%lu,\"hold_duty\":%.2f,\"max_ms\":%lu}\n",
                (unsigned long)trial_counter, (unsigned long)KICK_MS, HOLD_DUTY, (unsigned long)lock_duration_ms);
}

void sampleCurrentDipTrace() {
  // High-rate 15 ms ADC burst (approx 200 us/sample) to capture plunger-closure current inflection
  Serial.print("{\"event\":\"COIL_TRACE_MV\",\"samples\":[");
  for (int k = 0; k < 75; k++) {
    int mv = analogReadMilliVolts(PIN_SHUNT_ADC);
    Serial.print(mv);
    if (k < 74) Serial.print(",");
    delayMicroseconds(200);
  }
  Serial.println("]}");
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_TRIGGER_BTN, INPUT_PULLUP);
  analogReadResolution(12);

  // ESP32 Arduino Core v3.x API (for v2.x swap to ledcSetup + ledcAttachPin)
  ledcAttach(PIN_VALVE_PWM, PWM_FREQ_HZ, PWM_RES_BITS);
  applyDuty(0.0f);  // Fail-safe open (0 W)

  delay(400);
  Serial.println("{\"status\":\"READY\",\"fw\":\"CORTICAL_EXOSLEEVE_HIL_V1\",\"cmds\":\"L=2s Lock | H=10s Static Load | P=Pulse+Trace | X=Release\"}");
}

void loop() {
  uint64_t now_us = esp_timer_get_time();

  // Deterministic Peak -> Hold -> Watchdog State Machine
  if (state == STATE_KICK_24V) {
    if ((now_us - t_lock_start_us) >= (uint64_t)KICK_MS * 1000ULL) {
      applyDuty(HOLD_DUTY);
      state = STATE_HOLD_PWM;
      Serial.printf("{\"event\":\"HOLD_ENGAGED\",\"trial\":%lu,\"elapsed_ms\":%.2f,\"duty\":%.2f}\n",
                    (unsigned long)trial_counter, (now_us - t_lock_start_us) / 1000.0, HOLD_DUTY);
    }
  } else if (state == STATE_HOLD_PWM) {
    if ((now_us - t_lock_start_us) >= (uint64_t)lock_duration_ms * 1000ULL) {
      releaseValve("TIMER_OR_THERMAL_GUARD");
    }
  }

  // Serial Bench Commands
  if (Serial.available()) {
    char cmd = toupper(Serial.read());
    if (cmd == 'L') triggerLock(2000);          // 2 s impact lock test
    else if (cmd == 'H') triggerLock(10000);    // 10 s 50 kg / 1000 N deadweight static hold
    else if (cmd == 'P') {                      // 500 ms lock + ADC current-dip capture
      triggerLock(500);
      sampleCurrentDipTrace();
    }
    else if (cmd == 'X') releaseValve("MANUAL_ESTOP");
  }

  // Hardware push-button trigger (debounced)
  if (digitalRead(PIN_TRIGGER_BTN) == LOW && state == STATE_FREE_0W) {
    triggerLock(3000);
    delay(250);
  }
}
