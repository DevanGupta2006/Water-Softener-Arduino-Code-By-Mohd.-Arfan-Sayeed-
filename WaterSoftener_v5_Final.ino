// ============================================================
//   MINIATURE WATER SOFTENER CONTROLLER — v5 FINAL
//   Hardware : ESP32 DevKit V1 (USB-C variant)
//   IDE      : Arduino IDE
//   Pump 1   : R385 Inlet Booster Pump  (flow-rate controlled)
//   Pump 2   : R385 Brine Pump          (pulse burst controlled)
//   TDS      : Generic TDS Meter V1.0   (analog, GPIO 35)
//
//   RELAY ASSIGNMENTS (ACTIVE-LOW: LOW=ON, HIGH=OFF):
//     Relay 1 GPIO 26 — Inlet Booster Pump   (Pump 1, raw water)
//     Relay 2 GPIO 27 — Service Outlet Valve (soft water out to tap)
//     Relay 3 GPIO 14 — Brine Pump           (Pump 2, pushes brine)
//     Relay 4 GPIO 12 — Drain Valve          (waste out)
//
//   TDS SENSOR WIRING:
//     Red wire  → 3.3V pin on ESP32
//     Black wire→ GND
//     Yellow wire → GPIO 35 (analog input only pin — safe, no damage risk)
//
//   REGENERATION SEQUENCE:
//     BACKWASH  — Triggered every 20L OR every 24 hours
//                 Fresh water forced backwards through resin
//                 Loosens and flushes debris out through drain
//
//     BRINE     — Triggered every 5L of softened water
//                 Pump pulses brine through resin at ~100-150ml/min
//                 Recharges resin with sodium ions
//
//     RINSE     — Always runs after brine flush
//                 Fresh water flushes leftover brine before tap use
//
//   NEOPIXEL COLORS:
//     Blue   = Service    Yellow = Backwash
//     Orange = Brine      Green  = Rinse     Red = Error
//
//   REQUIRED LIBRARIES (install via Arduino IDE Library Manager):
//     - LiquidCrystal_I2C  by johnrickman
//     - Adafruit NeoPixel  by Adafruit
//     - OneWire            by Paul Stoffregen
//     - DallasTemperature  by Miles Burton
// ============================================================


// ============================================================
// SECTION 1: INCLUDE LIBRARIES
// ============================================================

#include <Wire.h>               // I2C communication (used by LCD)
#include <LiquidCrystal_I2C.h> // Controls the 20x4 I2C LCD display
#include <Adafruit_NeoPixel.h> // Controls the NeoPixel LED strip
#include <OneWire.h>            // 1-Wire protocol (used by DS18B20)
#include <DallasTemperature.h> // Reads temperature from DS18B20


// ============================================================
// SECTION 2: PIN DEFINITIONS
// ============================================================

// --- Relay Pins ---
// ACTIVE-LOW relay module:
//   Writing LOW  = relay ON  = solenoid/pump ACTIVATES
//   Writing HIGH = relay OFF = solenoid/pump DEACTIVATES (safe default)
#define RELAY_INLET_PUMP      26  // Pump 1 (R385): Boosts raw water inlet flow
#define RELAY_SERVICE_OUTLET  27  // Solenoid Valve: Soft water out to tap
#define RELAY_BRINE_PUMP      14  // Pump 2 (R385): Pushes brine from tank into resin
#define RELAY_DRAIN           12  // Solenoid Valve: Drain/waste water outlet

// --- Sensor Pins ---
#define FLOW_SENSOR_PIN       34  // YF-S201: input-only pin, interrupt driven
#define TEMP_SENSOR_PIN        4  // DS18B20: needs 4.7k pull-up resistor to 3.3V
#define TDS_SENSOR_PIN        35  // TDS Meter V1.0: analog input only pin, yellow wire
#define ULTRASONIC_TRIG        5  // HC-SR04 trigger pin
#define ULTRASONIC_ECHO       18  // HC-SR04 echo pin (needs voltage divider 5V to 3.3V)

// --- NeoPixel Strip ---
#define NEOPIXEL_PIN          13  // Data pin (add 470 ohm resistor in series)
#define NEOPIXEL_COUNT        60  // Number of LEDs on your 1-meter strip

// --- LCD ---
// If screen stays blank, run I2C scanner — address may be 0x3F instead
#define LCD_I2C_ADDRESS     0x27


// ============================================================
// SECTION 3: TUNABLE SETTINGS
// Adjust these values to match your system behaviour
// ============================================================

// Brine flush triggers after this many litres softened
const float BRINE_TRIGGER_LITRES         = 5.0;

// Backwash triggers after this many litres processed since last backwash
const float BACKWASH_TRIGGER_LITRES      = 20.0;

// Backwash also triggers every 24 hours regardless of volume
// 86400000UL = 24 hours in milliseconds
const unsigned long BACKWASH_INTERVAL_MS = 86400000UL;

// Minimum brine level in cm — below this triggers ERROR state
const float BRINE_MIN_LEVEL_CM           = 5.0;

// YF-S201 generates ~450 pulses per litre — calibrate by measuring 1L
const float PULSES_PER_LITRE             = 450.0;

// How often to read DS18B20 temperature sensor
const unsigned long TEMP_READ_INTERVAL_MS = 5000; // Every 5 seconds

// How long each regeneration stage runs
const unsigned long BACKWASH_DURATION_MS = 20000; // 20 seconds
const unsigned long BRINE_DURATION_MS    = 30000; // 30 seconds
const unsigned long RINSE_DURATION_MS    = 20000; // 20 seconds

// Pump pulse burst settings
// R385 runs at 1000-3000ml/min at full speed — too fast for brine contact
// Pulsing ON/OFF achieves ~100-150ml/min effective flow rate
const unsigned long PUMP_ON_TIME_MS      = 2000;  // Pump ON for 2 seconds
const unsigned long PUMP_OFF_TIME_MS     = 18000; // Pump OFF for 18 seconds

// --- Inlet Booster Pump (Pump 1) Flow Thresholds ---
// If flow rate drops BELOW minFlowRate, booster pump turns ON
// Pump stays ON until flow rises ABOVE pumpOffFlowRate (hysteresis)
// Hysteresis prevents rapid ON/OFF switching (relay chatter)
const float MIN_FLOW_RATE_LPM    = 0.5; // L/min — pump turns ON below this
const float PUMP_OFF_FLOW_RATE   = 0.8; // L/min — pump turns OFF above this

// How often to calculate the current flow rate (in milliseconds)
// Shorter = more responsive but noisier reading
const unsigned long FLOW_CALC_INTERVAL_MS = 1000; // Recalculate every 1 second

// --- TDS Sensor Calibration ---
// ESP32 ADC reference voltage is 3.3V, 12-bit resolution = 0 to 4095
// TDS formula converts raw ADC reading to Parts Per Million (PPM)
// VREF: the voltage your TDS module is powered from (3.3V on ESP32)
// TDS_FACTOR: calibration multiplier — 0.5 is standard for this module
// Soft water target: below 100 PPM
// Hard water typical: 200-400 PPM
const float TDS_VREF          = 3.3;   // Volts — matches ESP32 3.3V rail
const float TDS_FACTOR        = 0.5;   // Standard calibration factor for TDS V1.0
const int   TDS_ADC_RANGE     = 4096;  // ESP32 ADC is 12-bit (0 to 4095)
const unsigned long TDS_READ_INTERVAL_MS = 2000; // Read TDS every 2 seconds


// ============================================================
// SECTION 4: OBJECT DECLARATIONS
// ============================================================

LiquidCrystal_I2C lcd(LCD_I2C_ADDRESS, 20, 4); // 20 columns, 4 rows
Adafruit_NeoPixel strip(NEOPIXEL_COUNT, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);
OneWire oneWire(TEMP_SENSOR_PIN);
DallasTemperature tempSensors(&oneWire);


// ============================================================
// SECTION 5: GLOBAL VARIABLES
// ============================================================

// --- State Machine ---
// Tracks which operating mode the system is currently in
enum SystemState {
  STATE_SERVICE,   // Normal softening — hard water in, soft water out
  STATE_BACKWASH,  // Flushing debris backwards through resin
  STATE_BRINE,     // Pumping brine to recharge resin
  STATE_RINSE,     // Flushing leftover brine before returning to service
  STATE_ERROR      // Something wrong — all valves closed, system halted
};
SystemState currentState = STATE_SERVICE;

// --- Condition Flags ---
// Set to true when a condition is met, cleared after action completes
// backwashNeeded: true when 20L reached OR 24hrs passed
// brineNeeded:    true when 5L softened since last brine flush
bool backwashNeeded = false;
bool brineNeeded    = false;

// --- Flow Sensor ---
// 'volatile' means this variable can change anytime via interrupt
// Without volatile, compiler may incorrectly optimise it away
volatile unsigned long flowPulseCount  = 0;
float totalLitresProcessed             = 0.0; // Lifetime total
float litresSinceLastRegen             = 0.0; // Resets after each brine+rinse
float litresSinceLastBackwash          = 0.0; // Resets after each backwash

// --- Timing ---
unsigned long stageStartTime           = 0; // When current stage started
unsigned long lastBackwashTime         = 0; // Timestamp of last completed backwash
unsigned long lastTempReadTime         = 0; // Timestamp of last temperature read
unsigned long pumpLastToggleTime       = 0; // Timestamp of last pump ON/OFF toggle
bool pumpPulseState                    = false; // true = pump currently ON in pulse cycle

// --- Sensor Readings ---
float currentTemperatureC              = 0.0;
float brineLevelCm                     = 0.0;
float tdsPpm                           = 0.0; // TDS reading in Parts Per Million

// --- TDS Timing ---
unsigned long lastTdsReadTime          = 0; // Timestamp of last TDS read

// --- Inlet Booster Pump (Pump 1) State ---
// inletPumpActive: true = pump currently running to boost inlet flow
// Controlled by hysteresis — ON below 0.5 L/min, OFF above 0.8 L/min
bool inletPumpActive                   = false;

// --- Real-time Flow Rate Calculation ---
// currentFlowRateLPM = litres per minute calculated every FLOW_CALC_INTERVAL_MS
// We store a snapshot of pulse count each interval to calculate delta
float currentFlowRateLPM               = 0.0;
unsigned long lastFlowCalcTime         = 0;
unsigned long lastFlowPulseSnapshot    = 0; // Pulse count at last calculation


// ============================================================
// SECTION 6: INTERRUPT SERVICE ROUTINE — Flow Sensor
// Called automatically every time flow sensor sends a pulse
// Each pulse = a small amount of water passing through
// Keep this function SHORT — no delays or Serial.print here
// ============================================================
void IRAM_ATTR onFlowPulse() {
  flowPulseCount++; // IRAM_ATTR stores this in fast RAM for reliability
}


// ============================================================
// SECTION 7: VALVE AND PUMP CONTROL
// ============================================================

// openValve  — LOW activates relay, solenoid opens, water flows
// closeValve — HIGH deactivates relay, solenoid closes, water stops
void openValve(int relayPin)  { digitalWrite(relayPin, LOW);  }
void closeValve(int relayPin) { digitalWrite(relayPin, HIGH); }

// Safety function — closes all valves and both pumps at once
// Called at every state transition and on ERROR
void closeAllValves() {
  closeValve(RELAY_INLET_PUMP);
  closeValve(RELAY_SERVICE_OUTLET);
  closeValve(RELAY_BRINE_PUMP);
  closeValve(RELAY_DRAIN);
  inletPumpActive = false; // Reset booster pump flag on full close
}

// Pulse burst brine pump control (Pump 2)
// Call this repeatedly inside the brine stage loop
// Handles ON/OFF timing automatically without blocking the loop
void runPumpPulseBurst() {
  unsigned long now = millis();
  if (pumpPulseState) {
    // Pump is currently ON — turn it OFF after PUMP_ON_TIME_MS
    if (now - pumpLastToggleTime >= PUMP_ON_TIME_MS) {
      closeValve(RELAY_BRINE_PUMP);
      pumpPulseState = false;
      pumpLastToggleTime = now;
    }
  } else {
    // Pump is currently OFF — turn it ON after PUMP_OFF_TIME_MS
    if (now - pumpLastToggleTime >= PUMP_OFF_TIME_MS) {
      openValve(RELAY_BRINE_PUMP);
      pumpPulseState = true;
      pumpLastToggleTime = now;
    }
  }
}

// Reset brine pump to OFF — call when entering or leaving brine stage
void resetPumpPulse() {
  closeValve(RELAY_BRINE_PUMP);
  pumpPulseState = false;
  pumpLastToggleTime = millis();
}


// ============================================================
// SECTION 8: SENSOR FUNCTIONS
// ============================================================

// Convert flow pulses to litres and add to all three volume counters
// Uses noInterrupts() to safely copy the volatile variable
void updateFlowVolume() {
  noInterrupts();                              // Pause interrupts briefly
  unsigned long pulsesCopied = flowPulseCount; // Safely copy the count
  flowPulseCount = 0;                          // Reset for next cycle
  interrupts();                                // Re-enable immediately

  float litres               = pulsesCopied / PULSES_PER_LITRE;
  totalLitresProcessed      += litres;
  litresSinceLastRegen      += litres;
  litresSinceLastBackwash   += litres;
}

// Calculate real-time flow rate in Litres Per Minute
// Called every FLOW_CALC_INTERVAL_MS (1 second)
// Uses pulse delta since last calculation — more accurate than total average
void calculateFlowRate() {
  unsigned long now = millis();
  if (now - lastFlowCalcTime >= FLOW_CALC_INTERVAL_MS) {
    // Safely read current pulse count total
    noInterrupts();
    unsigned long currentTotal = flowPulseCount + (unsigned long)(totalLitresProcessed * PULSES_PER_LITRE);
    interrupts();

    // Pulses in the last interval
    unsigned long pulseDelta = currentTotal - lastFlowPulseSnapshot;
    lastFlowPulseSnapshot = currentTotal;

    // Convert pulses per interval to litres per minute
    // pulseDelta / PULSES_PER_LITRE = litres in interval
    // multiply by (60000 / interval_ms) to get per-minute rate
    float intervalSeconds = (now - lastFlowCalcTime) / 1000.0;
    currentFlowRateLPM = (pulseDelta / PULSES_PER_LITRE) / intervalSeconds * 60.0;

    lastFlowCalcTime = now;
  }
}

// Inlet Booster Pump (Pump 1) — Hysteresis Control
// Only called during STATE_SERVICE
// Turns ON when flow drops below MIN_FLOW_RATE_LPM (0.5 L/min)
// Turns OFF only when flow rises above PUMP_OFF_FLOW_RATE (0.8 L/min)
// This hysteresis gap prevents rapid relay switching (chatter)
// SAFETY: Never runs during BACKWASH, BRINE, RINSE, or ERROR
void controlInletBoosterPump() {
  if (!inletPumpActive) {
    // Pump is OFF — turn it ON if flow is too low
    if (currentFlowRateLPM < MIN_FLOW_RATE_LPM) {
      openValve(RELAY_INLET_PUMP);
      inletPumpActive = true;
      Serial.print(">> Inlet booster pump ON. Flow rate: ");
      Serial.print(currentFlowRateLPM);
      Serial.println(" L/min");
    }
  } else {
    // Pump is ON — turn it OFF only when flow recovers above hysteresis threshold
    if (currentFlowRateLPM >= PUMP_OFF_FLOW_RATE) {
      closeValve(RELAY_INLET_PUMP);
      inletPumpActive = false;
      Serial.print(">> Inlet booster pump OFF. Flow rate: ");
      Serial.print(currentFlowRateLPM);
      Serial.println(" L/min");
    }
  }
}

// Read temperature — rate limited so we don't slow the loop
void maybeReadTemperature() {
  if (millis() - lastTempReadTime >= TEMP_READ_INTERVAL_MS) {
    lastTempReadTime = millis();
    tempSensors.requestTemperatures();
    currentTemperatureC = tempSensors.getTempCByIndex(0);
  }
}

// Read brine tank level using HC-SR04 ultrasonic sensor
// Sends sound pulse, measures bounce-back time, converts to distance
float readBrineLevelCm() {
  digitalWrite(ULTRASONIC_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_TRIG, LOW);
  long duration = pulseIn(ULTRASONIC_ECHO, HIGH, 30000);
  return (duration / 2.0) * 0.0343;
}

// Read TDS sensor — Generic TDS Meter V1.0
// Rate limited to every TDS_READ_INTERVAL_MS (2 seconds)
// Takes 10 samples and averages them to reduce noise
// Converts raw ADC value to PPM using voltage and temperature compensation
// Temperature compensation improves accuracy (water conductivity changes with temp)
void maybeReadTDS() {
  if (millis() - lastTdsReadTime >= TDS_READ_INTERVAL_MS) {
    lastTdsReadTime = millis();

    // Take 10 ADC samples and average them to reduce noise
    int sampleCount = 10;
    long adcSum = 0;
    for (int i = 0; i < sampleCount; i++) {
      adcSum += analogRead(TDS_SENSOR_PIN);
      delay(10); // Small delay between samples
    }
    float adcAverage = adcSum / (float)sampleCount;

    // Convert averaged ADC reading to voltage
    // ADC range is 0-4095 for 3.3V on ESP32
    float voltage = adcAverage * TDS_VREF / TDS_ADC_RANGE;

    // Temperature compensation coefficient
    // Water conductivity increases ~2% per degree Celsius above 25C
    float compensationCoefficient = 1.0 + 0.02 * (currentTemperatureC - 25.0);

    // Apply temperature compensation to voltage
    float compensatedVoltage = voltage / compensationCoefficient;

    // Convert compensated voltage to TDS in PPM using standard formula
    // This formula is calibrated for the TDS V1.0 module
    tdsPpm = (133.42 * compensatedVoltage * compensatedVoltage * compensatedVoltage
             - 255.86 * compensatedVoltage * compensatedVoltage
             + 857.39 * compensatedVoltage) * TDS_FACTOR;

    // Clamp to zero — negative readings are noise, not real
    if (tdsPpm < 0) tdsPpm = 0;
  }
}


// ============================================================
// SECTION 9: CONDITION CHECKER AND DECISION MAKER
// checkConditions() — runs every loop in SERVICE mode
//   Sets backwashNeeded and brineNeeded flags when thresholds hit
// decideNextAction() — reads flags and starts the right stage
//   Backwash always has priority over brine
// ============================================================
void checkConditions() {
  // Backwash Condition A: Volume threshold reached
  if (litresSinceLastBackwash >= BACKWASH_TRIGGER_LITRES) {
    backwashNeeded = true;
    Serial.println(">> Backwash triggered by VOLUME (20L reached).");
  }
  // Backwash Condition B: 24 hours passed since last backwash
  if (millis() - lastBackwashTime >= BACKWASH_INTERVAL_MS) {
    backwashNeeded = true;
    Serial.println(">> Backwash triggered by TIMER (24hrs passed).");
  }
  // Brine Condition: softening capacity used up
  if (litresSinceLastRegen >= BRINE_TRIGGER_LITRES) {
    brineNeeded = true;
    Serial.println(">> Brine flush triggered (5L softened).");
  }
}

void decideNextAction() {
  if (backwashNeeded) {
    Serial.println(">> Starting BACKWASH.");
    closeAllValves();
    stageStartTime = millis();
    currentState = STATE_BACKWASH;
  } else if (brineNeeded) {
    brineLevelCm = readBrineLevelCm();
    if (brineLevelCm < BRINE_MIN_LEVEL_CM) {
      Serial.println("!! ERROR: Brine level too low!");
      currentState = STATE_ERROR;
    } else {
      Serial.println(">> Starting BRINE FLUSH.");
      closeAllValves();
      resetPumpPulse();
      stageStartTime = millis();
      currentState = STATE_BRINE;
    }
  }
}


// ============================================================
// SECTION 10: LCD DISPLAY
// Updates all 4 rows — called every 500ms to avoid flicker
// Row 0: Mode   Row 1: Volumes   Row 2: Temp   Row 3: Brine level
// ============================================================
void updateLCD() {
  lcd.clear();

  // Row 0: Current operating mode
  lcd.setCursor(0, 0);
  switch (currentState) {
    case STATE_SERVICE:  lcd.print("Mode: SERVICE       "); break;
    case STATE_BACKWASH: lcd.print("Mode: BACKWASH      "); break;
    case STATE_BRINE:    lcd.print("Mode: BRINE FLUSH   "); break;
    case STATE_RINSE:    lcd.print("Mode: RINSING       "); break;
    case STATE_ERROR:    lcd.print("Mode: ERROR!        "); break;
  }

  // Row 1: Flow rate + booster pump status | Brine volume counter
  // Shows 'P' indicator next to flow value when booster pump is active
  lcd.setCursor(0, 1);
  lcd.print("F:");
  lcd.print(currentFlowRateLPM, 1);
  lcd.print("L/m");
  if (inletPumpActive) {
    lcd.print(" P"); // 'P' = booster Pump active
  } else {
    lcd.print("  "); // Blank space when pump is off (keeps layout stable)
  }
  lcd.print(" B:");
  lcd.print(litresSinceLastRegen, 1);
  lcd.print("L ");

  // Row 2: Temperature and TDS reading side by side
  lcd.setCursor(0, 2);
  lcd.print("T:");
  lcd.print(currentTemperatureC, 1);
  lcd.print((char)223); // Degree symbol
  lcd.print("C ");
  lcd.print("TDS:");
  lcd.print((int)tdsPpm);
  lcd.print("ppm  ");

  // Row 3: Brine tank level from ultrasonic sensor
  lcd.setCursor(0, 3);
  lcd.print("Brine: ");
  lcd.print(brineLevelCm, 1);
  lcd.print(" cm         ");
}


// ============================================================
// SECTION 11: NEOPIXEL COLORS
// Visual status at a glance from across the room
// ============================================================
void setStripColor(uint32_t color) {
  for (int i = 0; i < strip.numPixels(); i++) {
    strip.setPixelColor(i, color);
  }
  strip.show(); // Push color data to the physical strip
}

void showServiceColor()  { setStripColor(strip.Color(0,   100, 255)); } // Blue
void showBackwashColor() { setStripColor(strip.Color(255, 255, 0));   } // Yellow
void showBrineColor()    { setStripColor(strip.Color(255, 165, 0));   } // Orange
void showRinseColor()    { setStripColor(strip.Color(0,   255, 0));   } // Green
void showErrorColor()    { setStripColor(strip.Color(255, 0,   0));   } // Red


// ============================================================
// SECTION 12: STATE FUNCTIONS
// ============================================================

// SERVICE MODE — Normal operation
// Raw water flows through resin via Pump 1 (inlet booster)
// Pump 1 activates automatically if flow drops below 0.5 L/min
// Pump 1 deactivates when flow recovers above 0.8 L/min (hysteresis)
// Checks conditions every loop and starts regeneration when needed
void runServiceMode() {
  // Outlet valve open — soft water exits to tap
  openValve(RELAY_SERVICE_OUTLET);
  // Brine pump and drain stay closed during service
  closeValve(RELAY_BRINE_PUMP);
  closeValve(RELAY_DRAIN);
  showServiceColor();

  // Control booster pump based on real-time flow rate
  // This is the only state where the inlet pump is allowed to run
  controlInletBoosterPump();

  checkConditions();   // Check if backwash or brine threshold reached
  decideNextAction();  // Start appropriate stage if flag is set
}

// BACKWASH MODE
// Triggered by: 20L processed OR 24 hours passed
// Water enters via inlet pump briefly then natural pressure takes over
// Outlet blocked — forces backwards flow through resin
// Loosens and flushes trapped debris out through drain
// SAFETY: Inlet booster pump forced OFF. Brine pump stays OFF.
// After done: goes to BRINE if also needed, else returns to SERVICE
void runBackwashMode() {
  showBackwashColor();
  closeValve(RELAY_INLET_PUMP);     // SAFETY: booster pump OFF during backwash
  inletPumpActive = false;           // Reset flag
  closeValve(RELAY_SERVICE_OUTLET); // Blocked — forces backwards flow through resin
  closeValve(RELAY_BRINE_PUMP);     // Brine pump OFF
  openValve(RELAY_DRAIN);           // Debris exits through drain

  unsigned long timeInStage = millis() - stageStartTime;

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 1000) {
    Serial.print("  Backwash... ");
    Serial.print((BACKWASH_DURATION_MS - timeInStage) / 1000);
    Serial.println("s remaining");
    lastPrint = millis();
  }

  if (timeInStage >= BACKWASH_DURATION_MS) {
    Serial.println(">> Backwash complete.");
    closeAllValves();
    backwashNeeded = false;
    litresSinceLastBackwash = 0.0;
    lastBackwashTime = millis();

    // Check if brine flush is also needed before returning
    if (brineNeeded) {
      brineLevelCm = readBrineLevelCm();
      if (brineLevelCm < BRINE_MIN_LEVEL_CM) {
        Serial.println("!! ERROR: Brine too low after backwash!");
        currentState = STATE_ERROR;
      } else {
        Serial.println(">> Proceeding to BRINE FLUSH.");
        resetPumpPulse();
        stageStartTime = millis();
        currentState = STATE_BRINE;
      }
    } else {
      Serial.println(">> Returning to SERVICE.");
      currentState = STATE_SERVICE;
    }
  }
}

// BRINE FLUSH MODE
// Triggered by: 5L softened since last brine flush
// Brine Pump (Pump 2) pulses ON(2s)/OFF(18s) pushing brine slowly through resin
// Brine recharges resin's ion exchange capacity
// Drain open — spent brine exits as waste
// SAFETY: Inlet booster pump (Pump 1) is forced OFF
//         Both pumps must NEVER run simultaneously — interlock enforced here
// After done: always goes to RINSE
void runBrineMode() {
  showBrineColor();
  closeValve(RELAY_INLET_PUMP);     // SAFETY INTERLOCK: Pump 1 OFF during brine
  inletPumpActive = false;           // Reset booster pump flag
  closeValve(RELAY_SERVICE_OUTLET); // No output to tap
  openValve(RELAY_DRAIN);           // Spent brine exits through drain
  runPumpPulseBurst();              // Brine pump (Pump 2) pulses for controlled flow

  unsigned long timeInStage = millis() - stageStartTime;

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 1000) {
    Serial.print("  Brine flush... ");
    Serial.print((BRINE_DURATION_MS - timeInStage) / 1000);
    Serial.print("s remaining | Pump: ");
    Serial.println(pumpPulseState ? "ON" : "OFF");
    lastPrint = millis();
  }

  if (timeInStage >= BRINE_DURATION_MS) {
    Serial.println(">> Brine flush complete. Starting RINSE.");
    closeAllValves();
    resetPumpPulse();
    stageStartTime = millis();
    currentState = STATE_RINSE;
  }
}

// RINSE MODE
// Always runs after brine flush
// Fresh water flushes all remaining brine out through drain
// Service outlet stays closed — no salty water reaches the tap
// SAFETY: Both pumps OFF during rinse — only natural water pressure used
// After done: resets brine counter, returns to SERVICE
void runRinseMode() {
  showRinseColor();
  closeValve(RELAY_INLET_PUMP);     // SAFETY: booster pump OFF during rinse
  inletPumpActive = false;           // Reset flag
  closeValve(RELAY_SERVICE_OUTLET); // Not to tap yet — still flushing
  closeValve(RELAY_BRINE_PUMP);     // Brine pump OFF
  openValve(RELAY_DRAIN);           // Rinse water exits through drain

  unsigned long timeInStage = millis() - stageStartTime;

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 1000) {
    Serial.print("  Rinsing... ");
    Serial.print((RINSE_DURATION_MS - timeInStage) / 1000);
    Serial.println("s remaining");
    lastPrint = millis();
  }

  if (timeInStage >= RINSE_DURATION_MS) {
    Serial.println(">> Rinse complete. Regeneration done! Returning to SERVICE.");
    closeAllValves();
    brineNeeded = false;
    litresSinceLastRegen = 0.0;
    currentState = STATE_SERVICE;
  }
}

// ERROR MODE
// Triggered when brine level too low to regenerate safely
// All valves closed — system fully halted until manual restart
void runErrorMode() {
  closeAllValves(); // Safety first
  showErrorColor(); // Red LEDs
  static unsigned long lastErrorPrint = 0;
  if (millis() - lastErrorPrint > 2000) {
    lastErrorPrint = millis();
    lcd.clear();
    lcd.setCursor(0, 0); lcd.print("!!! SYSTEM ERROR !!!");
    lcd.setCursor(0, 1); lcd.print("Low brine level.    ");
    lcd.setCursor(0, 2); lcd.print("Refill salt tank.   ");
    lcd.setCursor(0, 3); lcd.print("Restart to retry.   ");
    Serial.println("!! SYSTEM HALTED: Refill brine tank and restart.");
  }
}


// ============================================================
// SECTION 13: PLACEHOLDER STUBS FOR FUTURE HARDWARE
// ============================================================

// TDS sensor is now fully implemented in maybeReadTDS() above (Section 8)
// Brine Pump 2 controlled via RELAY_BRINE_PUMP (GPIO 14) pulse burst functions

// Brine Pump 2 is controlled directly via RELAY_BRINE_PUMP (GPIO 14)
// using the pulse burst functions above — no additional stub needed


// ============================================================
// SECTION 14: SETUP — Runs ONCE when ESP32 powers on
// ============================================================
void setup() {
  Serial.begin(115200);
  Serial.println("=== Water Softener Controller FINAL Starting ===");

  // Initialize all relay pins
  // Write HIGH immediately — keeps ALL valves CLOSED during boot
  // Critical: never let valves open randomly on power-up
  pinMode(RELAY_INLET_PUMP,     OUTPUT); digitalWrite(RELAY_INLET_PUMP,     HIGH);
  pinMode(RELAY_SERVICE_OUTLET, OUTPUT); digitalWrite(RELAY_SERVICE_OUTLET, HIGH);
  pinMode(RELAY_BRINE_PUMP,     OUTPUT); digitalWrite(RELAY_BRINE_PUMP,     HIGH);
  pinMode(RELAY_DRAIN,          OUTPUT); digitalWrite(RELAY_DRAIN,          HIGH);
  Serial.println("  Relay pins initialized (all valves CLOSED).");

  // Flow sensor — INPUT_PULLUP stabilises signal line
  // Interrupt fires on every RISING edge (each pulse from sensor wheel)
  pinMode(FLOW_SENSOR_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(FLOW_SENSOR_PIN), onFlowPulse, RISING);
  Serial.println("  Flow sensor interrupt attached.");

  // TDS sensor — analog input only, no special setup needed
  // GPIO 35 is input-only on ESP32 — safe for analog signals
  pinMode(TDS_SENSOR_PIN, INPUT);
  Serial.println("  TDS sensor pin ready.");

  // Ultrasonic sensor pins
  pinMode(ULTRASONIC_TRIG, OUTPUT);
  pinMode(ULTRASONIC_ECHO, INPUT);
  Serial.println("  Ultrasonic sensor ready.");

  // DS18B20 temperature sensor
  tempSensors.begin();
  Serial.println("  Temperature sensor ready.");

  // LCD — init() prepares the display, backlight() turns on the light
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0); lcd.print("Water Softener v5.0 ");
  lcd.setCursor(0, 1); lcd.print("  Initializing...   ");
  Serial.println("  LCD ready.");

  // NeoPixel — begin() sets up the pin
  // setBrightness(80) = ~31% — reasonable for indoor visibility
  strip.begin();
  strip.setBrightness(80);
  strip.show(); // Initialize all pixels to OFF
  showServiceColor();
  Serial.println("  NeoPixel ready.");

  // Start 24-hour backwash timer from boot
  lastBackwashTime = millis();

  delay(2000); // Show initializing message before entering loop
  Serial.println("=== Setup complete. Entering main loop. ===");
}


// ============================================================
// SECTION 15: LOOP — Runs CONTINUOUSLY after setup()
// Every iteration:
//   1. Read all sensors
//   2. Run current state function
//   3. Update LCD every 500ms
// ============================================================
void loop() {
  // Step 1: Update sensor readings every loop
  updateFlowVolume();      // Convert flow pulses to litres
  calculateFlowRate();     // Calculate real-time L/min for booster pump control
  maybeReadTemperature();  // Read DS18B20 (rate limited to every 5s)
  maybeReadTDS();          // Read TDS sensor (rate limited to every 2s)

  // Read brine level every 3 seconds (ultrasonic sensor needs time)
  static unsigned long lastBrineRead = 0;
  if (millis() - lastBrineRead > 3000) {
    brineLevelCm = readBrineLevelCm();
    lastBrineRead = millis();
  }

  // Step 2: Run whichever state the system is currently in
  switch (currentState) {
    case STATE_SERVICE:  runServiceMode();  break;
    case STATE_BACKWASH: runBackwashMode(); break;
    case STATE_BRINE:    runBrineMode();    break;
    case STATE_RINSE:    runRinseMode();    break;
    case STATE_ERROR:    runErrorMode();    break;
  }

  // Step 3: Update LCD every 500ms — faster causes flicker
  static unsigned long lastDisplayUpdate = 0;
  if (millis() - lastDisplayUpdate > 500) {
    updateLCD();
    lastDisplayUpdate = millis();
  }

  // 50ms delay lets ESP32 background tasks run (watchdog timer etc)
  delay(50);
}

// ============================================================
// END OF SKETCH
// ============================================================
