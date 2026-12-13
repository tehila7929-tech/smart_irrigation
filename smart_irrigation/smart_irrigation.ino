/*
 * Smart irrigation - Freenove control board (ATmega328P, Uno compatible)
 *
 * Libraries (Library Manager):
 *   - DHT sensor library (Adafruit) + Adafruit Unified Sensor
 *   - LiquidCrystal I2C (Frank de Brabander)
 *
 * Compiled with avr-gcc for ATmega328P (Arduino Uno core) with no errors.
 * Not tested on real hardware: verify the LCD I2C address (0x27 or 0x3F).
 *
 * Soil moisture is SIMULATED by a potentiometer: one end to D12, the other end to GND,
 * wiper (middle leg) to A0. D12 powers the pot only while measuring.
 * Higher voltage at A0 = wetter soil. The pump is simulated by the blue LED / DC motor.
 *
 * LED = system state:  GREEN = normal (MONITOR, SOAK)
 *                      BLUE  = watering (WATERING, MANUAL)
 *                      RED   = fault (FAULT)
 */

#include <Arduino.h>
#include <avr/pgmspace.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <DHT.h>

// =====================================================================
// Hardware configuration (pins and constants)
// =====================================================================
constexpr uint8_t PIN_BUTTON     = 2;   // INT0, INPUT_PULLUP, button to GND
constexpr uint8_t PIN_BUZZER     = 3;   // active buzzer
constexpr uint8_t PIN_DHT        = 4;
constexpr uint8_t PIN_PUMP_EN    = 5;   // L293D enable (PWM)
constexpr uint8_t PIN_PUMP_IN1   = 7;
constexpr uint8_t PIN_PUMP_IN2   = 8;
constexpr uint8_t PIN_LED_RED    = 9;
constexpr uint8_t PIN_LED_GREEN  = 10;
constexpr uint8_t PIN_LED_BLUE   = 11;
constexpr uint8_t PIN_SOIL_POWER = 12;  // = PB4, probe is powered only while measuring
constexpr uint8_t PIN_SOIL_ADC   = A0;
constexpr uint8_t PIN_POT        = A1;
constexpr uint8_t PIN_LDR        = A2;

constexpr uint8_t  LCD_ADDR      = 0x27;
constexpr uint8_t  PUMP_SPEED    = 200;      // PWM 0..255

// Timing (demo scale. In a real system the soak time would be minutes)
constexpr uint32_t SOIL_PERIOD_MS  = 1000;
constexpr uint32_t DHT_PERIOD_MS   = 2000;
constexpr uint32_t POT_PERIOD_MS   = 100;
constexpr uint32_t LCD_PERIOD_MS   = 500;
constexpr uint32_t REPORT_PERIOD_MS = 5000;
constexpr uint32_t PULSE_MS        = 2000;   // pump on time per pulse
constexpr uint32_t SOAK_MS         = 6000;   // wait for water to spread
constexpr uint32_t MANUAL_MS       = 2000;
constexpr uint32_t DEBOUNCE_MS     = 50;

// Control
constexpr int8_t  HYST_PCT         = 3;      // start watering only below (threshold - HYST)
constexpr uint8_t MAX_PULSES       = 3;      // pulses in a row before declaring FAULT
constexpr uint8_t DHT_FAIL_LIMIT   = 3;
constexpr uint8_t DHT_RECOVER_GOOD = 3;
constexpr bool    FAULT_LED_BLINK  = true;   // true: red blinks in FAULT, false: solid red

// Buffers (fixed size, no malloc)
constexpr uint8_t AVG_SIZE    = 3;
constexpr uint8_t RX_BUF_SIZE = 32;

// =====================================================================
// State
// =====================================================================
enum State : uint8_t { ST_MONITOR, ST_WATERING, ST_SOAK, ST_MANUAL, ST_FAULT };

static State    g_state = ST_MONITOR;
static uint32_t g_stateSince = 0;
static const char* g_faultMsg = "";

// Shared with the ISR
volatile bool     g_buttonFlag = false;
volatile uint32_t g_buttonTimeMs = 0;

// Sensors
static uint16_t g_avgBuf[AVG_SIZE];
static uint8_t  g_avgIdx = 0, g_avgCount = 0;
static uint16_t g_soilRawAvg = 0;
static int8_t   g_soilPct = -1;          // -1 = no valid reading yet
static int8_t   g_temp = -1, g_hum = -1;
static uint8_t  g_dhtFails = 0, g_dhtGood = 0;
static uint16_t g_light = 0;

// Settings
static int8_t   g_thresh = 40;           // percent
static uint16_t g_calDry = 0;            // raw ADC with the pot fully "dry"
static uint16_t g_calWet = 1023;         // raw ADC with the pot fully "wet"
static bool     g_autoMode = true;
static bool     g_injectFault = false;
static uint8_t  g_pulses = 0;
static int8_t   g_soilBefore = 0;
static int8_t   g_lastPot = -100;

// UART
static char    g_rx[RX_BUF_SIZE];
static uint8_t g_rxLen = 0;
static bool    g_rxOverflow = false;

DHT dht(PIN_DHT, DHT11);
LiquidCrystal_I2C lcd(LCD_ADDR, 16, 2);

// =====================================================================
// HAL: all direct hardware access lives here
// =====================================================================
static void pump_set(uint8_t speed) {
  if (speed == 0) {
    digitalWrite(PIN_PUMP_IN1, LOW);
    digitalWrite(PIN_PUMP_IN2, LOW);
    analogWrite(PIN_PUMP_EN, 0);
  } else {
    digitalWrite(PIN_PUMP_IN1, HIGH);
    digitalWrite(PIN_PUMP_IN2, LOW);
    analogWrite(PIN_PUMP_EN, speed);
  }
}

// Reads the soil probe. The probe is powered only during the measurement
// (less electrolysis on the nails, less power). Direct bit operations on PORTB.
static uint16_t soil_read_raw() {
  PORTB |= _BV(PB4);               // D12 high: power the probe
  delayMicroseconds(2000);         // let the voltage settle
  uint16_t v = analogRead(PIN_SOIL_ADC);
  PORTB &= ~_BV(PB4);              // D12 low: power off
  return v;
}

static uint16_t pot_read() { return analogRead(PIN_POT); }
static uint16_t ldr_read() { return analogRead(PIN_LDR); }

static void buzzer(bool on) { digitalWrite(PIN_BUZZER, on ? HIGH : LOW); }

static void leds(bool r, bool g, bool b) {
  digitalWrite(PIN_LED_RED, r);
  digitalWrite(PIN_LED_GREEN, g);
  digitalWrite(PIN_LED_BLUE, b);
}

// =====================================================================
// ISR: short, only records the event. Processing happens in loop().
// =====================================================================
static void button_isr() {
  g_buttonTimeMs = millis();
  g_buttonFlag = true;
}

// =====================================================================
// Helpers
// =====================================================================
static bool due(uint32_t now, uint32_t &last, uint32_t period) {
  if (now - last >= period) { last = now; return true; }
  return false;
}

static const char* state_name(State s) {
  switch (s) {
    case ST_MONITOR:  return "MONITOR";
    case ST_WATERING: return "WATERING";
    case ST_SOAK:     return "SOAK";
    case ST_MANUAL:   return "MANUAL";
    default:          return "FAULT";
  }
}

static void set_state(State s, uint32_t now) {
  g_state = s;
  g_stateSince = now;
  switch (s) {
    case ST_WATERING:
      g_pulses++;
      g_soilBefore = g_soilPct;
      pump_set(PUMP_SPEED);
      break;
    case ST_MANUAL:
      pump_set(PUMP_SPEED);
      break;
    default:                      // MONITOR, SOAK, FAULT: pump always off
      pump_set(0);
      break;
  }
  if (s != ST_FAULT) buzzer(false);
}

static void enter_fault(const char* msg, uint32_t now) {
  g_faultMsg = msg;
  set_state(ST_FAULT, now);
  Serial.print(F("FAULT "));
  Serial.println(msg);
}

// =====================================================================
// Sampling
// =====================================================================
static void sample_soil() {
  uint16_t raw = soil_read_raw();
  g_avgBuf[g_avgIdx] = raw;                         // moving average, fixed buffer
  g_avgIdx = (g_avgIdx + 1) % AVG_SIZE;
  if (g_avgCount < AVG_SIZE) g_avgCount++;

  uint32_t sum = 0;
  for (uint8_t i = 0; i < g_avgCount; i++) sum += g_avgBuf[i];
  g_soilRawAvg = sum / g_avgCount;

  if (g_calWet <= g_calDry) { g_soilPct = -1; return; }   // invalid calibration
  long p = ((long)g_soilRawAvg - (long)g_calDry) * 100L / ((long)g_calWet - (long)g_calDry);
  g_soilPct = (int8_t)constrain(p, 0L, 100L);
}

static void sample_dht(uint32_t now) {
  float h = dht.readHumidity();
  float t = dht.readTemperature();
  bool bad = isnan(h) || isnan(t) || g_injectFault;      // fault can be injected for testing

  if (bad) {
    g_dhtGood = 0;
    if (g_dhtFails < 255) g_dhtFails++;
    if (g_dhtFails >= DHT_FAIL_LIMIT && g_state != ST_FAULT) {
      enter_fault("DHT_READ", now);
    }
  } else {
    g_dhtFails = 0;
    g_temp = (int8_t)t;
    g_hum = (int8_t)h;
    if (g_dhtGood < 255) g_dhtGood++;
    // Auto recovery from a sensor fault after a few good readings
    if (g_state == ST_FAULT && g_faultMsg[0] == 'D' && g_dhtGood >= DHT_RECOVER_GOOD) {
      Serial.println(F("RECOVERED"));
      set_state(ST_MONITOR, now);
    }
  }
}

static void sample_pot() {
  int8_t p = (int8_t)map(pot_read(), 0, 1023, 10, 80);
  if (abs(p - g_lastPot) > 2) {         // moving the knob overrides the UART value
    g_lastPot = p;
    g_thresh = p;
  }
}

// =====================================================================
// Button handling (debounce in loop, not in the ISR)
// =====================================================================
static void handle_button(uint32_t now) {
  static uint32_t lastAccepted = 0;
  bool flag;
  uint32_t t;

  noInterrupts();                       // atomic copy of the multi-byte shared value
  flag = g_buttonFlag;
  t = g_buttonTimeMs;
  g_buttonFlag = false;
  interrupts();

  if (!flag) return;
  if (t - lastAccepted < DEBOUNCE_MS) return;
  lastAccepted = t;

  // Prevent double activation: manual watering only from MONITOR
  if (g_state == ST_MONITOR) {
    set_state(ST_MANUAL, now);
    Serial.println(F("EVENT BUTTON"));
  }
}

// =====================================================================
// UART commands
// =====================================================================
static void print_status() {
  Serial.print(F("SOIL="));  Serial.print(g_soilPct);
  Serial.print(F(" T="));    Serial.print(g_temp);
  Serial.print(F(" H="));    Serial.print(g_hum);
  Serial.print(F(" LIGHT=")); Serial.print(g_light);
  Serial.print(F(" THR="));  Serial.print(g_thresh);
  Serial.print(F(" STATE=")); Serial.println(state_name(g_state));
}

static void handle_command(char* cmd, uint32_t now) {
  if (strcmp_P(cmd, PSTR("STATUS")) == 0) {
    print_status();
  } else if (strcmp_P(cmd, PSTR("WATER")) == 0) {
    if (g_state == ST_MONITOR) { set_state(ST_MANUAL, now); Serial.println(F("OK")); }
    else Serial.println(F("ERR BUSY"));
  } else if (strcmp_P(cmd, PSTR("AUTO")) == 0) {
    g_autoMode = true;
    Serial.println(F("OK"));
  } else if (strcmp_P(cmd, PSTR("RESET")) == 0) {
    g_pulses = 0;
    g_dhtFails = 0;
    g_injectFault = false;
    set_state(ST_MONITOR, now);
    Serial.println(F("OK"));
  } else if (strncmp_P(cmd, PSTR("THRESH="), 7) == 0) {
    char* end;
    long v = strtol(cmd + 7, &end, 10);
    if (end == cmd + 7 || *end != '\0' || v < 5 || v > 95) {   // validate before use
      Serial.println(F("ERR RANGE"));
    } else {
      g_thresh = (int8_t)v;
      Serial.println(F("OK"));
    }
  } else if (strcmp_P(cmd, PSTR("CAL_DRY")) == 0) {
    g_calDry = g_soilRawAvg;
    Serial.print(F("OK DRY=")); Serial.println(g_calDry);
  } else if (strcmp_P(cmd, PSTR("CAL_WET")) == 0) {
    if (g_soilRawAvg < g_calDry + 50) {
      Serial.println(F("ERR CAL"));                              // wet must be clearly above dry
    } else {
      g_calWet = g_soilRawAvg;
      Serial.print(F("OK WET=")); Serial.println(g_calWet);
    }
  } else if (strcmp_P(cmd, PSTR("INJECT_FAULT")) == 0) {
    g_injectFault = true;                                        // test only
    Serial.println(F("OK"));
  } else {
    Serial.println(F("ERR UNKNOWN"));
  }
}

static void uart_poll(uint32_t now) {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (g_rxOverflow) {
        Serial.println(F("ERR TOO_LONG"));
      } else if (g_rxLen > 0) {
        g_rx[g_rxLen] = '\0';
        handle_command(g_rx, now);
      }
      g_rxLen = 0;
      g_rxOverflow = false;
    } else if (g_rxLen < RX_BUF_SIZE - 1) {
      g_rx[g_rxLen++] = c;                                       // buffer bound is enforced
    } else {
      g_rxOverflow = true;
    }
  }
}

// =====================================================================
// State machine (non-blocking, no delay())
// =====================================================================
static void state_machine(uint32_t now) {
  uint32_t elapsed = now - g_stateSince;

  switch (g_state) {
    case ST_MONITOR:
      // Hysteresis: start only when clearly below the threshold
      if (g_autoMode && g_soilPct >= 0 && (g_soilPct + HYST_PCT) < g_thresh) {
        g_pulses = 0;
        set_state(ST_WATERING, now);
      }
      break;

    case ST_WATERING:
      if (elapsed >= PULSE_MS) set_state(ST_SOAK, now);
      break;

    case ST_SOAK:
      if (elapsed >= SOAK_MS) {
        if (g_soilPct >= g_thresh) {
          g_pulses = 0;
          set_state(ST_MONITOR, now);
        } else if (g_pulses >= MAX_PULSES) {
          // Still dry after several pulses: empty tank, stuck pump or disconnected probe
          enter_fault("NO_RISE", now);
        } else {
          set_state(ST_WATERING, now);
        }
      }
      break;

    case ST_MANUAL:
      if (elapsed >= MANUAL_MS) set_state(ST_MONITOR, now);
      break;

    case ST_FAULT:
      buzzer((now % 1000) < 100);                                // short beep every second
      break;
  }
}

// One LED color per system state: leds(red, green, blue)
static void leds_update(uint32_t now) {
  switch (g_state) {
    case ST_MONITOR:  leds(false, true,  false); break;   // GREEN: normal, waiting
    case ST_SOAK:     leds(false, true,  false); break;   // GREEN: pump off, water soaking in
    case ST_WATERING: leds(false, false, true);  break;   // BLUE:  pump on (automatic)
    case ST_MANUAL:   leds(false, false, true);  break;   // BLUE:  pump on (manual)
    case ST_FAULT:                                         // RED:   fault
      if (FAULT_LED_BLINK) leds(((now / 250) % 2) == 0, false, false);
      else                 leds(true, false, false);
      break;
  }
}

// =====================================================================
// Display and periodic report
// =====================================================================
static void lcd_update() {
  char l1[20], l2[20];
  if (g_soilPct >= 0) snprintf(l1, sizeof l1, "S:%3d%% T:%2d H:%2d", g_soilPct, g_temp, g_hum);
  else                snprintf(l1, sizeof l1, "S:--- T:%2d H:%2d", g_temp, g_hum);
  if (g_state == ST_FAULT) snprintf(l2, sizeof l2, "FAULT %-10s", g_faultMsg);
  else                     snprintf(l2, sizeof l2, "THR:%2d %-9s", g_thresh, state_name(g_state));
  lcd.setCursor(0, 0); lcd.print(l1);
  lcd.setCursor(0, 1); lcd.print(l2);
}

// =====================================================================
// setup / loop
// =====================================================================
void setup() {
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_PUMP_EN, OUTPUT);
  pinMode(PIN_PUMP_IN1, OUTPUT);
  pinMode(PIN_PUMP_IN2, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_BLUE, OUTPUT);
  pinMode(PIN_SOIL_POWER, OUTPUT);
  digitalWrite(PIN_SOIL_POWER, LOW);
  pump_set(0);

  Serial.begin(9600);
  dht.begin();
  lcd.init();
  lcd.backlight();

  attachInterrupt(digitalPinToInterrupt(PIN_BUTTON), button_isr, FALLING);
  Serial.println(F("READY"));
}

void loop() {
  static uint32_t tSoil = 0, tDht = 0, tPot = 0, tLcd = 0, tReport = 0;
  uint32_t now = millis();

  uart_poll(now);
  handle_button(now);

  if (due(now, tSoil, SOIL_PERIOD_MS)) { sample_soil(); g_light = ldr_read(); }
  if (due(now, tDht, DHT_PERIOD_MS))   sample_dht(now);
  if (due(now, tPot, POT_PERIOD_MS))   sample_pot();
  if (due(now, tLcd, LCD_PERIOD_MS))   lcd_update();
  if (due(now, tReport, REPORT_PERIOD_MS)) print_status();

  state_machine(now);
  leds_update(now);
}
