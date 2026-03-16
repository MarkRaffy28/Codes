/*
 * ===============================================
 * HYDROGUARD - Smart Irrigation & Pest Control System
 * ===============================================
 * 
 * Features:
 * - Automatic watering based on soil moisture
 * - Scheduled pesticide spraying using RTC
 * - Real-time monitoring of temperature, humidity, pressure
 * - Tank level monitoring with low-level alerts
 * - RGB LED status indicators
 * - LCD display with rotating information screens
 * - Buzzer alerts for system events
 * - GSM module for remote monitoring
 * - Comprehensive sensor error detection and fail-safe mechanisms
 * - Serial debug interface
 * 
 * Author: [Your Name]
 * Version: 2.0 (Bug Fixed & Reorganized)
 * Date: 2024
 * 
 * ===============================================
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_AHTX0.h>
#include <RTClib.h>

/* ===============================================
 * PIN DEFINITIONS
 * =============================================== */
// Actuators
#define BUZZER_PIN      13
#define WATER_RELAY     27
#define PEST_RELAY      26

// Analog Sensors
#define SOIL_PIN        34

// Ultrasonic Sensors
#define WATER_TRIG      18
#define WATER_ECHO      19
#define PEST_TRIG       4
#define PEST_ECHO       5

// RGB LED
#define RGB_R_PIN       14
#define RGB_G_PIN       12
#define RGB_B_PIN       15

// GSM Module (SIM800)
#define SIM800_RX       16
#define SIM800_TX       17

/* ===============================================
 * CALIBRATION CONSTANTS & THRESHOLDS
 * =============================================== */

// Soil Moisture Sensor Calibration
#define SOIL_DRY                 2700  // ADC value when soil is completely dry
#define SOIL_WET                 1000  // ADC value when soil is fully saturated

// Watering Control Thresholds
#define WATER_WATERING_PERCENT   50    // Start watering below this soil moisture %
#define WATER_LOW_PERCENT        20    // Low tank warning threshold
#define WATER_HIGH_PERCENT       80    // High tank level

// Tank Level Measurement (Ultrasonic)
#define WATER_FULL_CM            10    // Distance when water tank is full
#define WATER_EMPTY_CM           25    // Distance when water tank is empty
#define PEST_FULL_CM             10    // Distance when pesticide tank is full
#define PEST_EMPTY_CM            25    // Distance when pesticide tank is empty

// Pesticide Spraying Configuration
#define PEST_INTERVAL_MINUTES    1     // Spray every 1 minute
#define PEST_SPRAY_DURATION_MS   5000  // 5 seconds spray duration

// Sensor Staleness Detection
#define SENSOR_TIMEOUT_MS        2000  // Sensor data older than 2 seconds = error
#define ENV_UNCHANGED_THRESHOLD  15    // 15 identical readings = error
#define SOIL_AVG_SAMPLES         5     // Adjust if needed

/* ===============================================
 * HARDWARE OBJECT INSTANTIATION
 * =============================================== */
LiquidCrystal_I2C lcd(0x27, 16, 2);   // LCD with I2C address 0x27
HardwareSerial sim800(2);              // UART2 for SIM800 GSM module
Adafruit_BMP280 bmp;                   // BMP280 pressure sensor
Adafruit_AHTX0 aht;                    // AHT20 temperature & humidity sensor
RTC_DS3231 rtc;                        // DS3231 Real-Time Clock

/* ===============================================
 * DATA STRUCTURES
 * =============================================== */

// Ultrasonic Sensor Structure
struct Ultrasonic {
  int trig;                          // Trigger pin
  int echo;                          // Echo pin
  int relay;                         // Associated relay control pin
  volatile unsigned long startMicros; // Echo pulse start time
  volatile unsigned long endMicros;   // Echo pulse end time
  volatile bool done;                // Flag: measurement complete
  float distance;                    // Calculated distance in cm
};

// RGB LED State Structure
struct RGBState {
  bool r, g, b;                      // Individual channel states
  unsigned long blinkMs;             // Blink interval (0 = solid)
  unsigned long lastToggle;          // Last blink toggle timestamp
  bool ledOn;                        // Current on/off state for blinking
};

// RGB Priority Levels (Higher priority overrides lower)
enum RGBPriority {
  RGB_NONE = 0,
  RGB_IDLE,        // Normal operation - color cycling
  RGB_WATERING,    // Watering in progress
  RGB_SPRAYING,    // Pesticide spraying in progress
  RGB_LOW_TANK,    // Low tank level warning
  RGB_ERROR        // Sensor error - highest priority
};

// Debug Mode Selection
enum DebugMode { 
  NONE,     // No debug output
  WATER,    // Water sensor debug
  SOIL,     // Soil sensor debug
  PEST,     // Pesticide sensor debug
  TEMP,     // Temperature sensor debug
  HUM,      // Humidity sensor debug
  PRES,     // Pressure sensor debug
  TIME,     // RTC time debug
  GSM,      // GSM module debug
  GSMSIGNAL // GSM signal debug
};

/* ===============================================
 * GLOBAL VARIABLES - Sensor Data
 * =============================================== */
int soilPercent = 0;              // Soil moisture percentage (0-100%)
int waterLevel = -1;              // Water tank level percentage (-1 = error)
int pestLevel = -1;               // Pesticide tank level percentage (-1 = error)
float waterDistance = -1;         // Water tank ultrasonic distance (cm)
float pestDistance = -1;          // Pesticide tank ultrasonic distance (cm)
float temperature = 0;            // Temperature in Celsius
float humidity = 0;               // Relative humidity percentage
float pressure = 0;               // Atmospheric pressure in hPa

/* ===============================================
 * GLOBAL VARIABLES - System State
 * =============================================== */
bool watering = false;            // Water pump active flag
bool spraying = false;            // Pesticide pump active flag
unsigned long sprayStart = 0;     // Spray start timestamp
unsigned long lastPesticideTime = 0; // Last spray time (minutes since epoch)

/* ===============================================
 * GLOBAL VARIABLES - Sensor Error Tracking
 * =============================================== */
bool soilError = false;           // Soil sensor error flag
bool waterSensorError = false;    // Water ultrasonic sensor error flag
bool pestSensorError = false;     // Pesticide ultrasonic sensor flag
bool tempError = false;           // Temperature sensor error flag
bool humError = false;            // Humidity sensor error flag
bool PresError = false;           // Pressure sensor error flag
bool rtcError = false;            // RTC error flag
bool gsmError = false;            // GSM module error flag
int gsmSignal = -1;               // GSM signal strength (RSSI: 0-31, 99=no signal, -1=error)

// Sensor Staleness Tracking (for ultrasonic sensors)
unsigned long lastWaterUpdate = 0; // Last water sensor update timestamp
unsigned long lastPestUpdate = 0;  // Last pest sensor update timestamp

// Sensor Staleness Tracking (for enviroment readings)
float lastTemperature = -999;      // Previous reading
int tempUnchangedCount = 0;        // Consecutive identical count

float lastHumidity = -999;
int humUnchangedCount = 0;

float lastPressure = -999;
int pressureUnchangedCount = 0;

// Sensor Staleness Tracking (for soil moisture)
int soilReadings[SOIL_AVG_SAMPLES];  // Circular buffer for soil readings
int soilReadIndex = 0;               // Current position in circular buffer
long soilTotal = 0;                  // Running sum of soil readings
bool soilBufferFilled = false;       // Flag: buffer has 10 valid samples

/* ===============================================
 * GLOBAL VARIABLES - Alert Management
 * =============================================== */
bool waterLowAlerted = false;     // Water tank low alert sent flag
bool pestLowAlerted = false;      // Pesticide tank low alert sent flag

/* ===============================================
 * GLOBAL VARIABLES - Buzzer Control
 * =============================================== */
bool buzzerActive = false;        // Buzzer sequence active flag
unsigned long buzzerStart = 0;    // Buzzer sequence start time
int buzzerTimes = 0;              // Number of beeps in sequence
int buzzerOnTime = 100;           // Duration of each beep (ms)
int buzzerOffTime = 100;          // Duration between beeps (ms)
bool buzzerState = false;         // Current buzzer state (on/off)

/* ===============================================
 * GLOBAL VARIABLES - LCD Display
 * =============================================== */
bool activeDisplay = false;       // Active message currently shown
unsigned long activeUntil = 0;    // Timestamp when active message expires
unsigned long lastIdle = 0;       // Last idle screen rotation timestamp
int idleIndex = 0;                // Current idle screen index (0-6)

/* ===============================================
 * GLOBAL VARIABLES - RGB LED
 * =============================================== */
RGBState rgb = {false, false, false, 0, 0, true}; // RGB LED state
RGBPriority rgbPriority = RGB_NONE;                // Current RGB priority level

/* ===============================================
 * GLOBAL VARIABLES - GSM Module
 * =============================================== */
unsigned long lastGSMCheck = 0;   // Last GSM status check timestamp

/* ===============================================
 * GLOBAL VARIABLES - Debug Mode
 * =============================================== */
DebugMode debugMode = NONE;       // Current debug mode

/* ===============================================
 * GLOBAL VARIABLES - Ultrasonic Sensors
 * =============================================== */
Ultrasonic waterUS = {WATER_TRIG, WATER_ECHO, WATER_RELAY, 0, 0, false, -1};
Ultrasonic pestUS = {PEST_TRIG, PEST_ECHO, PEST_RELAY, 0, 0, false, -1};

/* ===============================================
 * INTERRUPT SERVICE ROUTINES
 * =============================================== */

// ISR for water tank ultrasonic sensor echo pin
void IRAM_ATTR echoISRWater() {
  if (digitalRead(WATER_ECHO)) {
    waterUS.startMicros = micros();  // Rising edge - start of pulse
  } else {
    waterUS.endMicros = micros();    // Falling edge - end of pulse
    waterUS.done = true;             // Mark measurement as complete
  }
}

// ISR for pesticide tank ultrasonic sensor echo pin
void IRAM_ATTR echoISRPest() {
  if (digitalRead(PEST_ECHO)) {
    pestUS.startMicros = micros();   // Rising edge - start of pulse
  } else {
    pestUS.endMicros = micros();     // Falling edge - end of pulse
    pestUS.done = true;              // Mark measurement as complete
  }
}

/* ===============================================
 * ULTRASONIC SENSOR FUNCTIONS
 * =============================================== */

/**
 * Trigger an ultrasonic sensor measurement
 * Sends a 10us pulse to the trigger pin
 */
void triggerUltrasonic(Ultrasonic &us) {
  digitalWrite(us.trig, LOW);
  delayMicroseconds(2);
  digitalWrite(us.trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(us.trig, LOW);
}

/**
 * Update ultrasonic sensor distance reading
 * Calculates distance from echo pulse duration
 * Updates the lastUpdate timestamp for staleness detection
 */
void updateUltrasonic(Ultrasonic &us, unsigned long &lastUpdate) {
  if (us.done) {
    // Calculate distance: (time * speed_of_sound) / 2
    // Speed of sound = 343 m/s = 0.0343 cm/µs = 0.034 cm/µs (approx)
    us.distance = (us.endMicros - us.startMicros) * 0.034 / 2;
    us.done = false;
    lastUpdate = millis();  // Record successful update time
  }
}

/**
 * Convert ultrasonic distance to percentage level
 * Maps distance range (full to empty) to 0-100%
 * Returns -1 if distance is invalid
 */
int levelFromCM(float cm, int full, int empty) {
  if (cm < 0) return -1;
  return constrain(map(cm, full, empty, 100, 0), 0, 100);
}

/**
 * Read soil moisture sensor with rolling average
 * Uses circular buffer to maintain average of last 10 readings
 * Returns averaged raw ADC value
 */
int readSoilAverage() {
  // Read current raw value
  int currentReading = analogRead(SOIL_PIN);
  
  // Subtract the oldest reading from the total
  soilTotal = soilTotal - soilReadings[soilReadIndex];
  
  // Store the new reading
  soilReadings[soilReadIndex] = currentReading;
  
  // Add the new reading to the total
  soilTotal = soilTotal + currentReading;
  
  // Advance to the next position in the circular buffer
  soilReadIndex = (soilReadIndex + 1) % SOIL_AVG_SAMPLES;
  
  // Mark buffer as filled after first complete cycle
  if (soilReadIndex == 0) {
    soilBufferFilled = true;
  }
  
  // Calculate and return average
  return soilTotal / SOIL_AVG_SAMPLES;
}

/* ===============================================
 * SENSOR ERROR DETECTION FUNCTIONS
 * =============================================== */

/**
 * Check soil moisture sensor for errors
 * Valid ADC range: 300-4095
 */
bool checkSoilError(int raw) {
  return (raw < 300 || raw > 4095);
}

/**
 * Check ultrasonic sensor for errors
 * Detects: stale data, invalid distance, invalid level
 */
bool checkUltrasonicError(float distance, int level, unsigned long lastUpdate) {
  // Check if data is stale (no update within timeout period)
  if (millis() - lastUpdate > SENSOR_TIMEOUT_MS) return true;
  
  // Check for invalid distance readings
  if (distance <= 0) return true;
  if (distance > 400) return true;  // Max reliable range for HC-SR04
  
  // Check for invalid level calculation
  if (level < 0) return true;
  
  return false;
}

/**
 * Check temperature sensor for errors
 * Valid range: -40°C to 85°C (typical sensor range)
 */
bool checkTempError(float t) {
  if (t < -40 || t > 85) return true;
  
  // Stuck value detection
  if (abs(t - lastTemperature) < 0.01) {
    tempUnchangedCount++;
    if (tempUnchangedCount >= ENV_UNCHANGED_THRESHOLD) return true;
  } else {
    tempUnchangedCount = 0;
  }
  
  lastTemperature = t;
  return false;
}

/**
 * Check humidity sensor for errors
 * Valid range: 0-100%
 */
bool checkHumError(float h) {
  // Range check: 0-100% (physical limits)
  if (h < 0 || h > 100) return true;
  
  // Stuck value detection
  if (abs(h - lastHumidity) < 0.01) {
    humUnchangedCount++;
    if (humUnchangedCount >= ENV_UNCHANGED_THRESHOLD) return true;
  } else {
    humUnchangedCount = 0;
  }
  
  lastHumidity = h;
  return false;
}

/**
 * Check pressure sensor for errors
 * Valid range:  870-1085 hPa (typical atmospheric pressure)
 */
bool checkPresError(float p) {
  if (p < 870 || p > 1085) return true;
  
  // Stuck value detection
  if (abs(p - lastPressure) < 0.01) {
    pressureUnchangedCount++;
    if (pressureUnchangedCount >= ENV_UNCHANGED_THRESHOLD) return true;
  } else {
    pressureUnchangedCount = 0;
  }
  
  lastPressure = p;
  return false;
}

/**
 * Check RTC for errors
 * Invalid if year is before 2023 (system design date)
 */
bool checkRTCError(DateTime now) {
  // Check year range (system design date to reasonable future)
  if (now.year() < 2023 || now.year() > 2100) return true;
  
  // Check month range (1-12)
  if (now.month() < 1 || now.month() > 12) return true;
  
  // Check day range (1-31, simplified check)
  if (now.day() < 1 || now.day() > 31) return true;
  
  // Check hour range (0-23)
  if (now.hour() > 23) return true;
  
  // Check minute range (0-59)
  if (now.minute() > 59) return true;
  
  // Check second range (0-59)
  if (now.second() > 59) return true;
  
  return false;  // All checks passed
}

/**
 * Check GSM module for errors
 * Valid RSSI range: 0-31 (99 = no signal)
 * Returns true if no response or invalid RSSI
 */
bool checkGSMError(int rssi) {
  // No response from module
  if (rssi < 0) return true;
  
  // Invalid RSSI value (should be 0-31 or 99)
  if (rssi > 99) return true;
  
  return false;
}

/* ===============================================
 * LCD DISPLAY FUNCTIONS
 * =============================================== */

/**
 * Show an active message on LCD for specified duration
 * Interrupts idle screen rotation
 */
void showActive(const char* line1, const char* line2, unsigned long durationMs) {
  activeDisplay = true;
  activeUntil = millis() + durationMs;
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(line1);
  lcd.setCursor(0, 1);
  lcd.print(line2);
}

/**
 * Display idle information screens (rotates every 2 seconds)
 * Screens cycle through: soil, water, pesticide, temp, humidity, pressure, time
 */
void showIdle() {
  // Throttle screen updates to every 2 seconds
  if (millis() - lastIdle < 2000) return;
  lastIdle = millis();
  
  lcd.clear();
  DateTime now = rtc.now();

  switch (idleIndex) {
    case 0:  // Soil moisture status
      lcd.print("Soil: ");
      lcd.print(soilPercent);
      lcd.print("%");
      lcd.setCursor(0, 1);
      lcd.print(watering ? "Watering" : "Idle");
      break;

    case 1:  // Water tank level
      lcd.print("Water: ");
      lcd.print(waterLevel < 0 ? "Err" : String(waterLevel) + "%");
      lcd.setCursor(0, 1);
      lcd.print("Low:");
      lcd.print(WATER_LOW_PERCENT);
      lcd.print("% High:");
      lcd.print(WATER_HIGH_PERCENT);
      break;

    case 2:  // Pesticide tank level
      lcd.print("Pest: ");
      lcd.print(pestLevel < 0 ? "Err" : String(pestLevel) + "%");
      lcd.setCursor(0, 1);
      lcd.print("Spray every ");
      lcd.print(PEST_INTERVAL_MINUTES / 60);
      lcd.print("h");
      break;

    case 3:  // Temperature
      lcd.print("Temperature: ");
      lcd.setCursor(0, 1);
      lcd.print(temperature);
      lcd.print(" ");
      lcd.print((char)223);  // Degree symbol
      lcd.print("C");
      break;

    case 4:  // Humidity
      lcd.print("Humidity: ");
      lcd.setCursor(0, 1);
      lcd.print(humidity);
      lcd.print("%");
      break;

    case 5:  // Atmospheric pressure
      lcd.print("Pressure: ");
      lcd.setCursor(0, 1);
      lcd.print(pressure);
      lcd.print(" hPa");
      break;

    case 6:  // Date and time (12-hour format with AM/PM)
      {
        if (rtcError) {
          lcd.print("RTC Error");
          lcd.setCursor(0, 1);
          lcd.print("Check Module");
          break;  // Don't try to display garbage data
        }

        int hour12 = now.hour();
        String ampm = "AM";
        
        // Convert 24-hour to 12-hour format
        if (hour12 == 0) {
          hour12 = 12;  // Midnight
        } else if (hour12 == 12) {
          ampm = "PM";  // Noon
        } else if (hour12 > 12) {
          hour12 -= 12; // Afternoon
          ampm = "PM";
        }

        // Display date
        lcd.print(now.month(), DEC);
        lcd.print("/");
        lcd.print(now.day(), DEC);
        lcd.print("/");
        lcd.print(now.year(), DEC);
        
        // Display time
        lcd.setCursor(0, 1);
        lcd.print(hour12);
        lcd.print(":");
        if (now.minute() < 10) lcd.print('0');
        lcd.print(now.minute());
        lcd.print(":");
        if (now.second() < 10) lcd.print('0');
        lcd.print(now.second());
        lcd.print(" ");
        lcd.print(ampm);
      }
      break;

    case 7:  // GSM Signal Strength
      lcd.print("GSM Signal: ");
      if (gsmError || gsmSignal < 0) {
        lcd.print("Err");
      } else if (gsmSignal == 99) {
        lcd.print("None");
      } else {
        lcd.print(gsmSignal);
        lcd.print("/31");  // RSSI scale is 0-31
      }
      lcd.setCursor(0, 1);
      // Show signal quality description
      if (gsmError || gsmSignal < 0) {
        lcd.print("Check Module");
      } else if (gsmSignal == 99) {
        lcd.print("No Network");
      } else if (gsmSignal < 10) {
        lcd.print("Weak (");
        lcd.print(gsmSignal * 3);  // Approximate percentage
        lcd.print("%)");
      } else if (gsmSignal < 20) {
        lcd.print("Good (");
        lcd.print(gsmSignal * 3);
        lcd.print("%)");
      } else {
        lcd.print("Strong (");
        lcd.print(gsmSignal * 3);
        lcd.print("%)");
      }
      break;
    
    default: break;
  }
  
  // Rotate to next screen
  idleIndex = (idleIndex + 1) % 8;
}

/* ===============================================
 * BUZZER ALERT FUNCTIONS
 * =============================================== */

/**
 * Start a non-blocking buzzer alert sequence
 * @param times - Number of beeps
 * @param onTime - Duration of each beep (ms)
 * @param offTime - Duration between beeps (ms)
 */
void startBuzzerAlert(int times = 5, int onTime = 100, int offTime = 100) {
  buzzerActive = true;
  buzzerStart = millis();
  buzzerTimes = times;
  buzzerOnTime = onTime;
  buzzerOffTime = offTime;
  buzzerState = false;
}

/**
 * Update buzzer state (non-blocking)
 * Must be called continuously in main loop
 */
void updateBuzzer() {
  if (!buzzerActive) return;
  
  unsigned long now = millis();
  static int count = 0;
  static unsigned long nextToggle = 0;

  if (now >= nextToggle) {
    buzzerState = !buzzerState;
    digitalWrite(BUZZER_PIN, buzzerState ? HIGH : LOW);
    
    if (buzzerState) {
      // Buzzer just turned ON
      nextToggle = now + buzzerOnTime;
    } else {
      // Buzzer just turned OFF
      nextToggle = now + buzzerOffTime;
      count++;
      
      // Check if sequence is complete
      if (count >= buzzerTimes) {
        buzzerActive = false;
        digitalWrite(BUZZER_PIN, LOW);
        count = 0;
      }
    }
  }
}

/* ===============================================
 * RGB LED FUNCTIONS
 * =============================================== */

/**
 * Apply current RGB state to LED pins
 * @param on - If false, turn off all channels (for blinking)
 */
void rgbApply(bool on) {
  digitalWrite(RGB_R_PIN, (rgb.r && on) ? HIGH : LOW);
  digitalWrite(RGB_G_PIN, (rgb.g && on) ? HIGH : LOW);
  digitalWrite(RGB_B_PIN, (rgb.b && on) ? HIGH : LOW);
}

/**
 * Set RGB LED color and blink mode
 * @param r - Red channel state
 * @param g - Green channel state
 * @param b - Blue channel state
 * @param blinkMs - Blink interval (0 = solid, >0 = blinking)
 */
void rgbSet(bool r, bool g, bool b, unsigned long blinkMs = 0) {
  rgb.r = r;
  rgb.g = g;
  rgb.b = b;
  rgb.blinkMs = blinkMs;
  rgb.lastToggle = millis();
  rgb.ledOn = true;
  rgbApply(true);
}

/**
 * Update RGB blinking (non-blocking)
 * Must be called continuously in main loop
 */
void rgbUpdate() {
  if (rgb.blinkMs == 0) return;  // Not blinking

  unsigned long now = millis();
  if (now - rgb.lastToggle >= rgb.blinkMs) {
    rgb.lastToggle = now;
    rgb.ledOn = !rgb.ledOn;
    rgbApply(rgb.ledOn);
  }
}

/**
 * Turn off RGB LED
 */
void rgbOff() {
  rgbSet(false, false, false, 0);
}

// Color Preset Functions
void rgbRed(unsigned long blinkMs = 0)    { rgbSet(true,  false, false, blinkMs); }
void rgbGreen(unsigned long blinkMs = 0)  { rgbSet(false, true,  false, blinkMs); }
void rgbBlue(unsigned long blinkMs = 0)   { rgbSet(false, false, true,  blinkMs); }
void rgbYellow(unsigned long blinkMs = 0) { rgbSet(true,  true,  false, blinkMs); }
void rgbCyan(unsigned long blinkMs = 0)   { rgbSet(false, true,  true,  blinkMs); }
void rgbPurple(unsigned long blinkMs = 0) { rgbSet(true,  false, true,  blinkMs); }
void rgbWhite(unsigned long blinkMs = 0)  { rgbSet(true,  true,  true,  blinkMs); }

/**
 * RGB idle mode - cycles through colors slowly
 * Called when system is in normal operation with no alerts
 */
void rgbIdleLoop() {
  static unsigned long lastChange = 0;
  static int index = 0;

  if (millis() - lastChange < 2000) return;  // Change every 2 seconds
  lastChange = millis();

  switch (index) {
    case 0: rgbRed();    break;
    case 1: rgbGreen();  break;
    case 2: rgbBlue();   break;
  }
  
  index = (index + 1) % 3;
}

/**
 * Update RGB LED based on system state priority
 * Priority order (high to low): Error > Low Tank > Spraying > Watering > Idle
 */
void updateRGBPriority(
  bool anySensorError,
  bool waterLow,
  bool pestLow,
  bool watering,
  bool spraying
) {
  // Determine current priority level
  if (anySensorError) {
    rgbPriority = RGB_ERROR;
  } else if (waterLow || pestLow) {
    rgbPriority = RGB_LOW_TANK;
  } else if (spraying) {
    rgbPriority = RGB_SPRAYING;
  } else if (watering) {
    rgbPriority = RGB_WATERING;
  } else {
    rgbPriority = RGB_IDLE;
  }

  // Only update LED if priority has changed
  static RGBPriority lastPriority = RGB_NONE;
  if (rgbPriority == lastPriority) return;
  lastPriority = rgbPriority;

  // Apply appropriate color/pattern based on priority
  switch (rgbPriority) {
    case RGB_ERROR:
      rgbYellow(500);   // Blinking yellow - sensor error
      break;

    case RGB_LOW_TANK:
      rgbRed(700);      // Slow red blink - low tank warning
      break;

    case RGB_SPRAYING:
      rgbPurple(150);   // Fast purple blink - spraying active
      break;

    case RGB_WATERING:
      rgbBlue(300);     // Blue blink - watering active
      break;

    case RGB_IDLE:
      // Color cycling handled by rgbIdleLoop() in main loop
      break;

    default:
      rgbOff();
      break;
  }
}

/* ===============================================
 * GSM MODULE FUNCTIONS
 * =============================================== */

/**
 * Check GSM signal strength and display on LCD
 * Non-blocking implementation with timeout
 */
/**
 * Check GSM signal strength and display on LCD
 * Non-blocking implementation with timeout
 * Only displays if no active message is currently showing
 * Updates gsmSignal and gsmError global variables
 */
// Robust GSM check: send AT, then AT+CSQ, wait for +CSQ: and OK, parse value
void checkGSMStatus() {
  // clear any stale input
  while (sim800.available()) sim800.read();

  const int MAX_ATTEMPTS = 2;     // retry attempts before declaring error
  const unsigned long CMD_TIMEOUT = 2500; // ms wait for each command

  String fullResp;
  bool success = false;
  int parsedRssi = -1;

  for (int attempt = 0; attempt < MAX_ATTEMPTS && !success; ++attempt) {
    fullResp = "";

    // 1) quick AT to ensure module accepts commands
    sim800.println("AT");
    unsigned long t0 = millis();
    while (millis() - t0 < CMD_TIMEOUT) {
      while (sim800.available()) {
        char c = sim800.read();
        fullResp += c;
      }
      // If we have OK, continue to CSQ
      if (fullResp.indexOf("OK") >= 0) break;
    }

    // If AT didn't respond with OK, short delay and retry
    if (fullResp.indexOf("OK") < 0) {
      Serial.println("[GSM] no AT OK, retrying...");
      delay(100);
      continue;
    }

    // clear buffer
    while (sim800.available()) sim800.read();
    fullResp = "";

    // 2) ask for CSQ
    sim800.println("AT+CSQ");
    t0 = millis();
    while (millis() - t0 < CMD_TIMEOUT) {
      while (sim800.available()) {
        char c = sim800.read();
        fullResp += c;
      }
      // break early if we saw +CSQ: and OK (or at least OK)
      if (fullResp.indexOf("+CSQ:") >= 0 && fullResp.indexOf("OK") >= 0) break;
    }

    Serial.print("[GSM raw resp] "); Serial.println(fullResp);

    // Parse +CSQ: line more robustly
    int csqPos = fullResp.indexOf("+CSQ:");
    if (csqPos >= 0) {
      // extract substring start at +CSQ:
      int lineEnd = fullResp.indexOf("\r", csqPos);
      if (lineEnd < 0) lineEnd = fullResp.indexOf("\n", csqPos);
      String csqLine;
      if (lineEnd > csqPos) {
        csqLine = fullResp.substring(csqPos, lineEnd);
      } else {
        // fallback: take some chars after +CSQ:
        csqLine = fullResp.substring(csqPos, csqPos + 20);
      }

      // csqLine looks like "+CSQ: 15,0" -> find digits
      int colon = csqLine.indexOf(':');
      int comma = csqLine.indexOf(',', colon);
      if (colon >= 0 && comma >= 0) {
        String rssiStr = csqLine.substring(colon + 1, comma);
        rssiStr.trim();
        parsedRssi = rssiStr.toInt();
        gsmSignal = parsedRssi;

        // treat 0-31 as valid; 99 = no service (decide whether to flag error)
        // If you want to consider 99 an error, set gsmError = true when parsedRssi == 99
        if (parsedRssi < 0 || parsedRssi > 99) {
          gsmError = true;
        } else {
          // Decide on 99 policy:
          gsmError = (parsedRssi == 99); // true if 99 (=no signal)
          // If you prefer to treat 99 as non-error, use: gsmError = false;
        }

        success = true;
        Serial.print("[GSM] parsed RSSI = "); Serial.println(parsedRssi);
        break; // success
      }
    }

    // if here, parsing failed — small delay then retry
    Serial.println("[GSM] CSQ parse failed, retrying...");
    delay(150);
  } // attempts

  // Final fallback if we never parsed a value
  if (!success) {
    gsmSignal = -1;
    gsmError = true;
    Serial.println("[GSM] check failed — marked as ERROR");
  } else {
    // if parsed successfully, gsmError already set above
    Serial.print("[GSM] Final signal: "); Serial.print(gsmSignal);
    Serial.print(" error: "); Serial.println(gsmError ? "TRUE" : "FALSE");
  }

  // flush any leftover characters
  while (sim800.available()) sim800.read();
}

/* ===============================================
 * SERIAL DEBUG FUNCTIONS
 * =============================================== */

/**
 * Handle serial commands for debugging and configuration
 * Available commands:
 * - debug: Show debug menu
 * - water/soil/pest/temp/hum/time/gsm: Enter specific debug mode
 * - exit: Exit debug mode
 * - In TIME mode: YYYY-MM-DD HH:MM:SS to set RTC
 * - In GSM mode: Any AT command to send to module
 */
void handleSerial() {
  if (!Serial.available()) return;
  
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();

  // Command processing
  if (cmd.equalsIgnoreCase("debug")) {
    debugMode = NONE;
    Serial.println("=== DEBUG MENU ===");
    Serial.println("water     - Water sensor debug");
    Serial.println("soil      - Soil sensor debug");
    Serial.println("pest      - Pesticide sensor debug");
    Serial.println("temp      - Temperature sensor debug");
    Serial.println("hum       - Humidity sensor debug");
    Serial.println("pres      - Pressure sensor debug");
    Serial.println("time      - RTC time debug");
    Serial.println("gsm       - GSM module debug");
    Serial.println("gsmsignal - GSM signal debug");
    Serial.println("exit      - Exit debug mode");
  }
  else if (cmd.equalsIgnoreCase("water")) {
    debugMode = WATER;
    Serial.println(">>> Water sensor debug mode");
  }
  else if (cmd.equalsIgnoreCase("soil")) {
    debugMode = SOIL;
    Serial.println(">>> Soil sensor debug mode");
  }
  else if (cmd.equalsIgnoreCase("pest")) {
    debugMode = PEST;
    Serial.println(">>> Pesticide sensor debug mode");
  }
  else if (cmd.equalsIgnoreCase("temp")) {
    debugMode = TEMP;
    Serial.println(">>> Temperature sensor debug mode");
  }
  else if (cmd.equalsIgnoreCase("hum")) {
    debugMode = HUM;
    Serial.println(">>> Humidity sensor debug mode");
  }
  else if (cmd.equalsIgnoreCase("pres")) {
    debugMode = PRES;
    Serial.println(">>> Pressure sensor debug mode");
  }
  else if (cmd.equalsIgnoreCase("time")) {
    debugMode = TIME;
    Serial.println(">>> RTC time debug mode");
    Serial.println("Format: YYYY-MM-DD HH:MM:SS to set time");
  }
  else if (cmd.equalsIgnoreCase("gsm")) {
    debugMode = GSM;
    Serial.println(">>> GSM module debug mode");
    Serial.println("Enter AT commands directly");
  }
  else if (cmd.equalsIgnoreCase("gsmsignal")) {
    debugMode = GSMSIGNAL;
    Serial.println(">>> GSM Signal sensor debug mode");
  }
  else if (cmd.equalsIgnoreCase("exit")) {
    debugMode = NONE;
    Serial.println(">>> Exited debug mode");
  }
  else {
    // Mode-specific command handling
    if (debugMode == GSM) {
      // Forward command to SIM800
      sim800.println(cmd);
      Serial.println("Sent to SIM800: " + cmd);
    }
    else if (debugMode == TIME) {
      // Parse and set RTC time: YYYY-MM-DD HH:MM:SS
      if (cmd.length() == 19) {
        int y = cmd.substring(0, 4).toInt();
        int m = cmd.substring(5, 7).toInt();
        int d = cmd.substring(8, 10).toInt();
        int h = cmd.substring(11, 13).toInt();
        int mi = cmd.substring(14, 16).toInt();
        int s = cmd.substring(17, 19).toInt();

        // Validate values
        if (y >= 2000 && m >= 1 && m <= 12 && d >= 1 && d <= 31 &&
            h >= 0 && h <= 23 && mi >= 0 && mi <= 59 && s >= 0 && s <= 59) {
          rtc.adjust(DateTime(y, m, d, h, mi, s));
          Serial.println("✓ RTC updated successfully!");
        } else {
          Serial.println("✗ Invalid time values!");
        }
      } else {
        Serial.println("✗ Invalid format! Use: YYYY-MM-DD HH:MM:SS");
      }
    }
  }
}

/**
 * Output debug information based on current debug mode
 * Called continuously in main loop
 */
void printDebugInfo() {
  switch (debugMode) {
    case WATER:
      Serial.print("Water Tank: ");
      Serial.print(waterDistance);
      Serial.print(" cm, ");
      Serial.print(waterLevel);
      Serial.print("%, Age: ");
      Serial.print(millis() - lastWaterUpdate);
      Serial.print(" ms");
      if (waterSensorError) Serial.print(" [ERROR]");
      Serial.println();
      break;

   case SOIL: {
      int currentRaw = analogRead(SOIL_PIN);  // Current reading
      int averagedRaw = soilTotal / SOIL_AVG_SAMPLES;  // Averaged reading
      Serial.print("Soil: Current=");
      Serial.print(currentRaw);
      Serial.print(", Avg=");
      Serial.print(averagedRaw);
      Serial.print(", ");
      Serial.print(soilPercent);
      Serial.print("%");
      if (!soilBufferFilled) Serial.print(" (filling)");
      if (soilError) Serial.print(" [ERROR]");
      Serial.println();
    }
    break;

    case PEST:
      Serial.print("Pesticide Tank: ");
      Serial.print(pestDistance);
      Serial.print(" cm, ");
      Serial.print(pestLevel);
      Serial.print("%, Age: ");
      Serial.print(millis() - lastPestUpdate);
      Serial.print(" ms");
      if (pestSensorError) Serial.print(" [ERROR]");
      Serial.println();
      break;

    case TEMP:
      Serial.print("Temperature: ");
      Serial.print(temperature);
      Serial.print(" °C");
      if (tempError) Serial.print(" [ERROR]");
      Serial.println();
      break;

    case HUM:
      Serial.print("Humidity: ");
      Serial.print(humidity);
      Serial.print("%");
      if (humError) Serial.print(" [ERROR]");
      Serial.println();
      break;

    case PRES:
      Serial.print("Pressure: ");
      Serial.print(pressure);
      Serial.print(" hPa");
      if (PresError) Serial.print(" [ERROR]");
      Serial.println();
      break;

    case TIME: {
        DateTime now = rtc.now();
        Serial.print("Date: ");
        Serial.print(now.year());
        Serial.print("-");
        if (now.month() < 10) Serial.print("0");
        Serial.print(now.month());
        Serial.print("-");
        if (now.day() < 10) Serial.print("0");
        Serial.print(now.day());
        Serial.print("  Time: ");
        if (now.hour() < 10) Serial.print("0");
        Serial.print(now.hour());
        Serial.print(":");
        if (now.minute() < 10) Serial.print("0");
        Serial.print(now.minute());
        Serial.print(":");
        if (now.second() < 10) Serial.print("0");
        Serial.print(now.second());
        if (rtcError) Serial.print(" [ERROR]");
        Serial.println();
      }
      break;

    case GSM:
      // Read and parse SIM800 response
      if (sim800.available()) {
        String response = "";
        while (sim800.available()) {
          char c = sim800.read();
          Serial.write(c);  // Echo to serial
          response += c;
        }
        
        // Parse +CSQ response if present
        if (response.indexOf("+CSQ:") >= 0) {
          int sep1 = response.indexOf(":");
          int sep2 = response.indexOf(",");
          if (sep1 >= 0 && sep2 >= 0) {
            int rssi = response.substring(sep1 + 1, sep2).toInt();
            gsmSignal = rssi;
            gsmError = checkGSMError(rssi);
            
            Serial.print("\n[Parsed] Signal: ");
            Serial.print(gsmSignal);
            Serial.print(", Error: ");
            Serial.println(gsmError ? "TRUE" : "FALSE");
          }
        }
      }
      break;

    case GSMSIGNAL:
      checkGSMStatus();
      Serial.print("GSM Signal: ");
      Serial.print(gsmSignal);
      Serial.print(", Error: ");
      Serial.println(gsmError ? "TRUE" : "FALSE");
      break;

    default:
      break;
  }
}

/* ===============================================
 * AUTOMATION CONTROL FUNCTIONS
 * =============================================== */

/**
 * Handle automatic watering based on soil moisture
 * Implements fail-safe mechanisms:
 * - Requires valid soil and water sensors
 * - Prevents watering if tank is too low
 * - Stops immediately if sensors fail during operation
 */
void handleAutomaticWatering() {
  // START WATERING CONDITIONS
  // All conditions must be true:
  // 1. Not currently watering
  // 2. Soil sensor is working properly
  // 3. Water sensor is working properly
  // 4. Soil moisture is below threshold
  // 5. Water tank level is above low threshold
  if (!watering &&
      !soilError &&
      !waterSensorError &&
      soilPercent < WATER_WATERING_PERCENT &&
      waterLevel > WATER_LOW_PERCENT) {
    
    // Start watering
    watering = true;
    digitalWrite(WATER_RELAY, LOW);  // Relay active LOW
    showActive("Watering", "Pump ON", 4000);
    startBuzzerAlert(3, 100, 100);   // 3 short beeps
    
    Serial.println(">>> Watering STARTED");
  }

  // STOP WATERING CONDITIONS
  // Stop if ANY condition is true:
  // 1. Soil moisture reached target level
  // 2. Water tank level is too low
  if (watering && 
      (soilPercent >= WATER_WATERING_PERCENT || waterLevel <= WATER_LOW_PERCENT)) {
    
    // Stop watering
    watering = false;
    digitalWrite(WATER_RELAY, HIGH);  // Relay inactive HIGH
    
    // Display appropriate message
    if (soilPercent >= WATER_WATERING_PERCENT) {
      showActive("Watering", "Complete", 4000);
      Serial.println(">>> Watering COMPLETE (soil satisfied)");
    } else {
      showActive("Watering", "Tank Low!", 4000);
      Serial.println(">>> Watering STOPPED (tank low)");
    }
  }
}

/**
 * Handle scheduled pesticide spraying
 * Implements RTC-based timing and fail-safe mechanisms:
 * - Requires valid RTC and pesticide sensor
 * - Sprays at fixed intervals (PEST_INTERVAL_MINUTES)
 * - Fixed spray duration (PEST_SPRAY_DURATION_MS)
 * - Prevents spraying if tank is too low
 * - Stops immediately if sensors fail during operation
 */
void handleScheduledSpraying() {
  DateTime now = rtc.now();
  unsigned long currentMinutes = now.unixtime() / 60;
  unsigned long minutesSinceLastSpray = currentMinutes - lastPesticideTime;

  // START SPRAYING CONDITIONS
  // All conditions must be true:
  // 1. Not currently spraying
  // 2. Pesticide sensor is working properly
  // 3. RTC is working properly
  // 4. Enough time has passed since last spray
  // 5. Pesticide tank level is above low threshold
  if (!spraying &&
      !pestSensorError &&
      !rtcError &&
      minutesSinceLastSpray >= PEST_INTERVAL_MINUTES &&
      pestLevel > WATER_LOW_PERCENT) {
    
    // Start spraying
    spraying = true;
    sprayStart = millis();
    digitalWrite(PEST_RELAY, LOW);  // Relay active LOW
    showActive("Pesticide", "Spraying", PEST_SPRAY_DURATION_MS);
    startBuzzerAlert(5, 50, 50);    // 5 fast beeps
    
    Serial.println(">>> Pesticide spray STARTED");
  }

  // STOP SPRAYING CONDITIONS
  // Stop if ANY condition is true:
  // 1. Spray duration completed
  // 2. Pesticide tank level is too low
  if (spraying && 
      (millis() - sprayStart >= PEST_SPRAY_DURATION_MS || pestLevel <= WATER_LOW_PERCENT)) {
    
    // Stop spraying
    spraying = false;
    digitalWrite(PEST_RELAY, HIGH);  // Relay inactive HIGH
    
    // Update timer only if spray completed successfully
    if (millis() - sprayStart >= PEST_SPRAY_DURATION_MS) {
      lastPesticideTime = currentMinutes;
      Serial.println(">>> Pesticide spray COMPLETE");
    } else {
      showActive("Spraying", "Tank Low!", 3000);
      Serial.println(">>> Pesticide spray STOPPED (tank low)");
    }
  }
}

/**
 * Handle tank low-level alerts
 * Triggers buzzer alerts when tank levels drop below threshold
 * Uses alert flags to prevent repeated alerts
 */
void handleTankLevelAlerts() {
  // Water tank low alert
  if (waterLevel <= WATER_LOW_PERCENT && !waterSensorError) {
    if (!waterLowAlerted) {
      startBuzzerAlert(15, 100, 100);  // 15 medium beeps
      waterLowAlerted = true;
      Serial.println("!!! Water tank LOW");
    }
  } else {
    waterLowAlerted = false;  // Reset when level recovers
  }

  // Pesticide tank low alert
  if (pestLevel <= WATER_LOW_PERCENT && !pestSensorError) {
    if (!pestLowAlerted) {
      startBuzzerAlert(20, 50, 50);  // 20 fast beeps
      pestLowAlerted = true;
      Serial.println("!!! Pesticide tank LOW");
    }
  } else {
    pestLowAlerted = false;  // Reset when level recovers
  }
}

/**
 * Emergency stop for all outputs when critical sensors fail
 * This is a fail-safe mechanism to prevent damage
 */
void handleSensorErrorEmergencyStop() {
  // Stop watering if soil or water sensor fails
  if ((waterSensorError || soilError) && watering) {
    digitalWrite(WATER_RELAY, HIGH);
    watering = false;
    showActive("ERROR: Water", "System Stopped", 5000);
    Serial.println("!!! EMERGENCY STOP: Watering (sensor error)");
  }

  // Stop spraying if pesticide sensor or RTC fails
  if ((pestSensorError || rtcError) && spraying) {
    digitalWrite(PEST_RELAY, HIGH);
    spraying = false;
    showActive("ERROR: Pest", "System Stopped", 5000);
    Serial.println("!!! EMERGENCY STOP: Spraying (sensor error)");
  }
}

/**
 * Display sensor error information on LCD
 * Only shows if no active message is currently displayed
 */
void handleSensorErrorDisplay(bool anySensorError) {
  if (!anySensorError) return;
  if (activeDisplay) return;  // Don't interrupt active messages

  // Build error message string
  String errorMsg = "";
  if (soilError) errorMsg += "Soil ";
  if (waterSensorError) errorMsg += "Water ";
  if (pestSensorError) errorMsg += "Pest ";
  if (tempError) errorMsg += "Temp ";
  if (humError) errorMsg += "Hum ";
  if (PresError) errorMsg += "Pres ";
  if (rtcError) errorMsg += "RTC ";
  if(gsmError) errorMsg += "GSM ";
  
  errorMsg.trim();
  if (errorMsg == "") errorMsg = "Unknown";

  showActive("Sensor Error", errorMsg.c_str(), 5000);
}

/* ===============================================
 * ARDUINO SETUP FUNCTION
 * =============================================== */
void setup() {
  // Initialize serial communication
  Serial.begin(115200);
  Serial.println("\n=================================");
  Serial.println("  HydroGuard System Initializing");
  Serial.println("=================================\n");

  // Initialize I2C bus
  Wire.begin(21, 22);

  // Initialize LCD
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("HydroGuard v2.0");
  lcd.setCursor(0, 1);
  lcd.print("Initializing...");
  delay(2000);

  // Initialize GSM module
  sim800.begin(9600, SERIAL_8N1, SIM800_RX, SIM800_TX);
  sim800.setTimeout(2000); // optional, just in case
  // disable echo and confirm module is alive
  sim800.println("ATE0");
  delay(200);
  sim800.println("AT");
  delay(200);
  // flush any leftovers
  while (sim800.available()) sim800.read();
  Serial.println("✓ GSM module init: echo disabled and AT sent");

  delay(3000);
  Serial.println("✓ GSM module initialized");
  lcd.setCursor(0, 1);
  lcd.print("GSM Ready      ");
  delay(1000);

  // Configure digital pins
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(WATER_RELAY, OUTPUT);
  pinMode(PEST_RELAY, OUTPUT);
  pinMode(RGB_R_PIN, OUTPUT);
  pinMode(RGB_G_PIN, OUTPUT);
  pinMode(RGB_B_PIN, OUTPUT);
  pinMode(SOIL_PIN, INPUT);

  // Set initial states
  rgbOff();
  digitalWrite(WATER_RELAY, HIGH);  // Relays inactive HIGH
  digitalWrite(PEST_RELAY, HIGH);
  digitalWrite(BUZZER_PIN, LOW);
  Serial.println("✓ GPIO configured");

  // Configure ultrasonic sensors
  pinMode(waterUS.trig, OUTPUT);
  pinMode(waterUS.echo, INPUT);
  pinMode(pestUS.trig, OUTPUT);
  pinMode(pestUS.echo, INPUT);

  // Attach interrupts for ultrasonic sensors
  attachInterrupt(digitalPinToInterrupt(WATER_ECHO), echoISRWater, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PEST_ECHO), echoISRPest, CHANGE);
  Serial.println("✓ Ultrasonic sensors configured");

  // Initialize sensors
  if (!aht.begin()) {
    Serial.println("✗ AHT sensor not found!");
  } else {
    Serial.println("✓ AHT sensor initialized");
  }

  if (!bmp.begin(0x77)) {
    Serial.println("✗ BMP280 not found!");
  } else {
    Serial.println("✓ BMP280 sensor initialized");
  }

  if (!rtc.begin()) {
    Serial.println("✗ RTC not found!");
  } else {
    Serial.println("✓ RTC initialized");
  }

  DateTime now = rtc.now();
  if (checkRTCError(now)) {
    Serial.println("⚠ WARNING: RTC data invalid!");
    Serial.println("  Please check RTC module connection or battery");
    Serial.println("  Pesticide spraying will be DISABLED");
    
    lcd.clear();
    lcd.print("RTC ERROR!");
    lcd.setCursor(0, 1);
    lcd.print("Check Module");
    delay(3000);
  }

  // Initialize soil sensor averaging buffer
  for (int i = 0; i < SOIL_AVG_SAMPLES; i++) {
    soilReadings[i] = 0;
  }
  soilReadIndex = 0;
  soilTotal = 0;
  soilBufferFilled = false;

  // Initialize pesticide spray timer
  lastPesticideTime = now.unixtime() / 60;

  // System ready
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("System Ready!");
  delay(2000);
  lcd.clear();

  Serial.println("\n=================================");
  Serial.println("  System Ready");
  Serial.println("=================================");
  Serial.println("\nSerial Commands:");
  Serial.println("  debug - Show debug menu");
  Serial.println("  water, soil, pest, temp, hum, pres, time, gsm, gsmsignal - Debug modes");
  Serial.println("  exit  - Exit debug mode\n");
}

/* ===============================================
 * ARDUINO MAIN LOOP
 * =============================================== */
void loop() {
  /* =========================================
   * SECTION 1: INPUT HANDLING
   * ========================================= */
  
  // Handle serial commands
  handleSerial();

  // Check GSM status periodically (every 10 seconds)
  if (millis() - lastGSMCheck > 5000) {
    lastGSMCheck = millis();
    checkGSMStatus();
  }

  // Update GSM error status based on current signal
  gsmError = checkGSMError(gsmSignal);

  /* =========================================
   * SECTION 2: SENSOR DATA ACQUISITION
   * ========================================= */
  
  // Read ultrasonic sensors (non-blocking)
  triggerUltrasonic(waterUS);
  triggerUltrasonic(pestUS);
  updateUltrasonic(waterUS, lastWaterUpdate);
  updateUltrasonic(pestUS, lastPestUpdate);
  
  // Calculate tank levels
  waterDistance = waterUS.distance;
  pestDistance = pestUS.distance;
  waterLevel = levelFromCM(waterDistance, WATER_FULL_CM, WATER_EMPTY_CM);
  pestLevel = levelFromCM(pestDistance, PEST_FULL_CM, PEST_EMPTY_CM);

  // Read soil moisture sensor
  int soilRaw = readSoilAverage();
  soilPercent = constrain(map(soilRaw, SOIL_DRY, SOIL_WET, 0, 100), 0, 100);

  // Read temperature and humidity
  sensors_event_t humEvent, tempEvent;
  aht.getEvent(&humEvent, &tempEvent);
  temperature = tempEvent.temperature;
  humidity = humEvent.relative_humidity;

  // Read atmospheric pressure
  pressure = bmp.readPressure() / 100.0F;  // Convert Pa to hPa

  // Get current time
  DateTime now = rtc.now();

  /* =========================================
   * SECTION 3: SENSOR ERROR DETECTION
   * ========================================= */
  
  soilError = checkSoilError(soilRaw);
  waterSensorError = checkUltrasonicError(waterDistance, waterLevel, lastWaterUpdate);
  pestSensorError = checkUltrasonicError(pestDistance, pestLevel, lastPestUpdate);
  tempError = checkTempError(temperature);
  humError = checkHumError(humidity);
  PresError = checkPresError(pressure);
  rtcError = checkRTCError(now);

  bool anySensorError = soilError || waterSensorError || pestSensorError || 
                        tempError || humError || PresError || rtcError || gsmError;

  /* =========================================
   * SECTION 4: FAIL-SAFE EMERGENCY STOP
   * ========================================= */
  
  // CRITICAL: Stop all outputs if sensors fail
  // This must happen BEFORE any automation logic
  handleSensorErrorEmergencyStop();

  /* =========================================
   * SECTION 5: AUTOMATION CONTROL
   * ========================================= */
  
  // Handle automatic watering (with safety checks)
  handleAutomaticWatering();

  // Handle scheduled pesticide spraying (with safety checks)
  handleScheduledSpraying();

  // Handle tank level alerts
  handleTankLevelAlerts();

  /* =========================================
   * SECTION 6: OUTPUT UPDATES
   * ========================================= */
  
  // Update buzzer (non-blocking)
  updateBuzzer();

  // Update RGB LED priority and color
  updateRGBPriority(
    anySensorError,
    waterLevel <= WATER_LOW_PERCENT && !waterSensorError,
    pestLevel <= WATER_LOW_PERCENT && !pestSensorError,
    watering,
    spraying
  );

  // Handle RGB idle cycling
  if (rgbPriority == RGB_IDLE) {
    rgbIdleLoop();
  }
  
  // Update RGB blinking (non-blocking)
  rgbUpdate();

  /* =========================================
   * SECTION 7: DISPLAY UPDATES
   * ========================================= */
  
  // Update LCD display
  if (activeDisplay) {
    // Check if active message has expired
    if (millis() > activeUntil) {
      activeDisplay = false;
      lcd.clear();
    }
  } else {
    // Show rotating idle screens
    showIdle();
  }

  // Display sensor error information
  handleSensorErrorDisplay(anySensorError);

  /* =========================================
   * SECTION 8: DEBUG OUTPUT
   * ========================================= */
  
  // Print debug information based on current mode
  printDebugInfo();

  /* =========================================
   * SECTION 9: LOOP DELAY
   * ========================================= */
  
  // Small delay to prevent overwhelming the system
  // All functions are non-blocking, so this is safe
  delay(200);
}

/* ===============================================
 * END OF PROGRAM
 * =============================================== */
