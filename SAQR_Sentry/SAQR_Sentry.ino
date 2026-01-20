/**
 * ============================================================================
 * PROJECT S.A.Q.R. - Smart Advanced Quick Responsive
 * FIRMWARE: THE SENTRY (ESP32-WROOM-32)
 * ============================================================================
 * 
 * Role: The "Security Guard" - Manages GPS tracking, Gyroscopic theft detection,
 *       GSM SMS alerts, crash detection, and lighting control.
 * 
 * Hardware Configuration:
 * - MPU-6500 Gyroscope/Accelerometer (I2C)
 * - HMC5883L Compass (I2C)
 * - GP-01 GPS Module (UART2)
 * - IoT-GA6-B GSM Module (UART1)
 * - Active Buzzer (Pin 13 via Transistor)
 * - Inter-chip UART to Pilot Board
 * 
 * FINITE STATE MACHINE:
 * =====================
 * State 1: RIDE MODE
 *   - Normal operation during cycling
 *   - Log GPS data continuously
 *   - Monitor gyro for crash detection (high G-force impact)
 *   - Send telemetry to Pilot
 * 
 * State 2: ARMED MODE (Roost Mode)
 *   - Activated when parked (via phone command)
 *   - Ultra-sensitive gyro monitoring for movement/vibration
 *   - Trigger alarm and send SMS if movement detected
 * 
 * Author: Project S.A.Q.R. Team
 * License: MIT
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <HardwareSerial.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <TinyGPSPlus.h>
#include <ArduinoJson.h>

// ============================================================================
// PIN DEFINITIONS
// ============================================================================

// I2C Pins (Default ESP32)
#define I2C_SDA             21
#define I2C_SCL             22

// GPS Module (UART2)
#define GPS_RX              16      // ESP32 RX <- GPS TX
#define GPS_TX              17      // ESP32 TX -> GPS RX

// GSM Module (UART1)
#define GSM_RX              26      // ESP32 RX <- GSM TX
#define GSM_TX              27      // ESP32 TX -> GSM RX

// Inter-Chip Communication (to Pilot)
#define PILOT_RX            3       // ESP32 RX <- Pilot TX (GPIO3 = RX0)
#define PILOT_TX            1       // ESP32 TX -> Pilot RX (GPIO1 = TX0)

// Output Pins
#define BUZZER_PIN          13      // Active buzzer via transistor
#define LED_STATUS_PIN      2       // Onboard LED for status

// Analog Inputs
#define BATT_ADC_PIN        34      // Battery voltage divider
#define LIGHT_SENSOR_PIN    35      // Ambient light sensor (optional)

// ============================================================================
// CONSTANTS & CONFIGURATION
// ============================================================================

// Serial Baud Rates
#define DEBUG_BAUD          115200
#define GPS_BAUD            9600
#define GSM_BAUD            115200
#define PILOT_BAUD          115200

// Timing (milliseconds)
#define PILOT_SEND_INTERVAL     1000    // Send telemetry to Pilot every 1 second
#define GPS_READ_INTERVAL       100     // GPS read rate
#define GYRO_READ_INTERVAL      50      // Gyro read rate (20 Hz)
#define ARMED_CHECK_INTERVAL    20      // Fast check in armed mode (50 Hz)
#define GSM_CHECK_INTERVAL      5000    // GSM status check
#define HEARTBEAT_INTERVAL      500     // Status LED blink

// Crash Detection Thresholds
#define CRASH_G_THRESHOLD       4.0f    // G-force threshold for crash (4G)
#define CRASH_CONFIRM_TIME      100     // ms - Must sustain high-G for confirmation

// Theft Detection Thresholds (Armed Mode)
#define ARMED_ACCEL_THRESHOLD   0.3f    // G - Very sensitive movement detection
#define ARMED_GYRO_THRESHOLD    10.0f   // deg/s - Rotation detection
#define ARMED_TRIGGER_COUNT     3       // Number of triggers before alarm

// Buzzer Patterns (times in ms)
#define ALARM_ON_TIME           200
#define ALARM_OFF_TIME          100
#define ALARM_CYCLES            10

// GSM Configuration
#define GSM_INIT_TIMEOUT        30000   // 30 seconds for GSM init
#define SMS_COOLDOWN            60000   // Minimum 60 seconds between SMS

// Emergency Contact (CHANGE THIS!)
const char* EMERGENCY_PHONE = "+201234567890";  // Replace with actual number

// ============================================================================
// ENUMERATIONS & DATA STRUCTURES
// ============================================================================

// System States (Finite State Machine)
enum SystemState {
    STATE_INIT,         // System initialization
    STATE_RIDE,         // Normal riding mode
    STATE_ARMED,        // Theft detection mode
    STATE_ALARM,        // Active alarm state
    STATE_CRASH,        // Crash detected
    STATE_ERROR         // System error
};

// GSM States
enum GSMState {
    GSM_UNINIT,
    GSM_INITIALIZING,
    GSM_READY,
    GSM_SENDING,
    GSM_ERROR
};

// GPS Data Structure
struct GPSData {
    double latitude;
    double longitude;
    float speed;            // km/h
    float altitude;         // meters
    float course;           // degrees
    uint8_t satellites;
    bool valid;
    unsigned long lastUpdate;
};

// IMU Data Structure
struct IMUData {
    float accelX, accelY, accelZ;   // m/s²
    float gyroX, gyroY, gyroZ;       // rad/s
    float totalAccel;                // Total acceleration magnitude (G)
    float totalGyro;                 // Total angular velocity (deg/s)
    bool valid;
};

// Compass Data
struct CompassData {
    float heading;          // degrees (0-360)
    bool valid;
};

// System Telemetry
struct Telemetry {
    float batteryVoltage;
    GPSData gps;
    IMUData imu;
    CompassData compass;
    bool crashDetected;
    SystemState state;
};

// ============================================================================
// GLOBAL OBJECTS
// ============================================================================

// Serial ports
HardwareSerial GPSSerial(2);        // UART2 for GPS
HardwareSerial GSMSerial(1);        // UART1 for GSM

// Sensors
Adafruit_MPU6050 mpu;
TinyGPSPlus gps;

// System state
SystemState currentState = STATE_INIT;
GSMState gsmState = GSM_UNINIT;

// Data structures
Telemetry telemetry;

// Timing variables
unsigned long lastPilotSend = 0;
unsigned long lastGPSRead = 0;
unsigned long lastGyroRead = 0;
unsigned long lastGSMCheck = 0;
unsigned long lastHeartbeat = 0;
unsigned long lastSMSSent = 0;
unsigned long crashStartTime = 0;
unsigned long stateEntryTime = 0;

// Armed mode variables
uint8_t armedTriggerCount = 0;
unsigned long lastArmedCheck = 0;

// Alarm control
bool alarmActive = false;
unsigned long alarmStartTime = 0;
uint8_t alarmCycleCount = 0;
bool buzzerState = false;
unsigned long lastBuzzerToggle = 0;

// GSM buffer
String gsmBuffer = "";
bool gsmInitialized = false;

// Pilot command buffer
String pilotBuffer = "";

// JSON document
StaticJsonDocument<256> jsonDoc;

// ============================================================================
// FUNCTION PROTOTYPES
// ============================================================================

// Initialization
void initializePins();
void initializeSerials();
void initializeIMU();
void initializeGSM();

// State Machine
void runStateMachine();
void enterState(SystemState newState);
void stateInit();
void stateRide();
void stateArmed();
void stateAlarm();
void stateCrash();

// Sensor Reading
void readGPS();
void readIMU();
void readCompass();
float readBatteryVoltage();

// Detection
bool checkCrash();
bool checkTheftMovement();

// Communication
void sendTelemetryToPilot();
void readPilotCommands();
void parsePilotCommand(String& cmd);

// GSM Functions
void processGSM();
void sendSMS(const char* message);
void parseGSMResponse();

// Alarm Functions
void triggerAlarm();
void updateAlarm();
void stopAlarm();

// Utilities
void updateHeartbeat();
String getGoogleMapsLink();

// ============================================================================
// SETUP
// ============================================================================

void setup() {
    // Debug serial
    Serial.begin(DEBUG_BAUD);
    while (!Serial && millis() < 3000);
    
    Serial.println(F(""));
    Serial.println(F("============================================"));
    Serial.println(F("  PROJECT S.A.Q.R. - THE SENTRY"));
    Serial.println(F("  Smart Advanced Quick Responsive"));
    Serial.println(F("============================================"));
    Serial.println(F(""));
    
    initializePins();
    initializeSerials();
    initializeIMU();
    
    // Initialize telemetry
    telemetry.batteryVoltage = 0;
    telemetry.crashDetected = false;
    telemetry.gps.valid = false;
    telemetry.imu.valid = false;
    telemetry.compass.valid = false;
    
    // Start GSM initialization (non-blocking)
    initializeGSM();
    
    // Enter ride mode
    enterState(STATE_RIDE);
    
    Serial.println(F("[SENTRY] System initialized. Entering RIDE mode."));
}

// ============================================================================
// MAIN LOOP (Non-blocking)
// ============================================================================

void loop() {
    unsigned long currentMillis = millis();
    
    // ========================================================================
    // SENSOR READING (Always active)
    // ========================================================================
    
    // Read GPS
    if (currentMillis - lastGPSRead >= GPS_READ_INTERVAL) {
        lastGPSRead = currentMillis;
        readGPS();
    }
    
    // Read IMU
    uint32_t gyroInterval = (currentState == STATE_ARMED) ? 
                            ARMED_CHECK_INTERVAL : GYRO_READ_INTERVAL;
    if (currentMillis - lastGyroRead >= gyroInterval) {
        lastGyroRead = currentMillis;
        readIMU();
    }
    
    // Read battery
    telemetry.batteryVoltage = readBatteryVoltage();
    
    // ========================================================================
    // STATE MACHINE
    // ========================================================================
    
    runStateMachine();
    
    // ========================================================================
    // COMMUNICATION
    // ========================================================================
    
    // Send telemetry to Pilot
    if (currentMillis - lastPilotSend >= PILOT_SEND_INTERVAL) {
        lastPilotSend = currentMillis;
        sendTelemetryToPilot();
    }
    
    // Read commands from Pilot
    readPilotCommands();
    
    // Process GSM responses
    processGSM();
    
    // ========================================================================
    // HOUSEKEEPING
    // ========================================================================
    
    // Update alarm (if active)
    if (alarmActive) {
        updateAlarm();
    }
    
    // Status LED heartbeat
    if (currentMillis - lastHeartbeat >= HEARTBEAT_INTERVAL) {
        lastHeartbeat = currentMillis;
        updateHeartbeat();
    }
}

// ============================================================================
// INITIALIZATION FUNCTIONS
// ============================================================================

void initializePins() {
    Serial.println(F("[SENTRY] Initializing GPIO pins..."));
    
    // Output pins
    pinMode(BUZZER_PIN, OUTPUT);
    pinMode(LED_STATUS_PIN, OUTPUT);
    
    digitalWrite(BUZZER_PIN, LOW);
    digitalWrite(LED_STATUS_PIN, LOW);
    
    // Analog inputs
    pinMode(BATT_ADC_PIN, INPUT);
    pinMode(LIGHT_SENSOR_PIN, INPUT);
    
    Serial.println(F("[SENTRY] GPIO initialized."));
}

void initializeSerials() {
    Serial.println(F("[SENTRY] Initializing UART ports..."));
    
    // GPS (UART2)
    GPSSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX, GPS_TX);
    Serial.printf("[SENTRY] GPS UART initialized (RX:%d, TX:%d, Baud:%d)\n", 
                  GPS_RX, GPS_TX, GPS_BAUD);
    
    // GSM (UART1)
    GSMSerial.begin(GSM_BAUD, SERIAL_8N1, GSM_RX, GSM_TX);
    Serial.printf("[SENTRY] GSM UART initialized (RX:%d, TX:%d, Baud:%d)\n", 
                  GSM_RX, GSM_TX, GSM_BAUD);
    
    Serial.println(F("[SENTRY] All UART ports initialized."));
}

void initializeIMU() {
    Serial.println(F("[SENTRY] Initializing IMU (MPU-6500)..."));
    
    Wire.begin(I2C_SDA, I2C_SCL);
    
    if (!mpu.begin()) {
        Serial.println(F("[SENTRY] ERROR: MPU-6500 not found!"));
        telemetry.imu.valid = false;
        return;
    }
    
    // Configure MPU-6500
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);   // ±8G range for crash detection
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);        // ±500 deg/s
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);     // Low-pass filter
    
    telemetry.imu.valid = true;
    Serial.println(F("[SENTRY] MPU-6500 initialized successfully."));
}

void initializeGSM() {
    Serial.println(F("[SENTRY] Initializing GSM module (GA6-B)..."));
    
    gsmState = GSM_INITIALIZING;
    
    // Send AT command to check module
    GSMSerial.println("AT");
    
    // Note: Actual initialization continues in processGSM()
}

// ============================================================================
// STATE MACHINE
// ============================================================================

void runStateMachine() {
    switch (currentState) {
        case STATE_INIT:
            stateInit();
            break;
            
        case STATE_RIDE:
            stateRide();
            break;
            
        case STATE_ARMED:
            stateArmed();
            break;
            
        case STATE_ALARM:
            stateAlarm();
            break;
            
        case STATE_CRASH:
            stateCrash();
            break;
            
        case STATE_ERROR:
            // Stay in error state until reset
            break;
    }
}

void enterState(SystemState newState) {
    if (newState == currentState) return;
    
    Serial.printf("[FSM] State transition: %d -> %d\n", currentState, newState);
    
    // Exit current state
    switch (currentState) {
        case STATE_ALARM:
            stopAlarm();
            break;
        default:
            break;
    }
    
    // Enter new state
    currentState = newState;
    stateEntryTime = millis();
    
    switch (newState) {
        case STATE_RIDE:
            Serial.println(F("[FSM] Entering RIDE mode"));
            armedTriggerCount = 0;
            break;
            
        case STATE_ARMED:
            Serial.println(F("[FSM] Entering ARMED mode (Roost)"));
            armedTriggerCount = 0;
            // Chirp buzzer to confirm arming
            digitalWrite(BUZZER_PIN, HIGH);
            delay(100);  // Brief blocking delay OK for feedback
            digitalWrite(BUZZER_PIN, LOW);
            delay(100);
            digitalWrite(BUZZER_PIN, HIGH);
            delay(100);
            digitalWrite(BUZZER_PIN, LOW);
            break;
            
        case STATE_ALARM:
            Serial.println(F("[FSM] Entering ALARM state"));
            triggerAlarm();
            break;
            
        case STATE_CRASH:
            Serial.println(F("[FSM] CRASH DETECTED!"));
            telemetry.crashDetected = true;
            break;
            
        default:
            break;
    }
}

/**
 * STATE: INIT
 * Waiting for system initialization to complete
 */
void stateInit() {
    // Transition to RIDE once everything is ready
    if (telemetry.imu.valid) {
        enterState(STATE_RIDE);
    }
    
    // Timeout after 10 seconds
    if (millis() - stateEntryTime > 10000) {
        Serial.println(F("[FSM] Init timeout, proceeding to RIDE"));
        enterState(STATE_RIDE);
    }
}

/**
 * STATE: RIDE
 * Normal cycling operation
 * - Monitor for crashes
 * - Log GPS data
 * - Send telemetry
 */
void stateRide() {
    // Check for crash
    if (checkCrash()) {
        enterState(STATE_CRASH);
        return;
    }
    
    // State can be changed to ARMED via Pilot command
}

/**
 * STATE: ARMED (Roost Mode)
 * Theft detection when parked
 * - Ultra-sensitive movement detection
 * - Trigger alarm on movement
 */
void stateArmed() {
    // Check for movement/vibration
    if (checkTheftMovement()) {
        armedTriggerCount++;
        Serial.printf("[ARMED] Movement detected! Count: %d/%d\n", 
                      armedTriggerCount, ARMED_TRIGGER_COUNT);
        
        if (armedTriggerCount >= ARMED_TRIGGER_COUNT) {
            enterState(STATE_ALARM);
        }
    }
    
    // Decay trigger count over time (1 per second)
    static unsigned long lastDecay = 0;
    if (millis() - lastDecay > 1000 && armedTriggerCount > 0) {
        lastDecay = millis();
        armedTriggerCount--;
    }
}

/**
 * STATE: ALARM
 * Active theft alarm
 * - Sound buzzer
 * - Send SMS alert
 */
void stateAlarm() {
    // Send SMS (with cooldown)
    if (millis() - lastSMSSent > SMS_COOLDOWN) {
        String smsMessage = "WARNING: SAQR Bike Movement Detected!\n";
        smsMessage += "Location: " + getGoogleMapsLink();
        sendSMS(smsMessage.c_str());
        lastSMSSent = millis();
    }
    
    // Alarm duration check (auto-stop after 30 seconds)
    if (millis() - alarmStartTime > 30000) {
        // Return to armed mode
        enterState(STATE_ARMED);
    }
}

/**
 * STATE: CRASH
 * Crash detected - send emergency alert
 */
void stateCrash() {
    static bool crashSMSSent = false;
    
    if (!crashSMSSent) {
        String smsMessage = "EMERGENCY: SAQR Crash Detected!\n";
        smsMessage += "Location: " + getGoogleMapsLink();
        smsMessage += "\nPlease check on the rider!";
        sendSMS(smsMessage.c_str());
        crashSMSSent = true;
    }
    
    // Pulse buzzer in crash mode
    static unsigned long lastPulse = 0;
    if (millis() - lastPulse > 1000) {
        lastPulse = millis();
        digitalWrite(BUZZER_PIN, HIGH);
        // Note: Will turn off in next iteration
    } else if (millis() - lastPulse > 200) {
        digitalWrite(BUZZER_PIN, LOW);
    }
    
    // Crash state persists until manual reset or timeout (5 minutes)
    if (millis() - stateEntryTime > 300000) {
        crashSMSSent = false;
        telemetry.crashDetected = false;
        enterState(STATE_RIDE);
    }
}

// ============================================================================
// SENSOR READING FUNCTIONS
// ============================================================================

/**
 * Reads GPS data using TinyGPS++ library
 */
void readGPS() {
    while (GPSSerial.available() > 0) {
        char c = GPSSerial.read();
        gps.encode(c);
    }
    
    // Update telemetry if GPS has valid data
    if (gps.location.isValid()) {
        telemetry.gps.latitude = gps.location.lat();
        telemetry.gps.longitude = gps.location.lng();
        telemetry.gps.valid = true;
        telemetry.gps.lastUpdate = millis();
    }
    
    if (gps.speed.isValid()) {
        telemetry.gps.speed = gps.speed.kmph();
    }
    
    if (gps.altitude.isValid()) {
        telemetry.gps.altitude = gps.altitude.meters();
    }
    
    if (gps.course.isValid()) {
        telemetry.gps.course = gps.course.deg();
    }
    
    if (gps.satellites.isValid()) {
        telemetry.gps.satellites = gps.satellites.value();
    }
    
    // Mark as invalid if no update in 5 seconds
    if (millis() - telemetry.gps.lastUpdate > 5000) {
        telemetry.gps.valid = false;
    }
}

/**
 * Reads IMU (accelerometer and gyroscope) data
 */
void readIMU() {
    if (!telemetry.imu.valid) return;
    
    sensors_event_t accel, gyro, temp;
    mpu.getEvent(&accel, &gyro, &temp);
    
    // Store raw values
    telemetry.imu.accelX = accel.acceleration.x;
    telemetry.imu.accelY = accel.acceleration.y;
    telemetry.imu.accelZ = accel.acceleration.z;
    
    telemetry.imu.gyroX = gyro.gyro.x;
    telemetry.imu.gyroY = gyro.gyro.y;
    telemetry.imu.gyroZ = gyro.gyro.z;
    
    // Calculate total acceleration magnitude (in G)
    float accelMag = sqrtf(
        telemetry.imu.accelX * telemetry.imu.accelX +
        telemetry.imu.accelY * telemetry.imu.accelY +
        telemetry.imu.accelZ * telemetry.imu.accelZ
    );
    telemetry.imu.totalAccel = accelMag / 9.81f;  // Convert to G
    
    // Calculate total angular velocity (in deg/s)
    telemetry.imu.totalGyro = sqrtf(
        telemetry.imu.gyroX * telemetry.imu.gyroX +
        telemetry.imu.gyroY * telemetry.imu.gyroY +
        telemetry.imu.gyroZ * telemetry.imu.gyroZ
    ) * 57.2958f;  // Convert rad/s to deg/s
}

/**
 * Reads compass heading (HMC5883L)
 * Note: Simplified implementation - full implementation would need calibration
 */
void readCompass() {
    // HMC5883L reading would go here
    // For now, use GPS course as fallback
    if (telemetry.gps.valid && telemetry.gps.speed > 2.0f) {
        telemetry.compass.heading = telemetry.gps.course;
        telemetry.compass.valid = true;
    }
}

/**
 * Reads battery voltage through voltage divider
 * Assuming: Vbatt -> 100K -> ADC -> 22K -> GND
 * Divider ratio: (100K + 22K) / 22K = 5.545
 */
float readBatteryVoltage() {
    const float ADC_RESOLUTION = 4095.0f;
    const float ADC_VREF = 3.3f;
    const float DIVIDER_RATIO = 5.545f;
    const int SAMPLES = 10;
    
    // Average multiple samples for stability
    long sum = 0;
    for (int i = 0; i < SAMPLES; i++) {
        sum += analogRead(BATT_ADC_PIN);
    }
    float avgADC = (float)sum / SAMPLES;
    
    float voltage = (avgADC / ADC_RESOLUTION) * ADC_VREF * DIVIDER_RATIO;
    
    return voltage;
}

// ============================================================================
// DETECTION FUNCTIONS
// ============================================================================

/**
 * Checks for crash conditions based on high G-force impact
 */
bool checkCrash() {
    if (!telemetry.imu.valid) return false;
    
    // Check if acceleration exceeds crash threshold
    if (telemetry.imu.totalAccel > CRASH_G_THRESHOLD) {
        if (crashStartTime == 0) {
            crashStartTime = millis();
        }
        
        // Confirm crash if sustained for CRASH_CONFIRM_TIME
        if (millis() - crashStartTime >= CRASH_CONFIRM_TIME) {
            crashStartTime = 0;
            return true;
        }
    } else {
        crashStartTime = 0;
    }
    
    return false;
}

/**
 * Checks for theft-related movement when in ARMED mode
 */
bool checkTheftMovement() {
    if (!telemetry.imu.valid) return false;
    
    // Calculate deviation from rest (1G due to gravity)
    float accelDeviation = fabsf(telemetry.imu.totalAccel - 1.0f);
    
    // Check acceleration threshold
    if (accelDeviation > ARMED_ACCEL_THRESHOLD) {
        Serial.printf("[ARMED] Accel deviation: %.3f G\n", accelDeviation);
        return true;
    }
    
    // Check gyroscope threshold
    if (telemetry.imu.totalGyro > ARMED_GYRO_THRESHOLD) {
        Serial.printf("[ARMED] Gyro movement: %.1f deg/s\n", telemetry.imu.totalGyro);
        return true;
    }
    
    return false;
}

// ============================================================================
// COMMUNICATION FUNCTIONS
// ============================================================================

/**
 * Sends telemetry data to Pilot board via UART
 * Format: JSON string terminated with newline
 */
void sendTelemetryToPilot() {
    jsonDoc.clear();
    
    // Battery voltage
    jsonDoc["bat"] = round(telemetry.batteryVoltage * 10) / 10.0;
    
    // GPS data
    if (telemetry.gps.valid) {
        jsonDoc["lat"] = telemetry.gps.latitude;
        jsonDoc["lon"] = telemetry.gps.longitude;
        jsonDoc["spd"] = round(telemetry.gps.speed * 10) / 10.0;
        jsonDoc["gps"] = 1;
    } else {
        jsonDoc["gps"] = 0;
    }
    
    // Status flags
    jsonDoc["crash"] = telemetry.crashDetected ? 1 : 0;
    jsonDoc["arm"] = (currentState == STATE_ARMED || currentState == STATE_ALARM) ? 1 : 0;
    jsonDoc["state"] = (int)currentState;
    
    // IMU summary
    jsonDoc["accel"] = round(telemetry.imu.totalAccel * 100) / 100.0;
    jsonDoc["gyro"] = round(telemetry.imu.totalGyro * 10) / 10.0;
    
    // Serialize and send
    String output;
    serializeJson(jsonDoc, output);
    
    // Send via default Serial (connected to Pilot)
    Serial.println(output);
    
    #ifdef DEBUG_TELEMETRY
    Serial.print("[TELEMETRY] ");
    Serial.println(output);
    #endif
}

/**
 * Reads and processes commands from Pilot board
 */
void readPilotCommands() {
    while (Serial.available()) {
        char c = Serial.read();
        
        if (c == '\n') {
            if (pilotBuffer.length() > 0) {
                parsePilotCommand(pilotBuffer);
                pilotBuffer = "";
            }
        } else if (c >= 32 && c < 127) {
            pilotBuffer += c;
            
            // Prevent buffer overflow
            if (pilotBuffer.length() > 128) {
                pilotBuffer = "";
            }
        }
    }
}

/**
 * Parses command received from Pilot
 * Commands:
 *   {"cmd":"arm"}     - Enter armed mode
 *   {"cmd":"disarm"}  - Exit armed mode
 *   {"cmd":"status"}  - Request status
 */
void parsePilotCommand(String& cmd) {
    StaticJsonDocument<128> doc;
    DeserializationError error = deserializeJson(doc, cmd);
    
    if (error) {
        Serial.printf("[CMD] Parse error: %s\n", error.c_str());
        return;
    }
    
    if (doc.containsKey("cmd")) {
        String command = doc["cmd"].as<String>();
        
        if (command == "arm") {
            if (currentState == STATE_RIDE) {
                enterState(STATE_ARMED);
            }
        }
        else if (command == "disarm") {
            if (currentState == STATE_ARMED || currentState == STATE_ALARM) {
                enterState(STATE_RIDE);
            }
        }
        else if (command == "status") {
            sendTelemetryToPilot();
        }
        else if (command == "test_alarm") {
            // Test alarm for debugging
            triggerAlarm();
        }
        
        Serial.printf("[CMD] Received: %s\n", command.c_str());
    }
}

// ============================================================================
// GSM FUNCTIONS
// ============================================================================

/**
 * Processes GSM module responses (non-blocking)
 */
void processGSM() {
    // Read available data
    while (GSMSerial.available()) {
        char c = GSMSerial.read();
        
        if (c == '\n' || c == '\r') {
            if (gsmBuffer.length() > 0) {
                parseGSMResponse();
                gsmBuffer = "";
            }
        } else {
            gsmBuffer += c;
            
            if (gsmBuffer.length() > 128) {
                gsmBuffer = "";
            }
        }
    }
    
    // GSM initialization state machine
    if (gsmState == GSM_INITIALIZING) {
        static unsigned long lastATCommand = 0;
        static uint8_t initStep = 0;
        
        unsigned long now = millis();
        
        if (now - lastATCommand > 2000) {
            lastATCommand = now;
            
            switch (initStep) {
                case 0:
                    GSMSerial.println("AT");
                    initStep++;
                    break;
                case 1:
                    GSMSerial.println("AT+CPIN?");  // Check SIM
                    initStep++;
                    break;
                case 2:
                    GSMSerial.println("AT+CREG?");  // Check registration
                    initStep++;
                    break;
                case 3:
                    GSMSerial.println("AT+CMGF=1"); // Text mode
                    initStep++;
                    break;
                case 4:
                    gsmState = GSM_READY;
                    gsmInitialized = true;
                    Serial.println(F("[GSM] Initialization complete"));
                    break;
            }
        }
        
        // Timeout
        if (now - stateEntryTime > GSM_INIT_TIMEOUT) {
            gsmState = GSM_ERROR;
            Serial.println(F("[GSM] Initialization timeout"));
        }
    }
}

/**
 * Parses GSM response
 */
void parseGSMResponse() {
    #ifdef DEBUG_GSM
    Serial.print("[GSM RX] ");
    Serial.println(gsmBuffer);
    #endif
    
    if (gsmBuffer.indexOf("OK") >= 0) {
        // Command successful
    }
    else if (gsmBuffer.indexOf("ERROR") >= 0) {
        Serial.println(F("[GSM] Command error"));
    }
    else if (gsmBuffer.indexOf("+CMGS:") >= 0) {
        // SMS sent successfully
        Serial.println(F("[GSM] SMS sent successfully"));
        gsmState = GSM_READY;
    }
}

/**
 * Sends SMS message via GSM module
 */
void sendSMS(const char* message) {
    if (gsmState != GSM_READY) {
        Serial.println(F("[GSM] Not ready, cannot send SMS"));
        return;
    }
    
    Serial.printf("[GSM] Sending SMS to %s\n", EMERGENCY_PHONE);
    
    gsmState = GSM_SENDING;
    
    // Set recipient
    GSMSerial.print("AT+CMGS=\"");
    GSMSerial.print(EMERGENCY_PHONE);
    GSMSerial.println("\"");
    
    // Small delay for GSM to process (non-blocking alternative would be state machine)
    unsigned long start = millis();
    while (millis() - start < 500) {
        if (GSMSerial.available()) {
            char c = GSMSerial.read();
            if (c == '>') break;
        }
    }
    
    // Send message
    GSMSerial.print(message);
    GSMSerial.write(0x1A);  // Ctrl+Z to send
    
    Serial.println(F("[GSM] SMS queued"));
}

// ============================================================================
// ALARM FUNCTIONS
// ============================================================================

/**
 * Triggers the theft alarm
 */
void triggerAlarm() {
    alarmActive = true;
    alarmStartTime = millis();
    alarmCycleCount = 0;
    buzzerState = true;
    lastBuzzerToggle = millis();
    
    digitalWrite(BUZZER_PIN, HIGH);
    
    Serial.println(F("[ALARM] Triggered!"));
}

/**
 * Updates alarm state (called from main loop)
 */
void updateAlarm() {
    unsigned long now = millis();
    unsigned long toggleTime = buzzerState ? ALARM_ON_TIME : ALARM_OFF_TIME;
    
    if (now - lastBuzzerToggle >= toggleTime) {
        lastBuzzerToggle = now;
        buzzerState = !buzzerState;
        digitalWrite(BUZZER_PIN, buzzerState ? HIGH : LOW);
        
        if (!buzzerState) {
            alarmCycleCount++;
        }
    }
    
    // Stop after maximum cycles
    if (alarmCycleCount >= ALARM_CYCLES) {
        // Brief pause, then restart
        if (now - alarmStartTime < 30000) {
            alarmCycleCount = 0;
        } else {
            stopAlarm();
        }
    }
}

/**
 * Stops the alarm
 */
void stopAlarm() {
    alarmActive = false;
    buzzerState = false;
    digitalWrite(BUZZER_PIN, LOW);
    
    Serial.println(F("[ALARM] Stopped"));
}

// ============================================================================
// UTILITY FUNCTIONS
// ============================================================================

/**
 * Updates status LED based on current state
 */
void updateHeartbeat() {
    static bool ledState = false;
    
    switch (currentState) {
        case STATE_RIDE:
            // Slow blink in ride mode
            ledState = !ledState;
            break;
            
        case STATE_ARMED:
            // Fast double-blink in armed mode
            ledState = (millis() % 1000) < 100 || 
                       ((millis() % 1000) > 200 && (millis() % 1000) < 300);
            break;
            
        case STATE_ALARM:
        case STATE_CRASH:
            // Rapid blink
            ledState = (millis() % 200) < 100;
            break;
            
        default:
            ledState = false;
            break;
    }
    
    digitalWrite(LED_STATUS_PIN, ledState ? HIGH : LOW);
}

/**
 * Generates Google Maps link for current location
 */
String getGoogleMapsLink() {
    if (!telemetry.gps.valid) {
        return "GPS unavailable";
    }
    
    String link = "https://maps.google.com/?q=";
    link += String(telemetry.gps.latitude, 6);
    link += ",";
    link += String(telemetry.gps.longitude, 6);
    
    return link;
}

// ============================================================================
// END OF SENTRY FIRMWARE
// ============================================================================
