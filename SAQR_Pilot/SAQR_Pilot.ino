/**
 * ============================================================================
 * PROJECT S.A.Q.R. - Smart Advanced Quick Responsive
 * FIRMWARE: THE PILOT (ESP32-S3)
 * ============================================================================
 * 
 * Role: The "Physics Engine" - Manages 5x mmWave Radars via Multiplexer,
 *       calculates threat levels, flags dangerous driver behavior, and
 *       manages Bluetooth connection to rider's smartphone.
 * 
 * Hardware Configuration:
 * - 5x HLK-LD2451/LD2450 mmWave Radars (UART)
 * - 74HC4052 Dual 4-Channel Multiplexer
 * - Inter-chip UART to Sentry Board
 * - Bluetooth Serial to Smartphone
 * 
 * BANK SYSTEM EXPLANATION:
 * ========================
 * The 74HC4052 is a DUAL 4-channel mux, meaning it has TWO independent
 * switching paths (X and Y) controlled by the SAME select pins (A, B).
 * 
 * This allows us to read TWO radars SIMULTANEOUSLY:
 * - Bank X (RX_A, Pin 18): Front-Left, Front-Right, Rear-Center
 * - Bank Y (RX_B, Pin 8):  Blind-Spot-Left, Blind-Spot-Right
 * 
 * Select State | Bank X Radar      | Bank Y Radar
 * -------------|-------------------|------------------
 * 00           | Front-Left        | Blind-Spot-Left
 * 01           | Front-Right       | Blind-Spot-Right
 * 10           | Rear-Center       | (unused)
 * 11           | (unused)          | (unused)
 * 
 * Author: Project S.A.Q.R. Team
 * License: MIT
 * ============================================================================
 */

#include <Arduino.h>
#include <HardwareSerial.h>
#include <BluetoothSerial.h>
#include <ArduinoJson.h>

// ============================================================================
// PIN DEFINITIONS
// ============================================================================

// Multiplexer Control Pins
#define MUX_SEL_A       4       // Select Pin A (active low/high)
#define MUX_SEL_B       5       // Select Pin B (active low/high)

// Radar UART Pins (via Multiplexer)
#define RADAR_RX_A      18      // Bank X RX (Front-Left, Front-Right, Rear)
#define RADAR_TX_A      19      // Bank X TX (shared)
#define RADAR_RX_B      8       // Bank Y RX (Blind-Spot-Left, Blind-Spot-Right)
#define RADAR_TX_B      9       // Bank Y TX (shared)

// Inter-Chip Communication (to Sentry)
#define SENTRY_TX       17      // TX to Sentry RX
#define SENTRY_RX       16      // RX from Sentry TX

// Battery Monitoring
#define BATT_ADC_PIN    1       // ADC pin for battery voltage divider

// ============================================================================
// CONSTANTS & CONFIGURATION
// ============================================================================

// Timing (all in milliseconds)
#define MUX_SWITCH_INTERVAL     50      // Time between mux state changes
#define MUX_SETTLE_TIME         5       // Time for mux to settle after switch
#define BT_SEND_INTERVAL        100     // Bluetooth JSON update rate (10 Hz)
#define SENTRY_READ_INTERVAL    100     // Check Sentry UART rate
#define RADAR_TIMEOUT           200     // Radar packet timeout

// Radar Configuration
#define RADAR_BAUD              256000  // HLK-LD2451/LD2450 baud rate
#define SENTRY_BAUD             115200  // Inter-chip communication baud

// Threat Detection Thresholds
#define THREAT_SPEED_HIGH       30.0f   // km/h - High speed threshold
#define THREAT_DIST_CLOSE       50.0f   // meters - Close distance threshold
#define THREAT_DIST_CRITICAL    15.0f   // meters - Critical distance
#define ERRATIC_LATERAL_THRESH  2.0f    // meters - Lateral movement for erratic flag
#define ERRATIC_TIME_WINDOW     2000    // ms - Time window for erratic detection

// HLK Radar Protocol Constants
#define HLK_FRAME_HEADER        0xAA
#define HLK_FRAME_TAIL          0x55
#define HLK_MAX_TARGETS         3       // Max targets per radar
#define HLK_PACKET_SIZE         30      // Expected packet size

// ============================================================================
// DATA STRUCTURES
// ============================================================================

// Radar target data
struct RadarTarget {
    float distance;         // meters
    float speed;            // km/h (positive = approaching)
    float angle;            // degrees (lateral position)
    bool valid;             // Data validity flag
    unsigned long timestamp;
};

// Radar zone with history for erratic detection
struct RadarZone {
    RadarTarget current;
    RadarTarget history[5];     // Rolling history for behavior analysis
    uint8_t historyIndex;
    bool erraticFlag;
    unsigned long lastErraticCheck;
};

// Sentry telemetry data
struct SentryData {
    float batteryVoltage;
    float latitude;
    float longitude;
    float gpsSpeed;
    bool gpsValid;
    bool crashDetected;
    bool armed;
    unsigned long lastUpdate;
};

// Threat assessment
enum ThreatLevel {
    THREAT_NONE = 0,
    THREAT_LOW,
    THREAT_MEDIUM,
    THREAT_HIGH,
    THREAT_CRITICAL
};

// ============================================================================
// GLOBAL OBJECTS
// ============================================================================

// Hardware Serial ports
HardwareSerial RadarSerialA(1);     // UART1 for Bank X
HardwareSerial RadarSerialB(2);     // UART2 for Bank Y
HardwareSerial SentrySerial(0);     // UART0 for Sentry communication

// Bluetooth
BluetoothSerial BTSerial;

// Radar zones (5 total)
// Index: 0=Front-Left, 1=Front-Right, 2=Rear-Center, 3=Blind-Left, 4=Blind-Right
RadarZone radarZones[5];
const char* zoneNames[] = {"FL", "FR", "RC", "BL", "BR"};

// Sentry telemetry
SentryData sentryData;

// System state
uint8_t currentMuxState = 0;
ThreatLevel systemThreatLevel = THREAT_NONE;

// Timing variables
unsigned long lastMuxSwitch = 0;
unsigned long lastBTSend = 0;
unsigned long lastSentryRead = 0;
unsigned long muxSwitchTime = 0;
bool muxSettling = false;

// Radar packet buffers
uint8_t bankXBuffer[64];
uint8_t bankYBuffer[64];
uint8_t bankXIndex = 0;
uint8_t bankYIndex = 0;

// JSON document for output
StaticJsonDocument<512> jsonDoc;

// ============================================================================
// FUNCTION PROTOTYPES
// ============================================================================

void initializePins();
void initializeSerials();
void initializeBluetooth();
void initializeRadarZones();

void updateMuxState();
void readRadarBanks();
bool parseHLKPacket(uint8_t* buffer, uint8_t length, RadarTarget* target);
void processRadarData(uint8_t zoneIndex, RadarTarget* target);

void checkErraticBehavior(uint8_t zoneIndex);
ThreatLevel calculateThreatLevel();
const char* threatLevelToString(ThreatLevel level);

void readSentryData();
void parseSentryPacket(String& packet);

void sendBluetoothJSON();
void buildJSONPayload();

float readBatteryVoltage();

// ============================================================================
// SETUP
// ============================================================================

void setup() {
    // Debug serial (USB)
    Serial.begin(115200);
    while (!Serial && millis() < 3000); // Wait up to 3 seconds
    
    Serial.println(F(""));
    Serial.println(F("============================================"));
    Serial.println(F("  PROJECT S.A.Q.R. - THE PILOT"));
    Serial.println(F("  Smart Advanced Quick Responsive"));
    Serial.println(F("============================================"));
    Serial.println(F(""));
    
    initializePins();
    initializeSerials();
    initializeBluetooth();
    initializeRadarZones();
    
    // Initialize Sentry data
    sentryData.batteryVoltage = 0.0f;
    sentryData.gpsValid = false;
    sentryData.crashDetected = false;
    sentryData.armed = false;
    sentryData.lastUpdate = 0;
    
    Serial.println(F("[PILOT] System initialized. Starting main loop..."));
    Serial.println(F(""));
}

// ============================================================================
// MAIN LOOP (Non-blocking)
// ============================================================================

void loop() {
    unsigned long currentMillis = millis();
    
    // ========================================================================
    // MULTIPLEXER STATE MACHINE
    // ========================================================================
    // The mux cycles through states to read all 5 radars:
    // State 0: Read Bank X[0] (Front-Left) + Bank Y[0] (Blind-Left)
    // State 1: Read Bank X[1] (Front-Right) + Bank Y[1] (Blind-Right)
    // State 2: Read Bank X[2] (Rear-Center) + Bank Y unused
    // ========================================================================
    
    if (muxSettling) {
        // Wait for mux to settle after switching
        if (currentMillis - muxSwitchTime >= MUX_SETTLE_TIME) {
            muxSettling = false;
            // Clear buffers after mux settles to avoid cross-talk
            bankXIndex = 0;
            bankYIndex = 0;
            while (RadarSerialA.available()) RadarSerialA.read();
            while (RadarSerialB.available()) RadarSerialB.read();
        }
    } else {
        // Read radar data continuously
        readRadarBanks();
        
        // Switch mux state periodically
        if (currentMillis - lastMuxSwitch >= MUX_SWITCH_INTERVAL) {
            lastMuxSwitch = currentMillis;
            updateMuxState();
        }
    }
    
    // ========================================================================
    // SENTRY COMMUNICATION
    // ========================================================================
    
    if (currentMillis - lastSentryRead >= SENTRY_READ_INTERVAL) {
        lastSentryRead = currentMillis;
        readSentryData();
    }
    
    // ========================================================================
    // BLUETOOTH OUTPUT
    // ========================================================================
    
    if (currentMillis - lastBTSend >= BT_SEND_INTERVAL) {
        lastBTSend = currentMillis;
        
        // Calculate overall threat level
        systemThreatLevel = calculateThreatLevel();
        
        // Check for erratic drivers
        for (int i = 0; i < 5; i++) {
            checkErraticBehavior(i);
        }
        
        // Send JSON to phone
        sendBluetoothJSON();
    }
}

// ============================================================================
// INITIALIZATION FUNCTIONS
// ============================================================================

void initializePins() {
    Serial.println(F("[PILOT] Initializing GPIO pins..."));
    
    // Multiplexer control pins
    pinMode(MUX_SEL_A, OUTPUT);
    pinMode(MUX_SEL_B, OUTPUT);
    
    // Start with state 00
    digitalWrite(MUX_SEL_A, LOW);
    digitalWrite(MUX_SEL_B, LOW);
    
    // Battery ADC
    pinMode(BATT_ADC_PIN, INPUT);
    
    Serial.println(F("[PILOT] GPIO initialized."));
}

void initializeSerials() {
    Serial.println(F("[PILOT] Initializing UART ports..."));
    
    // Bank X Radar Serial (UART1)
    RadarSerialA.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_A, RADAR_TX_A);
    Serial.printf("[PILOT] Bank X UART initialized (RX:%d, TX:%d, Baud:%d)\n", 
                  RADAR_RX_A, RADAR_TX_A, RADAR_BAUD);
    
    // Bank Y Radar Serial (UART2)
    RadarSerialB.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_B, RADAR_TX_B);
    Serial.printf("[PILOT] Bank Y UART initialized (RX:%d, TX:%d, Baud:%d)\n", 
                  RADAR_RX_B, RADAR_TX_B, RADAR_BAUD);
    
    // Sentry Communication (UART0 with custom pins)
    SentrySerial.begin(SENTRY_BAUD, SERIAL_8N1, SENTRY_RX, SENTRY_TX);
    Serial.printf("[PILOT] Sentry UART initialized (RX:%d, TX:%d, Baud:%d)\n", 
                  SENTRY_RX, SENTRY_TX, SENTRY_BAUD);
    
    Serial.println(F("[PILOT] All UART ports initialized."));
}

void initializeBluetooth() {
    Serial.println(F("[PILOT] Initializing Bluetooth..."));
    
    if (!BTSerial.begin("SAQR_PILOT")) {
        Serial.println(F("[PILOT] ERROR: Bluetooth initialization failed!"));
        return;
    }
    
    Serial.println(F("[PILOT] Bluetooth initialized as 'SAQR_PILOT'"));
}

void initializeRadarZones() {
    Serial.println(F("[PILOT] Initializing radar zones..."));
    
    for (int i = 0; i < 5; i++) {
        radarZones[i].current.valid = false;
        radarZones[i].current.distance = 0;
        radarZones[i].current.speed = 0;
        radarZones[i].current.angle = 0;
        radarZones[i].historyIndex = 0;
        radarZones[i].erraticFlag = false;
        radarZones[i].lastErraticCheck = 0;
        
        for (int j = 0; j < 5; j++) {
            radarZones[i].history[j].valid = false;
        }
        
        Serial.printf("[PILOT] Zone %s initialized.\n", zoneNames[i]);
    }
}

// ============================================================================
// MULTIPLEXER CONTROL
// ============================================================================

/**
 * Updates the multiplexer state to cycle through radar combinations.
 * 
 * 74HC4052 Truth Table:
 * S1(B) | S0(A) | Bank X Channel | Bank Y Channel
 * ------|-------|----------------|----------------
 *   0   |   0   | X0 (Radar 1)   | Y0 (Radar 4)
 *   0   |   1   | X1 (Radar 2)   | Y1 (Radar 5)
 *   1   |   0   | X2 (Radar 3)   | Y2 (unused)
 *   1   |   1   | X3 (unused)    | Y3 (unused)
 */
void updateMuxState() {
    // Advance to next state (0 -> 1 -> 2 -> 0)
    currentMuxState++;
    if (currentMuxState > 2) {
        currentMuxState = 0;
    }
    
    // Set select pins based on state
    digitalWrite(MUX_SEL_A, (currentMuxState & 0x01) ? HIGH : LOW);
    digitalWrite(MUX_SEL_B, (currentMuxState & 0x02) ? HIGH : LOW);
    
    // Mark mux as settling
    muxSettling = true;
    muxSwitchTime = millis();
    
    // Debug output
    #ifdef DEBUG_MUX
    Serial.printf("[MUX] State: %d (A=%d, B=%d)\n", 
                  currentMuxState, 
                  (currentMuxState & 0x01), 
                  (currentMuxState & 0x02) >> 1);
    #endif
}

// ============================================================================
// RADAR DATA ACQUISITION
// ============================================================================

/**
 * Reads data from both radar banks simultaneously.
 * This is the "Bank X / Bank Y simultaneous reading hack":
 * 
 * Since the 74HC4052 has two independent multiplexer paths,
 * we can read from TWO radars at the SAME TIME on different
 * UART lines, effectively doubling our read throughput.
 */
void readRadarBanks() {
    // Read Bank X (Front-Left, Front-Right, or Rear-Center)
    while (RadarSerialA.available() && bankXIndex < sizeof(bankXBuffer)) {
        bankXBuffer[bankXIndex++] = RadarSerialA.read();
        
        // Check for complete packet
        if (bankXIndex >= HLK_PACKET_SIZE) {
            RadarTarget target;
            if (parseHLKPacket(bankXBuffer, bankXIndex, &target)) {
                // Map mux state to zone index for Bank X
                // State 0 -> Zone 0 (Front-Left)
                // State 1 -> Zone 1 (Front-Right)
                // State 2 -> Zone 2 (Rear-Center)
                processRadarData(currentMuxState, &target);
            }
            bankXIndex = 0;
        }
    }
    
    // Read Bank Y (Blind-Spot-Left or Blind-Spot-Right)
    // Only active for mux states 0 and 1
    if (currentMuxState < 2) {
        while (RadarSerialB.available() && bankYIndex < sizeof(bankYBuffer)) {
            bankYIndex = RadarSerialB.read();
            bankYBuffer[bankYIndex++] = bankYIndex;
            
            // Check for complete packet
            if (bankYIndex >= HLK_PACKET_SIZE) {
                RadarTarget target;
                if (parseHLKPacket(bankYBuffer, bankYIndex, &target)) {
                    // Map mux state to zone index for Bank Y
                    // State 0 -> Zone 3 (Blind-Spot-Left)
                    // State 1 -> Zone 4 (Blind-Spot-Right)
                    processRadarData(currentMuxState + 3, &target);
                }
                bankYIndex = 0;
            }
        }
    }
}

/**
 * Parses HLK-LD2451/LD2450 radar packet.
 * 
 * HLK Protocol Frame Structure (simplified):
 * [Header 0xAA][Length][Command][Data...][Checksum][Tail 0x55]
 * 
 * Target data format varies by model:
 * LD2450: X(2), Y(2), Speed(2) - up to 3 targets
 * LD2451: Distance(2), Speed(2), Angle(2)
 */
bool parseHLKPacket(uint8_t* buffer, uint8_t length, RadarTarget* target) {
    if (length < 10) return false;
    
    // Find frame header
    int headerIndex = -1;
    for (int i = 0; i < length - 1; i++) {
        if (buffer[i] == HLK_FRAME_HEADER && buffer[i + 1] == HLK_FRAME_HEADER) {
            headerIndex = i;
            break;
        }
    }
    
    if (headerIndex < 0) return false;
    
    // Validate we have enough data
    if (length - headerIndex < 20) return false;
    
    // Parse based on HLK-LD2451 format
    // Offset from header: [AA AA] [04 03] [target_count] [target_data...]
    uint8_t* data = &buffer[headerIndex + 4];
    uint8_t targetCount = data[0];
    
    if (targetCount == 0) {
        target->valid = false;
        target->distance = 0;
        target->speed = 0;
        return true; // Valid packet, no targets
    }
    
    // Parse first (closest) target
    // Format: X_low, X_high, Y_low, Y_high, Speed_low, Speed_high
    uint8_t* targetData = &data[1];
    
    int16_t x_raw = (int16_t)(targetData[0] | (targetData[1] << 8));
    int16_t y_raw = (int16_t)(targetData[2] | (targetData[3] << 8));
    int16_t speed_raw = (int16_t)(targetData[4] | (targetData[5] << 8));
    
    // Convert to real units
    // X, Y are in mm, Speed is in cm/s (model dependent)
    float x_m = x_raw / 1000.0f;        // Convert mm to meters
    float y_m = y_raw / 1000.0f;        // Convert mm to meters
    
    target->distance = sqrtf(x_m * x_m + y_m * y_m);
    target->speed = (speed_raw / 100.0f) * 3.6f;  // cm/s to km/h
    target->angle = atan2f(x_m, y_m) * 57.2958f;  // Radians to degrees
    target->valid = true;
    target->timestamp = millis();
    
    return true;
}

/**
 * Processes parsed radar data and updates zone information.
 */
void processRadarData(uint8_t zoneIndex, RadarTarget* target) {
    if (zoneIndex >= 5) return;
    
    RadarZone* zone = &radarZones[zoneIndex];
    
    // Store current reading in history
    zone->history[zone->historyIndex] = zone->current;
    zone->historyIndex = (zone->historyIndex + 1) % 5;
    
    // Update current
    zone->current = *target;
    
    #ifdef DEBUG_RADAR
    if (target->valid) {
        Serial.printf("[RADAR] Zone %s: Dist=%.1fm, Speed=%.1fkm/h, Angle=%.1f°\n",
                      zoneNames[zoneIndex], 
                      target->distance, 
                      target->speed, 
                      target->angle);
    }
    #endif
}

// ============================================================================
// THREAT DETECTION & BEHAVIOR ANALYSIS
// ============================================================================

/**
 * Checks if a target in the given zone is exhibiting erratic driving behavior.
 * "Erratic" is defined as significant lateral movement within a short time window.
 */
void checkErraticBehavior(uint8_t zoneIndex) {
    if (zoneIndex >= 5) return;
    
    RadarZone* zone = &radarZones[zoneIndex];
    unsigned long now = millis();
    
    // Only check every 500ms
    if (now - zone->lastErraticCheck < 500) return;
    zone->lastErraticCheck = now;
    
    // Need at least 3 valid history points
    int validCount = 0;
    float minAngle = 999, maxAngle = -999;
    
    for (int i = 0; i < 5; i++) {
        if (zone->history[i].valid && 
            (now - zone->history[i].timestamp) < ERRATIC_TIME_WINDOW) {
            validCount++;
            if (zone->history[i].angle < minAngle) minAngle = zone->history[i].angle;
            if (zone->history[i].angle > maxAngle) maxAngle = zone->history[i].angle;
        }
    }
    
    if (validCount >= 3) {
        // Calculate lateral movement (angle change indicates lane weaving)
        float lateralChange = maxAngle - minAngle;
        
        // Also check current reading
        if (zone->current.valid) {
            if (zone->current.angle < minAngle) lateralChange = zone->current.angle - maxAngle;
            if (zone->current.angle > maxAngle) lateralChange = zone->current.angle - minAngle;
        }
        
        // Flag as erratic if movement exceeds threshold
        zone->erraticFlag = (fabsf(lateralChange) > ERRATIC_LATERAL_THRESH * 10); // Convert to degrees equivalent
        
        #ifdef DEBUG_BEHAVIOR
        if (zone->erraticFlag) {
            Serial.printf("[BEHAVIOR] Zone %s: ERRATIC DRIVER DETECTED! Lateral change: %.1f°\n",
                          zoneNames[zoneIndex], lateralChange);
        }
        #endif
    }
}

/**
 * Calculates the overall system threat level based on all radar zones.
 */
ThreatLevel calculateThreatLevel() {
    ThreatLevel maxThreat = THREAT_NONE;
    
    for (int i = 0; i < 5; i++) {
        if (!radarZones[i].current.valid) continue;
        
        float dist = radarZones[i].current.distance;
        float speed = radarZones[i].current.speed;
        
        ThreatLevel zoneThreat = THREAT_NONE;
        
        // Critical: Very close AND approaching fast
        if (dist < THREAT_DIST_CRITICAL && speed > THREAT_SPEED_HIGH) {
            zoneThreat = THREAT_CRITICAL;
        }
        // High: Close AND fast (matches spec: speed > 30km/h AND dist < 50m)
        else if (dist < THREAT_DIST_CLOSE && speed > THREAT_SPEED_HIGH) {
            zoneThreat = THREAT_HIGH;
        }
        // Medium: Moderately close OR moderately fast
        else if (dist < THREAT_DIST_CLOSE || speed > THREAT_SPEED_HIGH) {
            zoneThreat = THREAT_MEDIUM;
        }
        // Low: Target detected but not threatening
        else if (dist < 100.0f) {
            zoneThreat = THREAT_LOW;
        }
        
        // Erratic behavior escalates threat
        if (radarZones[i].erraticFlag && zoneThreat < THREAT_HIGH) {
            zoneThreat = (ThreatLevel)(zoneThreat + 1);
        }
        
        if (zoneThreat > maxThreat) {
            maxThreat = zoneThreat;
        }
    }
    
    return maxThreat;
}

const char* threatLevelToString(ThreatLevel level) {
    switch (level) {
        case THREAT_CRITICAL: return "CRITICAL";
        case THREAT_HIGH:     return "HIGH";
        case THREAT_MEDIUM:   return "MEDIUM";
        case THREAT_LOW:      return "LOW";
        default:              return "NONE";
    }
}

// ============================================================================
// SENTRY COMMUNICATION
// ============================================================================

/**
 * Reads and parses data from the Sentry board.
 * Expected format: JSON string with battery, GPS, and status info.
 */
void readSentryData() {
    static String sentryBuffer = "";
    
    while (SentrySerial.available()) {
        char c = SentrySerial.read();
        
        if (c == '\n') {
            if (sentryBuffer.length() > 0) {
                parseSentryPacket(sentryBuffer);
                sentryBuffer = "";
            }
        } else if (c >= 32 && c < 127) {
            sentryBuffer += c;
            
            // Prevent buffer overflow
            if (sentryBuffer.length() > 256) {
                sentryBuffer = "";
            }
        }
    }
}

/**
 * Parses JSON packet from Sentry board.
 * Expected format: {"bat":12.4,"lat":25.123,"lon":55.456,"spd":15.2,"gps":1,"crash":0,"arm":0}
 */
void parseSentryPacket(String& packet) {
    StaticJsonDocument<256> doc;
    DeserializationError error = deserializeJson(doc, packet);
    
    if (error) {
        #ifdef DEBUG_SENTRY
        Serial.printf("[SENTRY] JSON parse error: %s\n", error.c_str());
        #endif
        return;
    }
    
    // Extract fields
    if (doc.containsKey("bat")) sentryData.batteryVoltage = doc["bat"].as<float>();
    if (doc.containsKey("lat")) sentryData.latitude = doc["lat"].as<float>();
    if (doc.containsKey("lon")) sentryData.longitude = doc["lon"].as<float>();
    if (doc.containsKey("spd")) sentryData.gpsSpeed = doc["spd"].as<float>();
    if (doc.containsKey("gps")) sentryData.gpsValid = doc["gps"].as<int>() == 1;
    if (doc.containsKey("crash")) sentryData.crashDetected = doc["crash"].as<int>() == 1;
    if (doc.containsKey("arm")) sentryData.armed = doc["arm"].as<int>() == 1;
    
    sentryData.lastUpdate = millis();
    
    #ifdef DEBUG_SENTRY
    Serial.printf("[SENTRY] Received: Bat=%.1fV, GPS=%s, Crash=%s, Armed=%s\n",
                  sentryData.batteryVoltage,
                  sentryData.gpsValid ? "OK" : "NO",
                  sentryData.crashDetected ? "YES" : "NO",
                  sentryData.armed ? "YES" : "NO");
    #endif
}

// ============================================================================
// BLUETOOTH OUTPUT
// ============================================================================

/**
 * Builds and sends JSON payload to smartphone app via Bluetooth.
 */
void sendBluetoothJSON() {
    buildJSONPayload();
    
    String output;
    serializeJson(jsonDoc, output);
    output += "\n";
    
    // Send to Bluetooth
    if (BTSerial.connected()) {
        BTSerial.print(output);
    }
    
    // Also send to debug serial
    #ifdef DEBUG_OUTPUT
    Serial.print("[BT OUT] ");
    Serial.print(output);
    #endif
}

/**
 * Builds the JSON payload for the smartphone app.
 * 
 * Output format:
 * {
 *   "FL": {"d": 12.5, "s": 25.0, "a": -15.2},    // Front-Left
 *   "FR": {"d": 8.3, "s": 30.1, "a": 10.5},      // Front-Right
 *   "RC": {"d": 45.2, "s": 40.0, "a": 0.0},      // Rear-Center
 *   "BL": {"d": 3.2, "s": 5.0, "a": -45.0},      // Blind-Spot-Left
 *   "BR": {"d": 5.1, "s": 8.0, "a": 50.0},       // Blind-Spot-Right
 *   "Threat": "HIGH",
 *   "Erratic": ["BL"],
 *   "Batt": 12.4,
 *   "GPS": 1,
 *   "Lat": 25.123456,
 *   "Lon": 55.654321,
 *   "Spd": 15.2,
 *   "Crash": 0,
 *   "Arm": 0,
 *   "T": 1234567890
 * }
 */
void buildJSONPayload() {
    jsonDoc.clear();
    
    // Radar zones
    for (int i = 0; i < 5; i++) {
        JsonObject zone = jsonDoc.createNestedObject(zoneNames[i]);
        
        if (radarZones[i].current.valid) {
            zone["d"] = round(radarZones[i].current.distance * 10) / 10.0;  // 1 decimal
            zone["s"] = round(radarZones[i].current.speed * 10) / 10.0;
            zone["a"] = round(radarZones[i].current.angle * 10) / 10.0;
        } else {
            zone["d"] = 0;
            zone["s"] = 0;
            zone["a"] = 0;
        }
    }
    
    // Threat level
    jsonDoc["Threat"] = threatLevelToString(systemThreatLevel);
    
    // Erratic driver zones
    JsonArray erraticArray = jsonDoc.createNestedArray("Erratic");
    for (int i = 0; i < 5; i++) {
        if (radarZones[i].erraticFlag) {
            erraticArray.add(zoneNames[i]);
        }
    }
    
    // Sentry data
    jsonDoc["Batt"] = round(sentryData.batteryVoltage * 10) / 10.0;
    jsonDoc["GPS"] = sentryData.gpsValid ? 1 : 0;
    jsonDoc["Lat"] = sentryData.latitude;
    jsonDoc["Lon"] = sentryData.longitude;
    jsonDoc["Spd"] = round(sentryData.gpsSpeed * 10) / 10.0;
    jsonDoc["Crash"] = sentryData.crashDetected ? 1 : 0;
    jsonDoc["Arm"] = sentryData.armed ? 1 : 0;
    
    // Timestamp
    jsonDoc["T"] = millis();
}

// ============================================================================
// UTILITY FUNCTIONS
// ============================================================================

/**
 * Reads battery voltage from ADC with voltage divider compensation.
 * Assuming voltage divider: 100K + 22K = 122K total, 22K to ground
 * Ratio: Vbatt = Vadc * (122 / 22) ≈ 5.545
 */
float readBatteryVoltage() {
    const float ADC_RESOLUTION = 4095.0f;
    const float ADC_VREF = 3.3f;
    const float DIVIDER_RATIO = 5.545f;  // Adjust based on actual resistor values
    
    int rawADC = analogRead(BATT_ADC_PIN);
    float voltage = (rawADC / ADC_RESOLUTION) * ADC_VREF * DIVIDER_RATIO;
    
    return voltage;
}

// ============================================================================
// END OF PILOT FIRMWARE
// ============================================================================
