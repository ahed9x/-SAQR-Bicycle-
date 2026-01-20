# Project S.A.Q.R. - App Interface Guide

## Smartphone Application Integration

This document describes the JSON protocol used to communicate between the **Pilot (ESP32-S3)** and the **Cockpit (Smartphone App)** via Bluetooth Serial.

---

## Connection Details

| Parameter | Value |
|-----------|-------|
| **Bluetooth Name** | `SAQR_PILOT` |
| **Protocol** | Bluetooth Serial (Classic SPP or BLE Serial) |
| **Baud Rate** | 115200 |
| **Data Format** | JSON terminated with newline (`\n`) |
| **Update Rate** | 10 Hz (100ms intervals) |

---

## JSON Payload Structure

### Complete Example

```json
{
  "FL": {"d": 12.5, "s": 25.0, "a": -15.2},
  "FR": {"d": 8.3, "s": 30.1, "a": 10.5},
  "RC": {"d": 45.2, "s": 40.0, "a": 0.0},
  "BL": {"d": 3.2, "s": 5.0, "a": -45.0},
  "BR": {"d": 5.1, "s": 8.0, "a": 50.0},
  "Threat": "HIGH",
  "Erratic": ["BL"],
  "Batt": 12.4,
  "GPS": 1,
  "Lat": 25.123456,
  "Lon": 55.654321,
  "Spd": 15.2,
  "Crash": 0,
  "Arm": 0,
  "T": 1234567890
}
```

---

## Field Definitions

### Radar Zone Objects

Each radar zone is identified by a 2-character code:

| Zone Code | Location | Coverage |
|-----------|----------|----------|
| `FL` | Front-Left | 45° forward-left sector |
| `FR` | Front-Right | 45° forward-right sector |
| `RC` | Rear-Center | 60° direct rear sector |
| `BL` | Blind-Spot Left | Left shoulder blind spot |
| `BR` | Blind-Spot Right | Right shoulder blind spot |

Each zone contains:

| Field | Type | Unit | Description |
|-------|------|------|-------------|
| `d` | float | meters | Distance to closest target |
| `s` | float | km/h | Speed of target (positive = approaching) |
| `a` | float | degrees | Angle offset from zone center |

**Note:** If `d`, `s`, and `a` are all `0`, no target is detected in that zone.

### System Status Fields

| Field | Type | Values | Description |
|-------|------|--------|-------------|
| `Threat` | string | `"NONE"`, `"LOW"`, `"MEDIUM"`, `"HIGH"`, `"CRITICAL"` | Overall threat assessment |
| `Erratic` | array | Zone codes | List of zones with erratic driver behavior detected |
| `Batt` | float | Volts | System battery voltage (typically 10.5V - 12.6V) |
| `GPS` | int | `0` or `1` | GPS fix status (1 = valid) |
| `Lat` | float | degrees | Latitude (WGS84) |
| `Lon` | float | degrees | Longitude (WGS84) |
| `Spd` | float | km/h | GPS ground speed |
| `Crash` | int | `0` or `1` | Crash detection flag |
| `Arm` | int | `0` or `1` | Armed mode status |
| `T` | long | ms | System timestamp (millis since boot) |

---

## Threat Level Logic

The threat level is calculated based on this decision matrix:

```
CRITICAL: Distance < 15m AND Speed > 30 km/h
HIGH:     Distance < 50m AND Speed > 30 km/h
MEDIUM:   Distance < 50m OR Speed > 30 km/h
LOW:      Target detected within 100m
NONE:     No targets or all targets > 100m
```

**Erratic Behavior Escalation:** If a target exhibits "zigzag" movement (significant lateral changes), its threat level is automatically escalated by one tier.

---

## Visualizing the Safety Dome

### Radar Plot Coordinates

To draw radar targets on a top-down bicycle visualization:

```javascript
// Convert radar data to screen coordinates
function radarToScreen(zone, distance, angle, canvasWidth, canvasHeight) {
    const centerX = canvasWidth / 2;
    const centerY = canvasHeight / 2;
    const maxRange = 100; // meters
    const scale = Math.min(canvasWidth, canvasHeight) / (2 * maxRange);
    
    // Zone base angles (degrees from north/forward)
    const zoneAngles = {
        'FL': -45,   // Front-Left
        'FR': 45,    // Front-Right
        'RC': 180,   // Rear-Center
        'BL': -90,   // Blind-Spot Left
        'BR': 90     // Blind-Spot Right
    };
    
    // Calculate absolute angle
    const baseAngle = zoneAngles[zone] || 0;
    const absoluteAngle = baseAngle + angle;
    
    // Convert to radians (offset by -90° so 0° is "up")
    const radians = (absoluteAngle - 90) * Math.PI / 180;
    
    // Calculate position
    const x = centerX + distance * scale * Math.cos(radians);
    const y = centerY + distance * scale * Math.sin(radians);
    
    return { x, y };
}
```

### Threat Color Coding

```javascript
const threatColors = {
    'NONE':     '#00FF00',  // Green
    'LOW':      '#90EE90',  // Light Green
    'MEDIUM':   '#FFD700',  // Gold/Yellow
    'HIGH':     '#FF6600',  // Orange
    'CRITICAL': '#FF0000'   // Red
};
```

### Target Rendering

```javascript
function drawTarget(ctx, zone, data, threatLevel) {
    const pos = radarToScreen(zone, data.d, data.a, canvas.width, canvas.height);
    
    // Size based on proximity
    const radius = Math.max(5, 20 - (data.d / 10));
    
    // Color based on speed and threat
    let color = '#FFFFFF';
    if (data.s > 30) {
        color = threatColors[threatLevel];
    } else if (data.s > 15) {
        color = threatColors['MEDIUM'];
    } else {
        color = threatColors['LOW'];
    }
    
    // Draw target
    ctx.beginPath();
    ctx.arc(pos.x, pos.y, radius, 0, 2 * Math.PI);
    ctx.fillStyle = color;
    ctx.fill();
    
    // Draw velocity vector
    if (data.s > 0) {
        const vectorLength = data.s * 0.5;
        const vectorAngle = Math.atan2(pos.y - canvas.height/2, pos.x - canvas.width/2);
        ctx.beginPath();
        ctx.moveTo(pos.x, pos.y);
        ctx.lineTo(
            pos.x - vectorLength * Math.cos(vectorAngle),
            pos.y - vectorLength * Math.sin(vectorAngle)
        );
        ctx.strokeStyle = color;
        ctx.lineWidth = 2;
        ctx.stroke();
    }
}
```

---

## App Commands to Pilot

The app can send JSON commands back to the Pilot:

### Arm/Disarm Commands

```json
{"cmd": "arm"}      // Activate theft protection
{"cmd": "disarm"}   // Deactivate theft protection
{"cmd": "status"}   // Request immediate status update
```

### Settings Commands

```json
{"set": "threat_dist", "val": 50}     // Set threat distance threshold (meters)
{"set": "threat_speed", "val": 30}    // Set threat speed threshold (km/h)
{"set": "update_rate", "val": 100}    // Set update interval (ms)
```

---

## Recommended App Frameworks

### Option 1: Blynk IoT

**Pros:** Fast prototyping, built-in widgets
**Setup:**
1. Create new device with "Bluetooth" connection
2. Add Terminal widget for raw JSON
3. Parse JSON in device code

### Option 2: MIT App Inventor

**Pros:** Visual programming, good for beginners
**Components needed:**
- BluetoothClient
- Clock (for periodic reading)
- Canvas (for radar display)
- Web component (for JSON parsing)

### Option 3: Flutter + flutter_bluetooth_serial

**Pros:** Cross-platform, professional UI
**Key packages:**
```yaml
dependencies:
  flutter_bluetooth_serial: ^0.4.0
  dart_json: ^0.1.0
```

### Option 4: React Native + react-native-bluetooth-classic

**Pros:** JavaScript ecosystem, rapid development
```bash
npm install react-native-bluetooth-classic
```

### Option 5: Web Serial API (Chrome/Edge)

**Pros:** No app installation, browser-based
```javascript
const port = await navigator.serial.requestPort();
await port.open({ baudRate: 115200 });

const reader = port.readable.getReader();
while (true) {
    const { value, done } = await reader.read();
    if (done) break;
    const text = new TextDecoder().decode(value);
    const data = JSON.parse(text);
    updateRadarDisplay(data);
}
```

---

## Sample React Native Component

```jsx
import React, { useState, useEffect } from 'react';
import { View, Text, StyleSheet } from 'react-native';
import RNBluetoothClassic from 'react-native-bluetooth-classic';

const SAQRRadar = () => {
    const [radarData, setRadarData] = useState(null);
    const [connected, setConnected] = useState(false);

    useEffect(() => {
        connectToSAQR();
        return () => disconnect();
    }, []);

    const connectToSAQR = async () => {
        try {
            const devices = await RNBluetoothClassic.getBondedDevices();
            const saqr = devices.find(d => d.name === 'SAQR_PILOT');
            
            if (saqr) {
                await saqr.connect();
                setConnected(true);
                
                saqr.onDataReceived((data) => {
                    try {
                        const json = JSON.parse(data.data);
                        setRadarData(json);
                    } catch (e) {
                        console.error('Parse error:', e);
                    }
                });
            }
        } catch (error) {
            console.error('Connection error:', error);
        }
    };

    const getThreatColor = (threat) => {
        const colors = {
            'NONE': '#00FF00',
            'LOW': '#90EE90',
            'MEDIUM': '#FFD700',
            'HIGH': '#FF6600',
            'CRITICAL': '#FF0000'
        };
        return colors[threat] || '#FFFFFF';
    };

    return (
        <View style={styles.container}>
            <Text style={styles.title}>S.A.Q.R. Safety Dome</Text>
            
            {radarData && (
                <>
                    <View style={[
                        styles.threatBanner,
                        { backgroundColor: getThreatColor(radarData.Threat) }
                    ]}>
                        <Text style={styles.threatText}>
                            Threat: {radarData.Threat}
                        </Text>
                    </View>
                    
                    <View style={styles.radarGrid}>
                        {['FL', 'FR', 'RC', 'BL', 'BR'].map(zone => (
                            <View key={zone} style={styles.zoneCard}>
                                <Text style={styles.zoneName}>{zone}</Text>
                                <Text>Distance: {radarData[zone]?.d || 0}m</Text>
                                <Text>Speed: {radarData[zone]?.s || 0} km/h</Text>
                            </View>
                        ))}
                    </View>
                    
                    <View style={styles.statusBar}>
                        <Text>🔋 {radarData.Batt}V</Text>
                        <Text>📡 GPS: {radarData.GPS ? 'OK' : 'NO'}</Text>
                        <Text>🚴 {radarData.Spd} km/h</Text>
                    </View>
                </>
            )}
        </View>
    );
};

const styles = StyleSheet.create({
    container: { flex: 1, padding: 16 },
    title: { fontSize: 24, fontWeight: 'bold', textAlign: 'center' },
    threatBanner: { padding: 16, borderRadius: 8, marginVertical: 16 },
    threatText: { fontSize: 20, fontWeight: 'bold', textAlign: 'center' },
    radarGrid: { flexDirection: 'row', flexWrap: 'wrap', justifyContent: 'space-around' },
    zoneCard: { width: '45%', padding: 12, margin: 4, backgroundColor: '#f0f0f0', borderRadius: 8 },
    zoneName: { fontWeight: 'bold', fontSize: 18 },
    statusBar: { flexDirection: 'row', justifyContent: 'space-around', marginTop: 16, padding: 12, backgroundColor: '#333', borderRadius: 8 },
});

export default SAQRRadar;
```

---

## Data Flow Diagram

```
┌─────────────────────────────────────────────────────────────────┐
│                        THE PILOT (ESP32-S3)                     │
├─────────────────────────────────────────────────────────────────┤
│                                                                 │
│   ┌─────────┐  ┌─────────┐  ┌─────────┐                        │
│   │ Radar 1 │  │ Radar 2 │  │ Radar 3 │    (Bank X via MUX)    │
│   │   FL    │  │   FR    │  │   RC    │                        │
│   └────┬────┘  └────┬────┘  └────┬────┘                        │
│        │            │            │                              │
│        └────────────┼────────────┘                              │
│                     ▼                                           │
│              ┌─────────────┐                                    │
│              │  74HC4052   │                                    │
│              │  DUAL MUX   │                                    │
│              └─────────────┘                                    │
│                     ▲                                           │
│        ┌────────────┼────────────┐                              │
│        │            │            │                              │
│   ┌────┴────┐  ┌────┴────┐                                     │
│   │ Radar 4 │  │ Radar 5 │         (Bank Y via MUX)            │
│   │   BL    │  │   BR    │                                     │
│   └─────────┘  └─────────┘                                     │
│                                                                 │
│   ┌─────────────────────────────────────────────────────────┐   │
│   │              RADAR FUSION ENGINE                        │   │
│   │  • Parse HLK packets                                    │   │
│   │  • Calculate threats                                    │   │
│   │  • Detect erratic behavior                              │   │
│   └─────────────────────────────────────────────────────────┘   │
│                          │                                      │
│                          ▼                                      │
│   ┌─────────────────────────────────────────────────────────┐   │
│   │              JSON GENERATOR                             │   │
│   │  {"FL":{...},"FR":{...},"Threat":"HIGH",...}           │   │
│   └─────────────────────────────────────────────────────────┘   │
│                          │                                      │
└──────────────────────────┼──────────────────────────────────────┘
                           │
          ┌────────────────┼────────────────┐
          │                │                │
          ▼                ▼                ▼
┌─────────────────┐ ┌─────────────┐ ┌─────────────────┐
│   UART LINK     │ │  BLUETOOTH  │ │    (USB for     │
│   to SENTRY     │ │   SERIAL    │ │    debugging)   │
└────────┬────────┘ └──────┬──────┘ └─────────────────┘
         │                 │
         ▼                 ▼
┌─────────────────┐ ┌─────────────────────────────────┐
│  THE SENTRY     │ │     THE COCKPIT (Phone App)     │
│  (ESP32-WROOM)  │ │                                 │
│                 │ │  ┌───────────────────────────┐  │
│  • GPS tracking │ │  │     RADAR DISPLAY         │  │
│  • Gyro/Crash   │ │  │    (Safety Dome)          │  │
│  • GSM alerts   │ │  │                           │  │
│  • Armed mode   │ │  │      [FL]    [FR]         │  │
│                 │ │  │         \    /            │  │
│  Sends back:    │ │  │          \  /             │  │
│  bat, lat, lon  │ │  │    [BL]───🚲───[BR]       │  │
│  gps, crash,    │ │  │            │              │  │
│  arm status     │ │  │          [RC]             │  │
└─────────────────┘ │  │                           │  │
                    │  └───────────────────────────┘  │
                    │                                 │
                    │  • Threat warnings              │
                    │  • Battery status               │
                    │  • GPS map overlay              │
                    │  • Arm/Disarm controls          │
                    └─────────────────────────────────┘
```

---

## Troubleshooting

| Issue | Possible Cause | Solution |
|-------|----------------|----------|
| No Bluetooth connection | ESP32 not advertising | Check `BTSerial.begin()` succeeded |
| JSON parse errors | Incomplete packets | Buffer data until `\n` received |
| Stale data | Pilot not sending | Check `BT_SEND_INTERVAL` timing |
| Wrong GPS coordinates | Sentry UART issue | Verify UART wiring to Pilot |
| Missing zones | Mux not switching | Check MUX_SEL_A/B pin connections |

---

## Version History

| Version | Date | Changes |
|---------|------|---------|
| 1.0.0 | 2026-01-20 | Initial protocol specification |

---

**Author:** Project S.A.Q.R. Team  
**License:** MIT
