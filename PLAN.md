# TillerPilotClaude — Teknisk Plan

## Hardware

| Komponent | Model / detalje |
|-----------|-----------------|
| MCU | ESP32 WROVER / LilyGO T-SIM7600 |
| Gyro | L3GD20 I2C, adresse 0x69 |
| GPS | A7670SA modem, AT+CGNSSINFO, UART RX=27 TX=26 |
| Motor | DC via H-bro |
| LED | Pin 18 |
| KBD1 "-" | Pin 23, active-low intern pullup |
| KBD2 "+" | Pin 33, active-low intern pullup |

## Pin-konfiguration

```cpp
#define LED_PIN        18
#define KBD1_PIN       23
#define KBD2_PIN       33
#define MOTOR_UD_PIN   32
#define MOTOR_IND_PIN  19
// Gyro I2C: SDA=21, SCL=22
// GPS UART: RX=27, TX=26
```

## Motor — bekræftede retninger (hardware-testet)

```cpp
motorUD()   // UD=HIGH, IND=HIGH → stangen ud → styrbord
motorIND()  // UD=LOW,  IND=LOW  → stangen ind → bagbord
motorStop() // UD=LOW,  IND=HIGH → stop
```

Ror dead reckoning: `RUDDER_RATE = 4.29°/s`, `RUDDER_MAX = 30°`

---

## Arkitektur

Enkelt `.ino`-fil, FreeRTOS dual-core:

- **Core 0**: `sensorTask` — gyro 50 Hz (readRaw + heading under navMutex), temperatur hvert 5. sek (cachedTempC), GPS 3 Hz (AT+CGNSSINFO, 300 ms timeout, parser COG/SOG/pos → gpsMutex). GPS-parsing bruger fixed char-buffere (`sendRawATBuf`/`getFieldBuf`/`applyHemiBuf`) i stedet for `String` for at undgå heap-fragmentering ⚠️ **Ikke sejlads-testet** (commit 9f5e547)
- **Core 1**: main `loop()` — GPS trim, dynamisk offsetZ-kalibrering, PD, motor, LED, knapper

Mutexes:
- `navMutex`: beskytter `heading` og `offsetZ` (Core 0 skriver, Core 1 justerer)
- `gpsMutex`: beskytter delt `GpsData`-struct

Boot-rækkefølge: `Wire.begin()` → `gyro init` → `kalibrering/load` → `loadPDGains()` → `navMutex/gpsMutex` → `sensorTask` start

---

## Heading-konvention

Kompas-korrekt: styrbord = stigende heading.

```cpp
heading -= yawRate * dt   // gyro Z negativ ved styrbord
```

Heading er ren gyro-integration — starter ved 0° (relativ) og drifter langsomt. GPS-trim korrigerer driften periodisk; dynamisk offsetZ-kalibrering reducerer den over tid.

---

## GPS Trim

Korrigerer gyro-drift ved at sammenligne `heading` med GPS COG over tid.

```
headingDiff  = normalizeAngle(gps.cog - heading)   // gem ved første valid GPS i AKTIV
                                                    // nulstilles hvis GPS mistes
Hvert 5 sek (GPS_TRIM_INTERVAL_MS = 5000, GPS_TRIM_FACTOR = 0.5):
  currentDiff = normalizeAngle(gps.cog - heading)
  trimValue   = normalizeAngle(headingDiff - currentDiff)
  trim        = 0.5 * trimValue
  heading    -= trim                                // under navMutex
  headingDiff = normalizeAngle(gps.cog - heading)  // opdater reference
  accumTrim  += trim
```

**GPS mistes:** `headingDiffValid = false` — ny reference beregnes næste gang GPS er valid.

**Nudge justerer headingDiff** så GPS-trim ikke kæmper mod kursændringen:
```
"+": targetHeading += 2,  headingDiff -= 2
"-": targetHeading -= 2,  headingDiff += 2
```

Kræver: `pdActive` + `cogValid` (SOG > 0.5 kn + fix gyldigt). `normalizeAngle()` håndterer 0/360-wrap.

---

## Dynamisk Gyro-kalibrering (offsetZ)

Hvert 30. sek i AKTIV beregnes gyro-driftrate fra akkumuleret GPS trim og `offsetZ` justeres:

```
driftRate   = accumTrim / (GPS_TRIM_FACTOR * dt)      // [°/s]
offsetDelta = constrain(-0.2 * driftRate / 0.00875, -3, 3)  // [LSB]
offsetZ    += offsetDelta                              // under navMutex
```

- Gem til NVS (`"gyro"` / `"offsetZ"`, tolerance 0.05 LSB) via `saveOffsetZ()`
- Matematisk konvergens: 20% korrektion per 30 sek → ~99% korrekt efter 10 min sejlads
- Nulstilles ved setState(AKTIV) og !pdActive

---

## PD-regulator

```
error  = normalizeAngle(targetHeading - heading)
output = kp * error + kd * (error - lastError) / dt - kr * rudder
```

- `kr * rudder`: ror-feedback — naturlig kontra-styring inden målkurs nås
- Deadzone: `PD_DEADZONE = 2°`
- Min motor run-tid: 200 ms
- Retningsskift respekterer min-tid ⚠️ **Ikke sejlads-testet** (commit 9f5e547) — samme logik blev tidligere reverted (967ce2c) pga. 2-sek oscillation ved 1000ms min-tid; nu 200ms, bør verificeres på vandet

## Trinløs Gain Scheduling

```cpp
float schedGain(float lo, float hi, float sog) {
    float t = constrain((sog - 1.5f) / (5.0f - 1.5f), 0, 1);
    return lo + t * (hi - lo);
}
kp = schedGain(kpLo, kpHi, sog) * gainTrim;
kd = schedGain(kdLo, kdHi, sog) * gainTrim;
kr = schedGain(krLo, krHi, sog) * gainTrim;
```

Standardværdier:

| | LO (≤1.5 kn) | HI (≥5.0 kn) |
|-|--------------|--------------|
| KP | 0.8 | 1.6 |
| KD | 0.5 | 1.1 |
| KR | 0.4 | 0.8 |

Ingen GPS → SOG default = 3.25 kn.

## Adaptiv PD

Analyse hvert 10 sek (kræver pdActive + cogStable + SOG > 1.5 kn):

```
crossRate > 0.5/sek  → gainTrim *= 0.95   (oscillerer)
RMS > 8°             → gainTrim *= 1.05   (for træg)
```

`gainTrim` grænser: 0.3–3.0. NVS-skriv kun ved reel ændring.

---

## Systemtilstande

```
BOOT
  ├─ begge knapper holdt → KALIBRERING (10 sek) → STANDBY
  └─ ellers              → STANDBY

STANDBY
  ├─ begge 300 ms  → AKTIV
  ├─ begge 3 sek   → PD-MENU
  └─ begge 8 sek   → FACTORY RESET

AKTIV
  └─ begge 300 ms  → STANDBY
```

## Knap-timing

```cpp
#define TOGGLE_MS   300
#define PDMENU_MS  3000
#define FACTORY_MS 8000
#define DEBOUNCE_MS  30
#define COURSE_NUDGE 2.0f
```

---

## PD-menu

Trigger: begge knapper 3 sek i STANDBY.

Parametre: `kpLo → kpHi → kdLo → kdHi → krLo → krHi` (wrap)
Trin: KP ±0.1, KD/KR ±0.05

LED: (idx+1) blink á 150 ms, pause — 2 sek cyklus.

Gem til NVS ved afslut (begge 3 sek). Læs-før-skriv (tolerance 0.005).

## Factory Reset

Trigger: begge knapper 8 sek i STANDBY.

Sletter NVS `"gyro"` og `"pd"` → 15 blink → `ESP.restart()`.

---

## NVS Storage

| Namespace | Nøgle | Indhold | Tolerance |
|-----------|-------|---------|-----------|
| `"gyro"` | `offsetZ` | Gyro Z offset (LSB) — justeres dynamisk under sejlads | 0.05 |
| `"pd"` | `kpLo`, `kpHi` | KP ankerpunkter | 0.005 |
| `"pd"` | `kdLo`, `kdHi` | KD ankerpunkter | 0.005 |
| `"pd"` | `krLo`, `krHi` | KR ankerpunkter | 0.005 |
| `"pd"` | `trim` | Adaptiv gainTrim | 0.005 |

Skrivepolitik: læs altid først, skriv kun hvis forskellig.

Boot-rækkefølge: `loadCalibration()` → `loadPDGains()` → mutexes → `sensorTask` start.

---

## LED mønstre

| Tilstand | Mønster |
|----------|---------|
| STANDBY, ingen GPS | 1 Hz blink |
| STANDBY, GPS fix | 5 Hz blink |
| AKTIV, GPS OK | Konstant |
| AKTIV, ingen GPS | Konstant + blink/5 sek |
| PD-menu | (idx+1) blink, 2 sek cyklus |
| Factory reset | 15 hurtige blink |

---

## Serial output

```
=== TillerPilotClaude ===
[GYRO]      Offset Z fra NVS: 12.34 LSB
[PD]        Gains: KP 0.80-1.60  KD 0.50-1.10  KR 0.40-0.80  Trim:1.00
[GPS]       Fix  Lat:55.12345 Lon:10.12345 COG:182.3* SOG:3.2kn Sats:8
[NAV]       Kurs: 182.1  Ror:+3.2  Temp:24.1C  GPS:FIX COG:182.3 SOG:3.2kn
[MODE]      AKTIV  Målkurs: 182.1°
[TRIM]      Init: GPS:182.3  heading:180.1  diff:2.2°
[NAV]       Målkurs SB → 184.1°
[TRIM]      trimValue:1.20°  trim:0.60°  heading→180.7°  accumTrim:-0.60°
[GYRODRIFT] AccumTrim:-3.60°  Drift:+0.024°/s  ΔoffsetZ:+0.55 → 12.89 LSB
[GYRO]      offsetZ → NVS: 12.89 LSB
[ADAPT]     RMS:2.3°  Kryds:0.12/s  Trim:1.00
[ADAPT]     Trim → 0.95
[PD]        Gemt: KP 0.80-1.60  KD 0.50-1.10  KR 0.40-0.80
[RESET]     Factory reset — sletter NVS...
[RESET]     Færdig — genstarter om 3 sek...
```

---

## Milepæle

| Fase | Status | Indhold |
|------|--------|---------|
| 1 — HW | ✅ Færdig | Gyro, motor, knapper, ror dead reckoning, LED, boot-kalibrering |
| 2 — GPS | ✅ Færdig | AT+CGNSSINFO, modem-setup, COG/SOG parsing, stabilitetscheck |
| 3 — State machine | ✅ Færdig | STANDBY/AKTIV, LED mønstre, knap-timing |
| 4 — PD | ✅ Færdig | PD-regulator, gain scheduling, PD-menu, NVS |
| 5 — Adaptiv PD | ✅ Færdig | gainTrim, 10 sek analyse, NVS gem |
| 6 — GPS trim | ✅ Færdig | headingDiff, 5 sek trim-cyklus (50%), nudge-kompensation |
| 7 — Dual-core sensor | ✅ Færdig | sensorTask Core 0: gyro+GPS, navMutex, cachedTempC |
| 8 — Dynamisk kalibrering | ✅ Færdig | accumTrim → offsetZ-justering hvert 30 sek, NVS gem |
| 9 — Systemtest | 🔲 Udestår | Sejlads-test, gain-tuning, validering af adaptive tærskler, retningslås i PD (200ms), fixed-buffer GPS-parsing |
