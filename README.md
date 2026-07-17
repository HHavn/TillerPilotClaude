# TillerPilotClaude

ESP32 tiller autopilot til 8m sejlbåd. DC-motor på tillerarm holder kurs via PD-regulator. Heading beregnes fra gyro; GPS trimmer driften periodisk og justerer automatisk gyro-offset over tid.

---

## Hardware

| Komponent | Model / detalje |
|-----------|-----------------|
| MCU | ESP32 WROVER / LilyGO T-SIM7600 |
| Gyro | L3GD20 I2C, adresse 0x69, Z-akse = yaw |
| GPS | A7670SA modem via AT-kommandoer (AT+CGNSSINFO) |
| Motor | DC via H-bro |
| LED | Pin 18 |
| Knap "-" | KBD1, pin 23, active-low intern pullup |
| Knap "+" | KBD2, pin 33, active-low intern pullup |

## Pin-konfiguration

```cpp
#define LED_PIN        18
#define KBD1_PIN       23   // "-"
#define KBD2_PIN       33   // "+"
#define MOTOR_UD_PIN   32
#define MOTOR_IND_PIN  19
// Gyro I2C: SDA=21, SCL=22
// GPS UART: RX=27, TX=26
```

## Motor — bekræftede retninger

```cpp
motorUD()   // UD=HIGH, IND=HIGH → stangen ud → styrbord
motorIND()  // UD=LOW,  IND=LOW  → stangen ind → bagbord
motorStop() // UD=LOW,  IND=HIGH → stop
```

---

## Arkitektur

- Enkelt `.ino`-fil
- FreeRTOS **Core 0** = `sensorTask`: gyro 50 Hz + temperatur hvert 5. sek + GPS 3 Hz (AT+CGNSSINFO, 300 ms timeout)
- FreeRTOS **Core 1** = main `loop()`: GPS trim, dynamisk offsetZ-kalibrering, PD, motor, LED, knapper
- `navMutex` beskytter `heading` og `offsetZ` (Core 0 skriver, Core 1 læser/justerer)
- `gpsMutex` beskytter delt `GpsData`-struct

---

## Heading-konvention

- **Kompas-korrekt**: styrbord-drej = stigende heading
- Gyro-integration: `heading -= yawRate * dt` (gyro Z negativ ved styrbord)
- Heading er ren gyro — starter ved 0° (relativ) og drifter langsomt over tid

---

## GPS Trim

Korrigerer gyro-drift uden at blande GPS direkte ind i heading-beregningen:

```
Ved første valid GPS i AKTIV:
  headingDiff = normalizeAngle(gps.cog - heading)

Hvert 5 sek (med valid GPS, SOG > 0.5 kn):
  currentDiff = normalizeAngle(gps.cog - heading)
  trimValue   = normalizeAngle(headingDiff - currentDiff)
  heading    -= 0.5 * trimValue
  headingDiff = normalizeAngle(gps.cog - heading)
  accumTrim  += trim
```

- GPS mistes → `headingDiffValid = false` → ny reference ved næste GPS fix
- Nudge `+`: `targetHeading += 2`, `headingDiff -= 2`
- Nudge `-`: `targetHeading -= 2`, `headingDiff += 2`

`normalizeAngle()` håndterer wrap ved 0°/360°.

Serial: `[TRIM] trimValue:X°  trim:Y°  heading→Z°  accumTrim:W°`

---

## Dynamisk Gyro-kalibrering

Hvert 30. sek (i AKTIV, med valid GPS) justeres `offsetZ` automatisk ud fra akkumuleret GPS trim:

```
driftRate  = accumTrim / (GPS_TRIM_FACTOR * dt)    // [°/s]
offsetDelta = -0.2 * driftRate / 0.00875            // [LSB], capped ±3
offsetZ    += offsetDelta                           // under navMutex
```

- Gem til NVS (namespace `"gyro"`, tolerance 0.05 LSB)
- Konvergerer: ~67% korrekt efter 2.5 min, ~99% efter 10 min sejlads
- Næste boot starter med bedre kalibrering → kortere indsvingning

Serial: `[GYRODRIFT] AccumTrim:X°  Drift:Y°/s  ΔoffsetZ:Z → W LSB`

---

## PD-regulator

```
error  = targetHeading - heading
output = kp * error + kd * (error - lastError) / dt - kr * rudder
```

- `kr * rudder`: ror-feedback — bremser motor proportionalt med rorvinkel, giver naturlig kontra-styring inden båden når målkurs
- Deadzone: 2° — motor stopper når `|error| < 2°`
- Min motor run-tid: 200 ms per aktivering
- Retningsskift (UD↔IND) respekterer min-tid

## Trinløs Gain Scheduling

KP, KD og KR interpoleres lineært med SOG:

| SOG | KP | KD | KR |
|-----|-----|-----|-----|
| ≤ 1.5 kn | `kpLo` (0.8) | `kdLo` (0.5) | `krLo` (0.4) |
| 3.25 kn | 1.2 | 0.8 | 0.6 |
| ≥ 5.0 kn | `kpHi` (1.6) | `kdHi` (1.1) | `krHi` (0.8) |

Ingen GPS-fix → SOG default = 3.25 kn (midtpunkt).

## Adaptiv PD

Analyse hvert 10 sek vindue (kræver pdActive + cogStable + SOG > 1.5 kn):

| Observation | Handling |
|-------------|----------|
| Krydsningsrate > 0.5/sek | Oscillerer → `gainTrim *= 0.95` |
| RMS fejl > 8° | For træg → `gainTrim *= 1.05` |
| Ellers | Ingen ændring |

`gainTrim` (0.3–3.0) skalerer KP, KD og KR. Gem til NVS kun ved reel ændring.

Serial: `[ADAPT] RMS:x.x°  Kryds:x.xx/s  Trim:x.xx`

---

## Systemtilstande

```
BOOT → (begge knapper holdt: KALIBRERING 10 sek) → STANDBY ↔ AKTIV
```

| Tilstand | Beskrivelse |
|----------|-------------|
| STANDBY | Knapper styrer motor direkte |
| AKTIV | PD kører, +/- nudger kurs ±2° |

## Knap-logik

**Ved boot — begge holdt:**
- Gyro-kalibrering 10 sek → gem offsetZ til NVS

**STANDBY:**
| Knap | Handling |
|------|----------|
| `+` holdt | motorUD (styrbord) |
| `-` holdt | motorIND (bagbord) |
| Begge 300 ms | Skift til AKTIV (targetHeading = heading) |
| Begge 3 sek | PD-menu |
| Begge 8 sek | Factory reset |

**AKTIV:**
| Knap | Handling |
|------|----------|
| `+` enkelt | targetHeading += 2° (styrbord) |
| `-` enkelt | targetHeading -= 2° (bagbord) |
| Begge 300 ms | Skift til STANDBY |
| Begge 3 sek | Ignoreres |
| Begge 8 sek | Ignoreres |

---

## PD-menu (kun STANDBY)

Trigger: begge knapper 3 sek

| Knap | Handling |
|------|----------|
| `-` | Sænk aktuel værdi |
| `+` | Øg aktuel værdi |
| Begge kort (>300 ms) | Næste parameter |
| Begge 3 sek | Gem til NVS + afslut |

Parametre i rækkefølge: KP_LO → KP_HI → KD_LO → KD_HI → KR_LO → KR_HI (wrap)
Trin: KP ±0.1, KD ±0.05, KR ±0.05

LED blinker (idx+1) gange á 150 ms, pause — 2 sek cyklus. Viser aktiv parameter.

---

## Factory Reset (kun STANDBY)

Trigger: begge knapper 8 sek

- Sletter NVS namespace `"gyro"` (offsetZ) og `"pd"` (alle gains + trim)
- 15 hurtige blink (3 sek) som bekræftelse
- `ESP.restart()` — booter med fabriksindstillinger

---

## LED mønstre

| Tilstand | Mønster |
|----------|---------|
| STANDBY, ingen GPS fix | Langsom blink 1 Hz |
| STANDBY, GPS fix | Hurtig blink 5 Hz |
| AKTIV, GPS OK | Konstant |
| AKTIV, ingen GPS | Konstant + ét blink hvert 5. sek |
| PD-menu | (idx+1) blink, pause, 2 sek cyklus |
| Factory reset | 15 hurtige blink |

---

## NVS Storage

| Namespace | Nøgle | Indhold | Tolerance |
|-----------|-------|---------|-----------|
| `"gyro"` | `offsetZ` | Gyro Z-akse offset (LSB) — opdateres dynamisk under sejlads | 0.05 |
| `"pd"` | `kpLo`, `kpHi` | KP gain ankerpunkter | 0.005 |
| `"pd"` | `kdLo`, `kdHi` | KD gain ankerpunkter | 0.005 |
| `"pd"` | `krLo`, `krHi` | KR gain ankerpunkter | 0.005 |
| `"pd"` | `trim` | Adaptiv gainTrim | 0.005 |

**Skrivepolitik:** læs altid først — skriv kun hvis forskellig.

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
[RESET]     Factory reset — sletter NVS...
```

---

## Tuning-guide (sejlads-test)

Start med fabriksindstillinger. Observér `[ADAPT]`-linjer:

- **Krydsningsrate høj** (>0.5/s): `gainTrim` reduceres automatisk. Kan også sænke `kpHi` manuelt via PD-menu.
- **RMS fejl høj** (>8°): `gainTrim` øges automatisk. Kan øge `kpLo` ved lav hastighed.
- **Overshooting**: øg `kdLo`/`kdHi` eller sænk `krLo`/`krHi`.
- **Motor kører for lidt**: sænk `krLo`/`krHi` (giver mere rorslag per fejlgrad).
- **Gyro drift ses i `[GYRODRIFT]`**: efter ~10 min sejlads konvergerer offsetZ automatisk.
