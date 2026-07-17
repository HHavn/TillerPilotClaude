#define TINY_GSM_MODEM_SIM7600
#include <TinyGsmClient.h>
#include <Wire.h>
#include <Preferences.h>
#include <string.h>
#include <stdlib.h>

// ── Gyro ──────────────────────────────────────────────────────────────────────
#define GYRO_ADDR   0x69
#define CTRL_REG1   0x20
#define OUT_X_L     0x28
#define TEMP_REG    0x26
#define TEMP_OFFSET 13

// ── Pins ──────────────────────────────────────────────────────────────────────
#define LED_PIN        18
#define KBD1_PIN       23
#define KBD2_PIN       33
#define MOTOR_UD_PIN   32
#define MOTOR_IND_PIN  19
#define RUDDER_RATE    4.29f
#define RUDDER_MAX    30.0f

// ── GPS ───────────────────────────────────────────────────────────────────────
#define MIN_SOG       0.5f    // knob — under dette er COG upålidelig

// ── Modem ─────────────────────────────────────────────────────────────────────
#define SerialAT          Serial1
#define MODEM_TX_PIN      26
#define MODEM_RX_PIN      27
#define MODEM_PWRKEY_PIN   4
#define BOARD_POWERON_PIN 12
#define MODEM_RESET_PIN    5
#define MODEM_RESET_LEVEL HIGH
#define MODEM_BAUDRATE    115200

TinyGsm modem(SerialAT);

// ── GPS data (delt mellem Core 0 task og Core 1 loop) ────────────────────────
struct GpsData {
  bool  valid      = false;
  float lat        = 0;
  float lon        = 0;
  bool  cogValid   = false;
  float cog        = 0;
  bool  cogStable  = false;   // true når COG stabil ±5° i 10 sek
  bool  sogValid   = false;
  float sog        = 0;
  int   sats       = 0;
  unsigned long lastUpdateMs = 0;
};
GpsData gpsData;
SemaphoreHandle_t gpsMutex;
SemaphoreHandle_t navMutex;   // beskytter heading (Core 0 skriver, Core 1 læser/justerer)
float             cachedTempC = 25.0f;

// ── State ─────────────────────────────────────────────────────────────────────
Preferences   prefs;
float         offsetZ      = 0.0f;
float         heading      = 0.0f;
float         rudder       = 0.0f;
bool          motorOn      = false;
bool          motorDir     = false;
unsigned long lastMs       = 0;

// PD gain scheduling — trinløs interpolation med SOG
#define SCHED_SOG_LO  1.5f
#define SCHED_SOG_HI  5.0f
#define PD_DEADZONE   2.0f

float kpLo = 0.8f, kpHi = 1.6f;
float kdLo = 0.5f, kdHi = 1.1f;
// gammel værdi float krLo = 0.2f, krHi = 0.4f;
float krLo = 0.4f, krHi = 0.8f;
float gainTrim = 1.0f;  // adaptiv skalering (0.3–3.0), gem i NVS

// Adaptiv analyse
#define ADAPT_WINDOW_MS  10000UL
#define ADAPT_TRIM_MIN   0.3f
#define ADAPT_TRIM_MAX   3.0f
#define ADAPT_STEP       0.05f
#define ADAPT_HIGH_OSC   0.5f   // krydsninger/sek → for oscillerende → sænk gain
#define ADAPT_HIGH_ERR   8.0f   // RMS° → for træg → øg gain

struct AdaptState {
  unsigned long start = 0;
  float  sumSq        = 0;
  int    samples      = 0;
  int    crossings    = 0;
  float  prevError    = 0;
  bool   active       = false;
} adapt;

bool  pdActive      = false;
float targetHeading = 0.0f;
float lastError     = 0.0f;

// GPS trim
float         headingDiff      = 0.0f;
bool          headingDiffValid = false;
unsigned long gpsTrimLastMs    = 0;
#define GPS_TRIM_INTERVAL_MS  5000UL
#define GPS_TRIM_FACTOR       0.5f

// Dynamisk offsetZ-kalibrering baseret på akkumuleret GPS trim
float         accumTrim        = 0.0f;   // sum af trim-korrektioner siden sidst justeret
unsigned long offsetAdjLastMs  = 0;
#define OFFSET_ADJUST_MS    30000UL      // juster hvert 30 sek
#define OFFSET_LEARN_RATE     0.2f       // konservativ læringsrate (20% korrektion per runde)

// State machine
enum AppState { STANDBY, AKTIV };
AppState appState = STANDBY;

// Knap-timing
#define TOGGLE_MS        300
#define PDMENU_MS       3000
#define FACTORY_MS      8000
#define DEBOUNCE_MS       30
#define COURSE_NUDGE     2.0f

bool          kb1Stable = HIGH, kb1Last = HIGH;
bool          kb2Stable = HIGH, kb2Last = HIGH;
unsigned long kb1ChangedAt = 0, kb2ChangedAt = 0;
unsigned long bothPressedAt = 0;
bool          awaitRelease  = false;

// ── Gyro I2C ──────────────────────────────────────────────────────────────────
void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(GYRO_ADDR);
  Wire.write(reg); Wire.write(val);
  Wire.endTransmission();
}
void readRaw(int16_t &x, int16_t &y, int16_t &z) {
  Wire.beginTransmission(GYRO_ADDR);
  Wire.write(OUT_X_L | 0x80);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)GYRO_ADDR, (uint8_t)6);
  uint8_t buf[6];
  for (int i = 0; i < 6; i++) buf[i] = Wire.read();
  x = (int16_t)(buf[0] | (buf[1] << 8));
  y = (int16_t)(buf[2] | (buf[3] << 8));
  z = (int16_t)(buf[4] | (buf[5] << 8));
}
float readTempC() {
  Wire.beginTransmission(GYRO_ADDR);
  Wire.write(TEMP_REG);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)GYRO_ADDR, (uint8_t)1);
  return 25.0f - (float)(int8_t)Wire.read() + TEMP_OFFSET;
}

// ── PD gains NVS ──────────────────────────────────────────────────────────────
void loadPDGains() {
  prefs.begin("pd", true);
  kpLo     = prefs.getFloat("kpLo",  kpLo);
  kpHi     = prefs.getFloat("kpHi",  kpHi);
  kdLo     = prefs.getFloat("kdLo",  kdLo);
  kdHi     = prefs.getFloat("kdHi",  kdHi);
  krLo     = prefs.getFloat("krLo",  krLo);
  krHi     = prefs.getFloat("krHi",  krHi);
  gainTrim = prefs.getFloat("trim",  1.0f);
  prefs.end();
  Serial.printf("[PD] Gains: KP %.2f-%.2f  KD %.2f-%.2f  KR %.2f-%.2f  Trim:%.2f\n",
    kpLo, kpHi, kdLo, kdHi, krLo, krHi, gainTrim);
}
void savePDGains() {
  prefs.begin("pd", true);
  bool changed =
    fabsf(prefs.getFloat("kpLo", -1) - kpLo) > 0.005f ||
    fabsf(prefs.getFloat("kpHi", -1) - kpHi) > 0.005f ||
    fabsf(prefs.getFloat("kdLo", -1) - kdLo) > 0.005f ||
    fabsf(prefs.getFloat("kdHi", -1) - kdHi) > 0.005f ||
    fabsf(prefs.getFloat("krLo", -1) - krLo) > 0.005f ||
    fabsf(prefs.getFloat("krHi", -1) - krHi) > 0.005f;
  prefs.end();
  if (!changed) return;
  prefs.begin("pd", false);
  prefs.putFloat("kpLo", kpLo); prefs.putFloat("kpHi", kpHi);
  prefs.putFloat("kdLo", kdLo); prefs.putFloat("kdHi", kdHi);
  prefs.putFloat("krLo", krLo); prefs.putFloat("krHi", krHi);
  prefs.end();
  Serial.printf("[PD] Gemt: KP %.2f-%.2f  KD %.2f-%.2f  KR %.2f-%.2f\n",
    kpLo, kpHi, kdLo, kdHi, krLo, krHi);
}
void saveGainTrim() {
  prefs.begin("pd", true);
  float stored = prefs.getFloat("trim", -1.0f);
  prefs.end();
  if (fabsf(stored - gainTrim) < 0.005f) return;
  prefs.begin("pd", false);
  prefs.putFloat("trim", gainTrim);
  prefs.end();
}

// ── Gyro kalibrering ──────────────────────────────────────────────────────────
void runCalibration() {
  Serial.println("[GYRO] Kalibrerer 10 sek...");
  int16_t x, y, z; long sumZ = 0; int n = 0;
  unsigned long tEnd = millis() + 10000;
  while (millis() < tEnd) {
    readRaw(x, y, z); sumZ += z; n++;
    digitalWrite(LED_PIN, (millis() / 50) & 1);
    delay(10);
  }
  offsetZ = (float)sumZ / n;
  Serial.printf("[GYRO] Offset Z: %.2f LSB\n", offsetZ);
  prefs.begin("gyro", true);
  float stored = prefs.getFloat("offsetZ", offsetZ + 1.0f);
  prefs.end();
  if (fabsf(stored - offsetZ) > 0.05f) {
    prefs.begin("gyro", false);
    prefs.putFloat("offsetZ", offsetZ);
    prefs.end();
  }
}
void loadCalibration() {
  prefs.begin("gyro", true);
  offsetZ = prefs.getFloat("offsetZ", 0.0f);
  prefs.end();
  Serial.printf("[GYRO] Offset Z fra NVS: %.2f LSB\n", offsetZ);
}
void saveOffsetZ() {
  prefs.begin("gyro", true);
  float stored = prefs.getFloat("offsetZ", offsetZ + 1.0f);
  prefs.end();
  if (fabsf(stored - offsetZ) < 0.05f) return;
  prefs.begin("gyro", false);
  prefs.putFloat("offsetZ", offsetZ);
  prefs.end();
  Serial.printf("[GYRO] offsetZ → NVS: %.2f LSB\n", offsetZ);
}

// ── Motor ─────────────────────────────────────────────────────────────────────
void motorStop() { digitalWrite(MOTOR_UD_PIN, LOW);  digitalWrite(MOTOR_IND_PIN, HIGH); motorOn = false; }
void motorUD()   { digitalWrite(MOTOR_IND_PIN, HIGH); digitalWrite(MOTOR_UD_PIN, HIGH);  motorOn = true; motorDir = true; }
void motorIND()  { digitalWrite(MOTOR_UD_PIN, LOW);  digitalWrite(MOTOR_IND_PIN, LOW);  motorOn = true; motorDir = false; }

// ── GPS AT helpers ────────────────────────────────────────────────────────────
String sendRawAT(const char *cmd, unsigned long timeoutMs = 2000, bool verbose = true) {
  while (SerialAT.available()) SerialAT.read();
  if (verbose) { Serial.print("[AT] -> "); Serial.println(cmd); }
  SerialAT.println(cmd);
  String resp; unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    while (SerialAT.available()) resp += (char)SerialAT.read();
    if (resp.indexOf("OK\r\n") >= 0 || resp.indexOf("ERROR\r\n") >= 0) break;
    vTaskDelay(1);
  }
  resp.trim();
  if (verbose) { Serial.print("[AT] <- "); Serial.println(resp.length() ? resp : "(ingen svar)"); }
  return resp;
}

// Fast-path varianter uden String — bruges i sensorTask's 3 Hz GPS-poll for at
// undgå heap-fragmentering ved mange timers sejlads (String-alloc hvert poll).
size_t sendRawATBuf(const char *cmd, char *outBuf, size_t bufSize, unsigned long timeoutMs = 2000, bool verbose = true) {
  while (SerialAT.available()) SerialAT.read();
  if (verbose) { Serial.print("[AT] -> "); Serial.println(cmd); }
  SerialAT.println(cmd);
  size_t len = 0;
  unsigned long start = millis();
  while (millis() - start < timeoutMs && len < bufSize - 1) {
    while (SerialAT.available() && len < bufSize - 1) {
      outBuf[len++] = (char)SerialAT.read();
    }
    outBuf[len] = '\0';
    if (strstr(outBuf, "OK\r\n") || strstr(outBuf, "ERROR\r\n")) break;
    vTaskDelay(1);
  }
  outBuf[len] = '\0';
  if (verbose) { Serial.print("[AT] <- "); Serial.println(len ? outBuf : "(ingen svar)"); }
  return len;
}

bool getFieldBuf(const char *s, int idx, char *out, size_t outSize) {
  const char *p = s;
  for (int i = 0; i < idx; i++) {
    p = strchr(p, ',');
    if (!p) { out[0] = '\0'; return false; }
    p++;
  }
  const char *end = strchr(p, ',');
  size_t len = end ? (size_t)(end - p) : strlen(p);
  if (len >= outSize) len = outSize - 1;
  memcpy(out, p, len);
  out[len] = '\0';
  return true;
}

float applyHemiBuf(const char *raw, const char *hemi) {
  if (!raw[0]) return 0;
  float v = atof(raw);
  if (hemi[0] == 'S' || hemi[0] == 'W') v = -v;
  return v;
}

// ── Modem opstart ─────────────────────────────────────────────────────────────
void setupModem() {
  pinMode(BOARD_POWERON_PIN, OUTPUT);
  pinMode(MODEM_RESET_PIN,   OUTPUT);
  pinMode(MODEM_PWRKEY_PIN,  OUTPUT);

  Serial.println("[GPS] Starter UART til modem...");
  SerialAT.begin(MODEM_BAUDRATE, SERIAL_8N1, MODEM_RX_PIN, MODEM_TX_PIN);

  Serial.println("[GPS] DC boost ON...");
  digitalWrite(BOARD_POWERON_PIN, HIGH);

  Serial.println("[GPS] RESET puls...");
  digitalWrite(MODEM_RESET_PIN, !MODEM_RESET_LEVEL); delay(100);
  digitalWrite(MODEM_RESET_PIN,  MODEM_RESET_LEVEL);  delay(2600);
  digitalWrite(MODEM_RESET_PIN, !MODEM_RESET_LEVEL);

  Serial.println("[GPS] PWRKEY puls...");
  digitalWrite(MODEM_PWRKEY_PIN, LOW);  delay(100);
  digitalWrite(MODEM_PWRKEY_PIN, HIGH); delay(1000);
  digitalWrite(MODEM_PWRKEY_PIN, LOW);  delay(1000);

  Serial.println("[GPS] Venter på AT...");
  unsigned long t0 = millis();
  unsigned long lastPrint = 0;
  while (!modem.testAT()) {
    if (millis() - lastPrint >= 3000) {
      lastPrint = millis();
      Serial.printf("[GPS] ...venter (%lus)\n", (millis() - t0) / 1000);
    }
    delay(10);
  }
  Serial.printf("[GPS] Modem svarer efter %lus\n", (millis() - t0) / 1000);

  Serial.println("[GPS] Læser modemnavn...");
  String name;
  while (true) {
    name = modem.getModemName();
    if (name.length() == 0 || name == "UNKOWN") {
      Serial.println("[GPS] Modelnavn ikke klar, prøver igen...");
      delay(1000);
    } else {
      Serial.printf("[GPS] Model: %s\n", name.c_str());
      break;
    }
  }

  Serial.println("[GPS] modem.init()...");
  Serial.println(modem.init() ? "[GPS] Init OK" : "[GPS] Init fejl (ingen SIM - ignoreres)");
  Serial.printf("[GPS] Info: %s\n", modem.getModemInfo().c_str());

  Serial.println("[GPS] Aktiverer GNSS (AT+CGNSSPWR=1)...");
  bool gnssOk = false;
  for (int i = 1; i <= 3 && !gnssOk; i++) {
    Serial.printf("[GPS] Forsøg %d...\n", i);
    String resp = sendRawAT("AT+CGNSSPWR=1", 3000);
    gnssOk = resp.indexOf("OK") >= 0;
    if (!gnssOk) delay(1000);
  }
  Serial.println(gnssOk ? "[GPS] GNSS OK" : "[GPS] GNSS fejl");

  sendRawAT("AT+CGNSSPWR?");
  Serial.println("[GPS] Setup færdig");
}

// ── Sensor task (Core 0): gyro 50Hz + GPS 3Hz ────────────────────────────────
void sensorTask(void *pvParameters) {
  setupModem();

  unsigned long lastGyroMs   = millis();
  unsigned long lastTempMs   = millis();
  unsigned long lastGpsMs    = 0;      // 0 → poll GPS straks ved første iteration
  unsigned long lastPrintMs  = 0;

  float         cogRef        = -1.0f;
  unsigned long cogStableFrom = 0;

  for (;;) {
    unsigned long now = millis();

    // ── Gyro 50 Hz ────────────────────────────────────────────────────────────
    if (now - lastGyroMs >= 20) {
      float dt   = (now - lastGyroMs) / 1000.0f;
      lastGyroMs = now;
      int16_t x, y, z;
      readRaw(x, y, z);
      xSemaphoreTake(navMutex, portMAX_DELAY);
      float yawRate = (z - offsetZ) * 0.00875f;   // offsetZ under mutex (Core 1 kan opdatere)
      heading -= yawRate * dt;
      if (heading >= 360.0f) heading -= 360.0f;
      if (heading <    0.0f) heading += 360.0f;
      xSemaphoreGive(navMutex);
    }

    // ── Temperatur hvert 5. sek ───────────────────────────────────────────────
    if (now - lastTempMs >= 5000) {
      lastTempMs  = now;
      cachedTempC = readTempC();
    }

    // ── GPS 3 Hz (300 ms AT-timeout < 333 ms interval → altid gyro-tid imellem)
    if (now - lastGpsMs >= 333) {
      lastGpsMs = now;
      char atBuf[220];
      sendRawATBuf("AT+CGNSSINFO", atBuf, sizeof(atBuf), 300, false);
      char *info = strstr(atBuf, "+CGNSSINFO:");
      if (info) {
        info += 11;
        while (*info == ' ') info++;
        GpsData g;
        char field[16], latRaw[16], latH[4], lonRaw[16], lonH[4], cogRaw[16], sogRaw[16];
        getFieldBuf(info, 1, field, sizeof(field));  g.sats = atoi(field);
        getFieldBuf(info, 5, latRaw, sizeof(latRaw));
        getFieldBuf(info, 6, latH,   sizeof(latH));
        getFieldBuf(info, 7, lonRaw, sizeof(lonRaw));
        getFieldBuf(info, 8, lonH,   sizeof(lonH));
        getFieldBuf(info, 13, cogRaw, sizeof(cogRaw));
        getFieldBuf(info, 12, sogRaw, sizeof(sogRaw));
        if (latRaw[0] && lonRaw[0]) {
          g.valid    = true;
          g.lat      = applyHemiBuf(latRaw, latH);
          g.lon      = applyHemiBuf(lonRaw, lonH);
          g.sogValid = sogRaw[0] != '\0';
          g.sog      = g.sogValid ? atof(sogRaw) : 0.0f;
          g.cogValid = cogRaw[0] != '\0' && g.sogValid && g.sog > MIN_SOG;
          g.cog      = g.cogValid ? atof(cogRaw) : 0.0f;
          if (g.cogValid) {
            float diff = fabsf(g.cog - cogRef);
            if (diff > 180.0f) diff = 360.0f - diff;
            if (cogRef < 0.0f || diff > 5.0f) {
              cogRef        = g.cog;
              cogStableFrom = millis();
            }
            g.cogStable = (millis() - cogStableFrom >= 10000);
          } else {
            cogRef        = -1.0f;
            cogStableFrom = 0;
            g.cogStable   = false;
          }
        }
        g.lastUpdateMs = millis();
        if (xSemaphoreTake(gpsMutex, portMAX_DELAY) == pdTRUE) {
          gpsData = g;
          xSemaphoreGive(gpsMutex);
        }
        unsigned long t = millis();
        if (t - lastPrintMs >= 1000) {
          lastPrintMs = t;
          if (g.valid)
            Serial.printf("[GPS] Fix  Lat:%.5f Lon:%.5f COG:%.1f%s SOG:%.1fkn Sats:%d\n",
              g.lat, g.lon, g.cog, g.cogStable ? "*" : "?", g.sog, g.sats);
          else
            Serial.printf("[GPS] Søger... Sats:%d\n", g.sats);
        }
      }
    }

    vTaskDelay(1);
  }
}

// ── Setup ─────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(2000);
  Serial.println("=== TillerPilotClaude ===");

  pinMode(LED_PIN,       OUTPUT);
  pinMode(MOTOR_UD_PIN,  OUTPUT);
  pinMode(MOTOR_IND_PIN, OUTPUT);
  pinMode(KBD1_PIN,      INPUT_PULLUP);
  pinMode(KBD2_PIN,      INPUT_PULLUP);
  motorStop();

  Wire.begin(21, 22);
  writeReg(CTRL_REG1, 0x0F);
  delay(300);

  if (digitalRead(KBD1_PIN) == LOW && digitalRead(KBD2_PIN) == LOW) {
    runCalibration();
  } else {
    loadCalibration();
  }
  loadPDGains();

  navMutex = xSemaphoreCreateMutex();
  gpsMutex = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(sensorTask, "SensorTask", 10240, NULL, 1, NULL, 0);

  lastMs = millis();
  Serial.println("[BOOT] Klar.");
}

// ── Serial status 1 Hz ────────────────────────────────────────────────────────
void printStatus() {
  static unsigned long tPrint = 0;
  unsigned long now = millis();
  if (now - tPrint < 1000) return;
  tPrint = now;

  GpsData g;
  if (xSemaphoreTake(gpsMutex, 0) == pdTRUE) { g = gpsData; xSemaphoreGive(gpsMutex); }

  float h;
  xSemaphoreTake(navMutex, portMAX_DELAY);
  h = heading;
  xSemaphoreGive(navMutex);

  Serial.printf("[NAV] Kurs:%6.1f  Ror:%+5.1f  Temp:%.1fC  GPS:%s COG:%.1f SOG:%.1fkn\n",
    h, rudder, cachedTempC,
    g.valid ? "FIX" : "---", g.cog, g.sog);
}

// ── PD regulator ──────────────────────────────────────────────────────────────
void updateAdaptive(float error) {
  if (!pdActive) { adapt.active = false; adapt.start = 0; return; }

  GpsData g;
  if (xSemaphoreTake(gpsMutex, 0) == pdTRUE) { g = gpsData; xSemaphoreGive(gpsMutex); }
  if (!g.cogStable || g.sog < SCHED_SOG_LO) {
    adapt.active = false; adapt.start = 0; return;
  }

  unsigned long now = millis();
  if (!adapt.active) {
    adapt = { now, 0, 0, 0, error, true };
    return;
  }

  adapt.sumSq += error * error;
  adapt.samples++;
  if (adapt.samples > 1 && ((error >= 0) != (adapt.prevError >= 0))) adapt.crossings++;
  adapt.prevError = error;

  if (now - adapt.start < ADAPT_WINDOW_MS) return;

  float rms       = sqrtf(adapt.sumSq / adapt.samples);
  float crossRate = adapt.crossings / (ADAPT_WINDOW_MS / 1000.0f);
  Serial.printf("[ADAPT] RMS:%.1f°  Kryds:%.2f/s  Trim:%.2f\n", rms, crossRate, gainTrim);

  float t = gainTrim;
  if      (crossRate > ADAPT_HIGH_OSC) t *= (1.0f - ADAPT_STEP);
  else if (rms > ADAPT_HIGH_ERR)       t *= (1.0f + ADAPT_STEP);
  t = constrain(t, ADAPT_TRIM_MIN, ADAPT_TRIM_MAX);

  if (fabsf(t - gainTrim) > 0.005f) {
    gainTrim = t;
    saveGainTrim();
    Serial.printf("[ADAPT] Trim → %.2f\n", gainTrim);
  }

  adapt = { now, 0, 0, 0, error, true };
}

float schedGain(float lo, float hi, float sog) {
  float t = constrain((sog - SCHED_SOG_LO) / (SCHED_SOG_HI - SCHED_SOG_LO), 0.0f, 1.0f);
  return lo + t * (hi - lo);
}

float normalizeAngle(float a) {
  while (a >  180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

void updatePD(float dt) {
  float h;
  xSemaphoreTake(navMutex, portMAX_DELAY);
  h = heading;
  xSemaphoreGive(navMutex);
  float error = normalizeAngle(targetHeading - h);
  static unsigned long motorStartMs = 0;
  bool minDone = !motorOn || (millis() - motorStartMs >= 200UL);

  if (fabsf(error) < PD_DEADZONE && minDone) {
    motorStop();
    lastError = error;
    return;
  }

  GpsData g;
  float sog = (SCHED_SOG_LO + SCHED_SOG_HI) / 2.0f;
  if (xSemaphoreTake(gpsMutex, 0) == pdTRUE) {
    if (gpsData.sogValid) sog = gpsData.sog;
    xSemaphoreGive(gpsMutex);
  }
  float kp = schedGain(kpLo, kpHi, sog) * gainTrim;
  float kd = schedGain(kdLo, kdHi, sog) * gainTrim;
  float kr = schedGain(krLo, krHi, sog) * gainTrim;

  updateAdaptive(error);

  float output = kp * error + kd * (error - lastError) / dt - kr * rudder;
  lastError = error;

  if (output > 0 && rudder < RUDDER_MAX) {
    if (!motorOn || (!motorDir && minDone)) { motorStartMs = millis(); motorUD(); }
  } else if (output < 0 && rudder > -RUDDER_MAX) {
    if (!motorOn || (motorDir && minDone)) { motorStartMs = millis(); motorIND(); }
  } else if (minDone) {
    motorStop();
  }
}

// ── State machine ─────────────────────────────────────────────────────────────
void setState(AppState s) {
  if (s == appState) return;
  appState = s;
  if (s == AKTIV) {
    xSemaphoreTake(navMutex, portMAX_DELAY);
    targetHeading = heading;
    xSemaphoreGive(navMutex);
    lastError        = 0.0f;
    rudder           = 0.0f;
    pdActive         = true;
    headingDiffValid = false;
    gpsTrimLastMs    = 0;
    accumTrim        = 0.0f;
    offsetAdjLastMs  = 0;
    Serial.printf("[MODE] AKTIV  Målkurs: %.1f°\n", targetHeading);
  } else {
    pdActive = false;
    motorStop();
    Serial.println("[MODE] STANDBY");
  }
}

bool debounce(int pin, bool &stable, bool &last, unsigned long &changedAt) {
  bool now = digitalRead(pin);
  if (now != last) { last = now; changedAt = millis(); }
  if (stable != last && millis() - changedAt > DEBOUNCE_MS) {
    stable = last;
    return true;
  }
  return false;
}

void runFactoryReset() {
  setState(STANDBY);
  Serial.println("[RESET] Factory reset — sletter NVS...");

  prefs.begin("gyro", false); prefs.clear(); prefs.end();
  prefs.begin("pd",   false); prefs.clear(); prefs.end();

  Serial.println("[RESET] Færdig — genstarter om 3 sek...");
  for (int i = 0; i < 15; i++) {
    digitalWrite(LED_PIN, (i % 2)); delay(200);
  }
  ESP.restart();
}

void runPDMenu() {
  setState(STANDBY);
  Serial.println("\n=== PD MENU ===");
  Serial.println("-: sænk  |  +: øg  |  begge kort: næste  |  begge 3s: gem+afslut\n");

  float       *vals[]  = { &kpLo, &kpHi, &kdLo, &kdHi, &krLo, &krHi };
  const char  *names[] = { "KP_LO","KP_HI","KD_LO","KD_HI","KR_LO","KR_HI" };
  const float  steps[] = { 0.1f, 0.1f, 0.05f, 0.05f, 0.05f, 0.05f };
  const int n = 6;
  int idx = 0;

  auto show = [&]() {
    Serial.printf("  [%d/%d] %-6s = %.2f\n", idx+1, n, names[idx], *vals[idx]);
  };
  show();

  bool p1 = false, p2 = false;
  unsigned long bothAt = 0;

  for (;;) {
    // Blink (idx+1) gange, pause 1 sek — viser aktiv parameter
    unsigned long t = millis() % 2000UL;
    unsigned long blinkWindow = (idx + 1) * 300UL;
    if (t < blinkWindow) digitalWrite(LED_PIN, (t / 150) & 1);
    else                 digitalWrite(LED_PIN, LOW);
    delay(20);

    bool b1   = (digitalRead(KBD1_PIN) == LOW);
    bool b2   = (digitalRead(KBD2_PIN) == LOW);
    bool both = b1 && b2;

    if (both) {
      if (bothAt == 0) bothAt = millis();
      if (millis() - bothAt >= 3000) {
        savePDGains();
        delay(500);
        return;
      }
      p1 = b1; p2 = b2;
      continue;
    }

    if (bothAt != 0) {
      if (millis() - bothAt >= 300) {
        idx = (idx + 1) % n;
        show();
      }
      bothAt = 0;
      p1 = false; p2 = false;
      continue;
    }

    if (b1 && !p1) {
      *vals[idx] = max(*vals[idx] - steps[idx], 0.01f);
      show();
    }
    if (b2 && !p2) {
      *vals[idx] += steps[idx];
      show();
    }

    p1 = b1; p2 = b2;
  }
}

void handleButtons() {
  bool kb1Changed = debounce(KBD1_PIN, kb1Stable, kb1Last, kb1ChangedAt);
  bool kb2Changed = debounce(KBD2_PIN, kb2Stable, kb2Last, kb2ChangedAt);

  bool b1 = (kb1Stable == LOW);
  bool b2 = (kb2Stable == LOW);
  bool both = b1 && b2;

  // Spor begge-knapper timing
  if (both) {
    if (bothPressedAt == 0) bothPressedAt = millis();
  } else if (bothPressedAt != 0) {
    unsigned long held = millis() - bothPressedAt;
    bothPressedAt = 0;
    awaitRelease  = true;
    if      (held >= FACTORY_MS) { if (appState == STANDBY) runFactoryReset(); }
    else if (held >= PDMENU_MS)  { if (appState == STANDBY) runPDMenu(); }
    else if (held >= TOGGLE_MS)  setState(appState == STANDBY ? AKTIV : STANDBY);
  }

  if (both)        { motorStop(); return; }
  if (awaitRelease) { if (!b1 && !b2) awaitRelease = false; if (appState == STANDBY) motorStop(); return; }

  if (appState == STANDBY) {
    if      (b1 && !b2) motorIND();
    else if (b2 && !b1) motorUD();
    else                motorStop();
  }

  if (appState == AKTIV) {
    float h; xSemaphoreTake(navMutex, portMAX_DELAY); h = heading; xSemaphoreGive(navMutex);
    if (kb2Changed && kb2Stable == LOW) {
      targetHeading = fmod(targetHeading + COURSE_NUDGE + 360.0f, 360.0f);
      lastError = normalizeAngle(targetHeading - h);
      if (headingDiffValid) headingDiff = normalizeAngle(headingDiff - COURSE_NUDGE);
      Serial.printf("[NAV] Målkurs SB → %.1f°\n", targetHeading);
    }
    if (kb1Changed && kb1Stable == LOW) {
      targetHeading = fmod(targetHeading - COURSE_NUDGE + 360.0f, 360.0f);
      lastError = normalizeAngle(targetHeading - h);
      if (headingDiffValid) headingDiff = normalizeAngle(headingDiff + COURSE_NUDGE);
      Serial.printf("[NAV] Målkurs BB → %.1f°\n", targetHeading);
    }
  }
}

// ── LED state machine ─────────────────────────────────────────────────────────
void updateLED() {
  unsigned long now = millis();

  if (appState == AKTIV) {
    GpsData g;
    if (xSemaphoreTake(gpsMutex, 0) == pdTRUE) { g = gpsData; xSemaphoreGive(gpsMutex); }
    if (g.valid) {
      digitalWrite(LED_PIN, HIGH);                          // konstant
    } else {
      bool base = true;
      if ((now % 5000) < 100) base = !base;                // blink hvert 5. sek
      digitalWrite(LED_PIN, base);
    }
    return;
  }

  // STANDBY
  GpsData g;
  if (xSemaphoreTake(gpsMutex, 0) == pdTRUE) { g = gpsData; xSemaphoreGive(gpsMutex); }
  if (g.valid) digitalWrite(LED_PIN, (now / 100) & 1);    // hurtig 5 Hz
  else         digitalWrite(LED_PIN, (now / 500) & 1);    // langsom 1 Hz
}

// ── Motor + ror ───────────────────────────────────────────────────────────────
void updateMotor(float dt) {
  if (pdActive) updatePD(dt);

  if (motorOn) {
    float delta = RUDDER_RATE * dt;
    rudder += motorDir ? delta : -delta;
    rudder = constrain(rudder, -RUDDER_MAX, RUDDER_MAX);
  } else if (pdActive) {
    float decay = 1.5f * dt;
    if (fabsf(rudder) <= decay) rudder = 0.0f;
    else rudder -= copysignf(decay, rudder);
  }
}

// ── GPS trim ──────────────────────────────────────────────────────────────────
void updateGpsTrim() {
  if (!pdActive) { headingDiffValid = false; return; }

  GpsData g;
  if (xSemaphoreTake(gpsMutex, 0) != pdTRUE) return;
  g = gpsData;
  xSemaphoreGive(gpsMutex);

  if (!g.cogValid) { headingDiffValid = false; return; }

  float h;
  xSemaphoreTake(navMutex, portMAX_DELAY);
  h = heading;
  xSemaphoreGive(navMutex);

  float currentDiff = normalizeAngle(g.cog - h);

  if (!headingDiffValid) {
    headingDiff      = currentDiff;
    headingDiffValid = true;
    gpsTrimLastMs    = millis();
    Serial.printf("[TRIM] Init: GPS:%.1f  heading:%.1f  diff:%.1f°\n", g.cog, h, headingDiff);
    return;
  }

  if (millis() - gpsTrimLastMs < GPS_TRIM_INTERVAL_MS) return;
  gpsTrimLastMs = millis();

  float trimValue = normalizeAngle(headingDiff - currentDiff);
  float trim      = GPS_TRIM_FACTOR * trimValue;

  float newH;
  xSemaphoreTake(navMutex, portMAX_DELAY);
  heading -= trim;
  if (heading >= 360.0f) heading -= 360.0f;
  if (heading <    0.0f) heading += 360.0f;
  newH = heading;
  xSemaphoreGive(navMutex);

  headingDiff  = normalizeAngle(g.cog - newH);
  accumTrim   += trim;   // akkumuler til offsetZ-justering (negativ = heading korrigeret op)

  Serial.printf("[TRIM] trimValue:%.2f°  trim:%.2f°  heading→%.1f°  accumTrim:%.3f°\n",
    trimValue, trim, newH, accumTrim);
}

// ── Dynamisk offsetZ-justering baseret på akkumuleret GPS trim ────────────────
// Matematikken: accumTrim = GPS_TRIM_FACTOR * faktisk_drift  →
//   driftRate [°/s] = accumTrim / (GPS_TRIM_FACTOR * dt)
//   offsetDelta [LSB] = -driftRate / 0.00875  (modsat fortegn: pos drift → øg offsetZ)
void updateOffsetFromTrim() {
  if (!pdActive) { accumTrim = 0; offsetAdjLastMs = 0; return; }

  unsigned long now = millis();
  if (offsetAdjLastMs == 0) { offsetAdjLastMs = now; return; }
  if (now - offsetAdjLastMs < OFFSET_ADJUST_MS) return;

  float dt = (now - offsetAdjLastMs) / 1000.0f;
  offsetAdjLastMs = now;

  float at  = accumTrim;
  accumTrim = 0;

  if (fabsf(at) < 0.01f) return;   // ubetydelig trim — ingen justering

  float driftRate   = at / (GPS_TRIM_FACTOR * dt);
  float offsetDelta = constrain(-OFFSET_LEARN_RATE * driftRate / 0.00875f, -3.0f, 3.0f);

  float newOffsetZ;
  xSemaphoreTake(navMutex, portMAX_DELAY);
  offsetZ += offsetDelta;
  newOffsetZ = offsetZ;
  xSemaphoreGive(navMutex);

  Serial.printf("[GYRODRIFT] AccumTrim:%+.3f°  Drift:%+.4f°/s  ΔoffsetZ:%+.2f → %.2f LSB\n",
    at, driftRate, offsetDelta, newOffsetZ);

  saveOffsetZ();
}

// ── Loop ──────────────────────────────────────────────────────────────────────
void loop() {
  unsigned long now = millis();
  if (now - lastMs < 20) return;
  float dt = (now - lastMs) / 1000.0f;
  lastMs = now;

  updateGpsTrim();
  updateOffsetFromTrim();
  handleButtons();
  updateMotor(dt);
  updateLED();
  printStatus();
}
