#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <Preferences.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_AHTX0.h>

// ============================================================================
// 1. CONFIGURACIÓN DE PINES (ESP32-S3-N16R8)
// ============================================================================
// Bus I2C a 400 kHz (MPU-6050, BMP280, AHT20)
#define I2C_SDA_PIN     8
#define I2C_SCL_PIN     9

// Bus SPI (Módulo Micro SD - FAT32)
#define SD_CS_PIN       10
#define SD_MOSI_PIN     11
#define SD_CLK_PIN      12
#define SD_MISO_PIN     13

// Interfaz, Indicadores y Potencia
#define ARM_SWITCH_PIN  2   // Interruptor SS-12D00-G3 (Pin 3=GND, Pin 1=3.3V, Pin 2=GPIO2)
#define LED1_PIN        4   // LED 1 indicador
#define LED2_PIN        5   // LED 2 indicador
#define BUZZER_PIN      38  // Buzzer (Cambia a 39 si en tu PCB quedó en IO39)
#define MOSFET_PIN      39  // MOSFET IRLZ44N (Cambia a 40 si en tu PCB quedó en IO40)

// ============================================================================
// 2. PARÁMETROS DE VUELO Y UMBRALES (AJUSTABLES SEGÚN SIMULACIÓN)
// ============================================================================
const float LAUNCH_ACCEL_G           = 3.0;    // Umbral de aceleración para despegue (G)
const uint8_t LAUNCH_SAMPLES_REQ     = 4;      // > 80 ms sostenidos (4 muestras a 50 Hz)
const unsigned long MIN_BURN_MS      = 500;    // Bloqueo mínimo de combustión: 0.5 s (500 ms)
const float BURNOUT_ACCEL_G          = 1.2;    // Desaceleración/caída de empuje para MECO (G)

const float MIN_ARM_ALT_M            = 120.0;  // Altura de umbral programada para habilitar apogeo (m)
const float APOGEE_DROP_M            = 3.0;    // Caída barométrica mínima desde récord (3.0 m)
const uint8_t APOGEE_SAMPLES_REQ     = 4;      // Muestras seguidas bajando para confirmar apogeo
const float MAX_TILT_DEG             = 75.0;   // Inclinación crítica de respaldo inercial (°)
const unsigned long FAILSAFE_APOGEE_MS = 14500;  // Temporizador máximo de apertura (ms)

const unsigned long EMATCH_PULSE_MS    = 1500;   // Pulso HIGH al MOSFET para E-Match (1.5 s)
const unsigned long LANDED_STABLE_MS   = 10000;  // Reposo continuo para aterrizaje (10 s)
const unsigned long MAX_MISSION_MS     = 300000; // Tiempo máximo total de misión (5 min)

// ============================================================================
// 3. MÁQUINA DE ESTADOS Y VARIABLES GLOBALES
// ============================================================================
enum FlightState : uint8_t {
  STATE_SELFTEST = 0,     // 1. Inicialización
  STATE_IDLE,             // 2. Espera
  STATE_ARMED,            // 3. Armado
  STATE_ASCENT_MOTOR,     // 4. Ascenso propulsado
  STATE_ASCENT_COAST,     // 5. Ascenso inercial
  STATE_APOGEE,           // 6. Apogeo y eyección
  STATE_DESCENT,          // 7. Descenso
  STATE_LANDED,           // 8. Recuperación
  STATE_FAULT             // Estado de bloqueo por error de hardware
};

FlightState currentState = STATE_SELFTEST;

Adafruit_MPU6050 mpu;
Adafruit_BMP280 bmp;
Adafruit_AHTX0 aht;
Preferences nvs;
File logFile;

// Variables de telemetría y filtrado
float groundPressureHpa   = 1013.25;
float filteredAltM        = 0.0;
float maxAltM             = 0.0;
float lastSecAltM         = 0.0;

float accelZG             = 1.0;
float accelTotalG         = 1.0;
float filteredAccelZG     = 1.0;
float filteredAccelTotalG = 1.0;
const float ACCEL_ALPHA   = 0.40; // Filtro EMA para suavizar vibraciones a 50 Hz
uint8_t currentAccelRange = 16;   // Rango activo actual del MPU-6050 (16G o 4G)

float tiltAngleDeg        = 0.0;
float ambientTempC        = 25.0;
float ambientHumPct       = 50.0;

// Contadores y temporizadores
uint8_t launchCounter        = 0;
uint8_t apogeeCounter        = 0;
unsigned long launchTimeMs   = 0;
unsigned long apogeeStartMs  = 0;
unsigned long stableStartMs  = 0;
unsigned long lastLogMs      = 0;
unsigned long lastBlinkMs    = 0;
unsigned long lastSecCheckMs = 0;
unsigned long lastNvsSaveMs  = 0;
bool sdAvailable             = false;
bool ledToggle               = false;
String logFileName           = "/FLIGHT00.CSV";

// ============================================================================
// 4. FUNCIONES AUXILIARES (RESOLUCIÓN DINÁMICA, BUZZER, NVS, SD Y SENSORES)
// ============================================================================
void setDynamicAccelRange(uint8_t rangeG) {
  if (rangeG == 16) {
    mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
    currentAccelRange = 16;
  } else {
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    currentAccelRange = 4;
  }
}

void beep(int durationMs) {
  digitalWrite(BUZZER_PIN, HIGH);
  delay(durationMs);
  digitalWrite(BUZZER_PIN, LOW);
}

void saveStateNVS(FlightState st) {
  unsigned long elapsedFlightMs = (st >= STATE_ASCENT_MOTOR && st < STATE_LANDED) 
                                  ? (millis() - launchTimeMs) : 0;
  nvs.begin("rocket", false);
  nvs.putUChar("state", (uint8_t)st);
  nvs.putFloat("gPress", groundPressureHpa);
  nvs.putFloat("maxAlt", maxAltM);
  nvs.putULong("elapsed", elapsedFlightMs);
  nvs.end();
}

void createLogFile() {
  if (!sdAvailable) return;
  for (int i = 0; i < 100; i++) {
    char fname[16];
    sprintf(fname, "/FLIGHT%02d.CSV", i);
    if (!SD.exists(fname)) {
      logFileName = String(fname);
      break;
    }
  }
  logFile = SD.open(logFileName, FILE_WRITE);
  if (logFile) {
    logFile.println("Time_ms,State,Alt_m,MaxAlt_m,AccelZ_G,AccelTot_G,AccelRange_G,Tilt_deg,Temp_C,Hum_pct,MOSFET");
    logFile.flush();
  }
}

void logFlightData(bool forceFlush = false) {
  if (!sdAvailable || !logFile) return;
  unsigned long now = millis();
  if (now - lastLogMs < 20 && !forceFlush) return; // Toma a 50 Hz (cada 20 ms)
  lastLogMs = now;

  logFile.printf("%lu,%d,%.2f,%.2f,%.3f,%.3f,%d,%.1f,%.1f,%.1f,%d\n",
                 now, currentState, filteredAltM, maxAltM,
                 accelZG, accelTotalG, currentAccelRange, tiltAngleDeg,
                 ambientTempC, ambientHumPct, digitalRead(MOSFET_PIN));

  // Flush desde búfer RAM a la tarjeta SD cada 1 segundo (o inmediato si forceFlush = true)
  if (forceFlush || (now % 1000 < 25)) {
    logFile.flush();
  }
}

void readSensors() {
  // 1. Lectura IMU MPU-6050 con filtro exponencial EMA
  sensors_event_t a, g, tempMpu;
  mpu.getEvent(&a, &g, &tempMpu);
  
  float axG    = a.acceleration.x / 9.80665;
  float ayG    = a.acceleration.y / 9.80665;
  float rawAzG = a.acceleration.z / 9.80665;
  float rawTotG = sqrt(sq(axG) + sq(ayG) + sq(rawAzG));

  filteredAccelZG     = (ACCEL_ALPHA * rawAzG)  + ((1.0 - ACCEL_ALPHA) * filteredAccelZG);
  filteredAccelTotalG = (ACCEL_ALPHA * rawTotG) + ((1.0 - ACCEL_ALPHA) * filteredAccelTotalG);

  accelZG     = filteredAccelZG;
  accelTotalG = filteredAccelTotalG;

  // Cálculo de ángulo de inclinación respecto a la vertical
  if (accelTotalG > 0.1) {
    float cosTheta = constrain(accelZG / accelTotalG, -1.0, 1.0);
    tiltAngleDeg = acos(cosTheta) * 57.29578;
  }

  // 2. Lectura Barómetro BMP280 con filtro exponencial suave
  float rawAlt = bmp.readAltitude(groundPressureHpa);
  filteredAltM = (0.35 * rawAlt) + (0.65 * filteredAltM);

  // 3. Lectura AHT20 cada 1 segundo (sin bloquear el ciclo de 50 Hz)
  static unsigned long lastAhtMs = 0;
  if (millis() - lastAhtMs > 1000) {
    lastAhtMs = millis();
    sensors_event_t hum, tempAht;
    if (aht.getEvent(&hum, &tempAht)) {
      ambientTempC = tempAht.temperature;
      ambientHumPct = hum.relative_humidity;
    }
  }
}

// ============================================================================
// 5. SETUP INICIAL Y RECUPERACIÓN NVS CON DESPLAZAMIENTO DE CONTADORES
// ============================================================================
void setup() {
  // Asegurar potencia apagada desde el primer microsegundo
  pinMode(MOSFET_PIN, OUTPUT);
  digitalWrite(MOSFET_PIN, LOW);

  pinMode(ARM_SWITCH_PIN, INPUT); // Selector SS-12D00-G3 (GND=LOW, 3.3V=HIGH)
  pinMode(LED1_PIN, OUTPUT);
  pinMode(LED2_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(LED1_PIN, LOW);
  digitalWrite(LED2_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);

  Serial.begin(115200);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000); // Bus I2C a 400 kHz

  delay(1000); // Estabilización eléctrica para tarjeta Micro SD
  SPI.begin(SD_CLK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  sdAvailable = SD.begin(SD_CS_PIN);

  // Leer memoria NVS para verificar si hubo un reinicio en pleno vuelo
  nvs.begin("rocket", true);
  uint8_t savedState           = nvs.getUChar("state", STATE_SELFTEST);
  groundPressureHpa            = nvs.getFloat("gPress", 1013.25);
  maxAltM                      = nvs.getFloat("maxAlt", 0.0);
  unsigned long savedElapsedMs = nvs.getULong("elapsed", 0);
  nvs.end();

  if (savedState > STATE_ARMED && savedState < STATE_LANDED) {
    // RECUPERACIÓN EN VUELO
    mpu.begin();
    mpu.setGyroRange(MPU6050_RANGE_1000_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);
    
    // Restaurar la resolución dinámica correspondiente a la fase recuperada
    if (savedState == STATE_ASCENT_MOTOR || savedState == STATE_APOGEE) {
      setDynamicAccelRange(16);
    } else {
      setDynamicAccelRange(4);
    }

    if (!bmp.begin(0x76)) bmp.begin(0x77);
    aht.begin();
    createLogFile();

    // Desplazar contadores hacia atrás compensando tiempo previo + reinicio
    unsigned long currentNow = millis();
    unsigned long totalLostMs = savedElapsedMs + currentNow;
    launchTimeMs = (currentNow >= totalLostMs) ? 0 : (currentNow - totalLostMs);

    currentState = (FlightState)savedState;
    if (currentState == STATE_APOGEE) apogeeStartMs = currentNow;
    if (currentState == STATE_DESCENT) {
      stableStartMs = currentNow;
Usa el código con precaución.
lastSecCheckMs = currentNow;
}
} else {
currentState = STATE_SELFTEST;
}
}
// ============================================================================
// 6. LOOP PRINCIPAL (MÁQUINA DE ESTADOS DE VUELO)
// ============================================================================
void loop() {
unsigned long now = millis();
bool armSwitchHigh = (digitalRead(ARM_SWITCH_PIN) == HIGH);
switch (currentState) {
// ------------------------------------------------------------------------
// 1. INICIALIZACIÓN: I2C, SPI FAT32, Rango ±16G y Promedio de 50 lecturas
// ------------------------------------------------------------------------
case STATE_SELFTEST: {
bool mpuOk = mpu.begin();
bool bmpOk = bmp.begin(0x76) || bmp.begin(0x77);
bool ahtOk = aht.begin();
if (!mpuOk || !bmpOk || !ahtOk || !sdAvailable) {
currentState = STATE_FAULT;
break;
}
// Etapa de alta exigencia dinámica: Configurar a ±16G
setDynamicAccelRange(16);
mpu.setGyroRange(MPU6050_RANGE_1000_DEG);
mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);
bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
Adafruit_BMP280::SAMPLING_X2,
Adafruit_BMP280::SAMPLING_X16,
Adafruit_BMP280::FILTER_X16,
Adafruit_BMP280::STANDBY_MS_1);
// Promediar 50 lecturas barométricas para definir altura 0
float sumPress = 0;
for (int i = 0; i < 50; i++) {
sumPress += bmp.readPressure() / 100.0F;
delay(10);
}
groundPressureHpa = sumPress / 50.0;
filteredAltM = 0.0;
maxAltM = 0.0;
saveStateNVS(STATE_IDLE);
beep(150); delay(100); beep(150);
currentState = STATE_IDLE;
break;
}
// ------------------------------------------------------------------------
// 2. ESPERA: Grabación y potencia desactivadas, LED 1 intermitente
// ------------------------------------------------------------------------
case STATE_IDLE: {
digitalWrite(MOSFET_PIN, LOW);
digitalWrite(LED2_PIN, LOW);
if (now - lastBlinkMs > 500) {
lastBlinkMs = now;
ledToggle = !ledToggle;
digitalWrite(LED1_PIN, ledToggle);
}
// Selector SS-12D00-G3 deslizado a 3.3V (HIGH)
if (armSwitchHigh) {
delay(60); // Espera >= 50 ms antirrebote
if (digitalRead(ARM_SWITCH_PIN) == HIGH) {
maxAltM = 0.0;
launchCounter = 0;
createLogFile(); // Crea archivo numerado 00 a 99 .CSV
saveStateNVS(STATE_ARMED);
digitalWrite(LED1_PIN, HIGH);
digitalWrite(LED2_PIN, HIGH);
beep(1000); // 1 segundo de buzzer confirmando armado
currentState = STATE_ARMED;
}
}
break;
}
// ------------------------------------------------------------------------
// 3. ARMADO: Toma a 50 Hz, aborto seguro y prueba aceleración > 80 ms
// ------------------------------------------------------------------------
case STATE_ARMED: {
readSensors();
logFlightData(); // Grabando a 50 Hz
// Regresar a estado seguro si se desliza selector a GND (LOW)
if (!armSwitchHigh) {
if (logFile) {
logFile.flush();
logFile.close();
}
saveStateNVS(STATE_IDLE);
beep(250);
currentState = STATE_IDLE;
break;
}
// Confirmar aceleración vectorial sostenida > umbral por más de 80 ms
if (accelTotalG > LAUNCH_ACCEL_G) {
launchCounter++;
if (launchCounter >= LAUNCH_SAMPLES_REQ) {
launchTimeMs = now; // Ajuste de tiempo 0 maestro
saveStateNVS(STATE_ASCENT_MOTOR);
lastNvsSaveMs = now;
currentState = STATE_ASCENT_MOTOR;
}
} else {
launchCounter = 0;
}
break;
}
// ------------------------------------------------------------------------
// 4. ASCENSO PROPULSADO: Rango ±16G, sin evaluar apogeo, busca MECO
// ------------------------------------------------------------------------
case STATE_ASCENT_MOTOR: {
readSensors();
logFlightData();
if (filteredAltM > maxAltM) maxAltM = filteredAltM;
if (now - lastNvsSaveMs >= 1000) {
lastNvsSaveMs = now;
saveStateNVS(STATE_ASCENT_MOTOR);
}
// Garantizar MECO: tiempo >= 0.5s Y desaceleración bajo umbral
if ((now - launchTimeMs >= MIN_BURN_MS) && (accelZG < BURNOUT_ACCEL_G)) {
apogeeCounter = 0;
setDynamicAccelRange(4); // Reduce rango a ±4G (4x mayor precisión)
saveStateNVS(STATE_ASCENT_COAST);
currentState = STATE_ASCENT_COAST;
}
break;
}
// ------------------------------------------------------------------------
// 5. ASCENSO INERCIAL: Rango ±4G y Confirmación Jerárquica Triple
// ------------------------------------------------------------------------
case STATE_ASCENT_COAST: {
readSensors();
logFlightData();
if (filteredAltM > maxAltM) maxAltM = filteredAltM;
if (now - lastNvsSaveMs >= 1000) {
lastNvsSaveMs = now;
saveStateNVS(STATE_ASCENT_COAST);
}
// JERARQUÍA 1: Caída barométrica (>= 3m bajo récord) + Altura umbral superada
bool check1_Baro = false;
if ((maxAltM >= MIN_ARM_ALT_M) && ((maxAltM - filteredAltM) >= APOGEE_DROP_M)) {
apogeeCounter++;
if (apogeeCounter >= APOGEE_SAMPLES_REQ) check1_Baro = true;
} else {
apogeeCounter = 0;
}
// JERARQUÍA 2: Inclinación crítica + Altura umbral superada
bool check2_Tilt = (maxAltM >= MIN_ARM_ALT_M) && (tiltAngleDeg >= MAX_TILT_DEG);
// JERARQUÍA 3: Temporizador máximo de seguridad desde tiempo 0
bool check3_Timer = ((now - launchTimeMs) >= FAILSAFE_APOGEE_MS);
if (check1_Baro || check2_Tilt || check3_Timer) {
setDynamicAccelRange(16);       // Sube a ±16G para capturar tirón de apertura
digitalWrite(MOSFET_PIN, HIGH); // Orden de ignición E-Match
apogeeStartMs = now;
saveStateNVS(STATE_APOGEE);
logFlightData(true);
currentState = STATE_APOGEE;
}
break;
}
// ------------------------------------------------------------------------
// 6. APOGEO Y EYECCIÓN: MOSFET en HIGH por 1.5s y rango ±16G
// ------------------------------------------------------------------------
case STATE_APOGEE: {
readSensors();
logFlightData();
if (now - apogeeStartMs >= EMATCH_PULSE_MS) {
digitalWrite(MOSFET_PIN, LOW); // Corta corriente al E-Match
setDynamicAccelRange(4);       // Baja a ±4G para máxima precisión en descenso
stableStartMs = now;
lastSecCheckMs = now;
lastSecAltM = filteredAltM;
saveStateNVS(STATE_DESCENT);
logFlightData(true);
currentState = STATE_DESCENT;
}
break;
}
// ------------------------------------------------------------------------
// 7. DESCENSO: MOSFET LOW, Rango ±4G, flush cada 1s y verificación reposo
// ------------------------------------------------------------------------
case STATE_DESCENT: {
digitalWrite(MOSFET_PIN, LOW);
readSensors();
logFlightData(); // Incluye flush() cada 1 segundo
if (now - lastNvsSaveMs >= 2000) {
lastNvsSaveMs = now;
saveStateNVS(STATE_DESCENT);
}
// Verificar cada segundo variación mínima de altitud y reposo en 1.0G
if (now - lastSecCheckMs >= 1000) {
float altDelta = abs(filteredAltM - lastSecAltM);
bool isStationary = (altDelta < 1.5) && (abs(accelTotalG - 1.0) < 0.20);
if (!isStationary) {
stableStartMs = now; // Reinicia contador de 10s si sigue moviéndose
}
lastSecAltM = filteredAltM;
lastSecCheckMs = now;
}
// Confirmar aterrizaje tras 10s en reposo O superar tiempo máximo de misión
if ((now - stableStartMs >= LANDED_STABLE_MS) || (now - launchTimeMs >= MAX_MISSION_MS)) {
if (logFile) {
logFile.flush();
logFile.close(); // Cierre definitivo del archivo .CSV
}
saveStateNVS(STATE_LANDED);
currentState = STATE_LANDED;
}
break;
}
// ------------------------------------------------------------------------
// 8. RECUPERACIÓN: CSV cerrado, LEDs fijos y buzzer cada 4 segundos
// ------------------------------------------------------------------------
case STATE_LANDED: {
digitalWrite(MOSFET_PIN, LOW);
digitalWrite(LED1_PIN, HIGH);
digitalWrite(LED2_PIN, HIGH);
if (now - lastBlinkMs >= 4000) {
lastBlinkMs = now;
beep(400);
}
break;
}
// ------------------------------------------------------------------------
// BLOQUEO POR FALLO DE HARDWARE EN INICIALIZACIÓN
// ------------------------------------------------------------------------
case STATE_FAULT: {
digitalWrite(MOSFET_PIN, LOW);
if (now - lastBlinkMs > 200) {
lastBlinkMs = now;
ledToggle = !ledToggle;
digitalWrite(LED1_PIN, ledToggle);
digitalWrite(BUZZER_PIN, ledToggle);
}
break;
}
}
}
