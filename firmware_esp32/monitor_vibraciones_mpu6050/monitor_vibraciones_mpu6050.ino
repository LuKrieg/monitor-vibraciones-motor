/*
 * Monitor de Vibraciones y Aceleracion para Motor AC (ESP32 + MPU6050 + LED RGB)
 * ==============================================================================
 * Caracteristicas:
 *  - Lectura directa por registros I2C del MPU6050 (no requiere librerias externas).
 *  - Eliminacion AUTOMATICA de la gravedad:
 *      Estima continuamente el vector de gravedad mediante filtro pasa-bajas
 *      exponencial (~1.0 Hz) inicializado en la primera muestra, y lo resta en
 *      tiempo real. Funciona en cualquier angulo de montaje sin calibracion manual.
 *  - Deteccion de MPU desconectado / fallo I2C y recuperacion automatica del bus
 *    (9 pulsos en SCL + reinicializacion).
 *  - Indicador visual con LED RGB para estados de seguridad, reposo y errores.
 *  - Control remoto desde el Dashboard PC via puerto Serial (460800 baudios).
 *
 * Conexiones configuradas (ESP32 30 pines):
 *  - MPU6050 VCC -> 3V3 (con capacitor 100 nF a GND)
 *  - MPU6050 GND -> GND (y AD0 -> GND)
 *  - MPU6050 SDA -> Resistencia 150 Ohm -> D2  (GPIO 2)
 *  - MPU6050 SCL -> Resistencia 150 Ohm -> D22 (GPIO 22)
 *  - LED RGB Rojo  -> Resistencia 150 Ohm -> D14 (GPIO 14)
 *  - LED RGB Verde -> Resistencia 100 Ohm -> D27 (GPIO 27)
 *  - LED RGB Azul  -> Resistencia 100 Ohm -> D26 (GPIO 26)
 *
 * Nota al subir el codigo (flasheo): D2 (GPIO 2) es un pin strapping de arranque.
 * Si Arduino IDE muestra error al subir el firmware mientras el MPU6050 esta
 * conectado (por su pull-up interno en SDA), desconecta temporalmente el MPU6050
 * para subir el codigo y vuelve a conectarlo despues.
 */

#include <Wire.h>
#include <math.h>

// ===================== CONFIGURACION DE PINES =====================
#define SDA_PIN           2
#define SCL_PIN           22

#define LED_R_PIN         14
#define LED_G_PIN         27
#define LED_B_PIN         26

// Cambia a true si tu LED RGB es de ANODO COMUN (pin comun conectado a 3.3V)
// Dejalo en false si es de CATODO COMUN (pin comun conectado a GND)
#define LED_ANODO_COMUN   false

// ===================== CONFIGURACION I2C Y SENSOR =================
// Se detecta automaticamente 0x68 (AD0=GND) o 0x69 (AD0=VCC)
uint8_t mpuAddr = 0x68;
// 100 kHz es mucho mas estable con cable blindado de 40 cm + resistencias 150 Ohm + pin D2
#define I2C_FREQ          100000

// Frecuencia de muestreo: 500 Hz (periodo = 2000 us, Nyquist = 250 Hz)
// Permite capturar armonicos de motores 50/60 Hz (60, 120, 180, 240 Hz)
#define SAMPLE_RATE_HZ    500
#define SAMPLE_PERIOD_US  (1000000UL / SAMPLE_RATE_HZ)

// Escala +/-8g (4096 LSB/g): evita saturacion con vibraciones fuertes
// 1 g = 9.80665 m/s^2
static const float ACCEL_SCALE_MS2 = 9.80665f / 4096.0f;

// Eliminacion automatica de gravedad (seguidor DC con corte fc ~= 1.0 Hz a 500 Hz)
// beta = 1 - exp(-2 * pi * fc / fs) ~= 0.01249
// Elimina el 100% de la gravedad (0 Hz) y conserva >99.98% de vibraciones >= 50 Hz
static const float GRAV_BETA = 0.01249f;

// ===================== REGISTROS MPU6050 ==========================
#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_ACCEL_CONFIG  0x1C
#define REG_ACCEL_XOUT_H  0x3B
#define REG_PWR_MGMT_1    0x6B
#define REG_WHO_AM_I      0x75

// ===================== VARIABLES DE ESTADO ========================
bool mpuOk = false;
bool streaming = false;
bool gravInitialized = false;

// Estimador automatico del vector de gravedad (en m/s^2)
float gravEstX = 0.0f, gravEstY = 0.0f, gravEstZ = 0.0f;

// Umbrales sincronizables desde el dashboard (en m/s^2)
float umbralReposo  = 0.35f;
float umbralAlerta  = 5.0f;
float umbralPeligro = 12.0f;

// Deteccion de fallos / sensor congelado
int consecI2CErrors = 0;
int16_t lastRawAx = 0, lastRawAy = 0, lastRawAz = 0;
int frozenCount = 0;

unsigned long lastSampleUs = 0;
unsigned long lastReconnectMs = 0;
unsigned long lastHealthCheckMs = 0;
unsigned long lastLedUpdateMs = 0;
unsigned long streamStartMs = 0;

// Nivel pico reciente y control de movimiento para el LED RGB
float recentMaxPeak = 0.0f;
unsigned long lastMotionMs = 0;
String serialCmdBuffer = "";

// ===================== CONTROL LED RGB ============================
void setRGB(bool r, bool g, bool b) {
  if (LED_ANODO_COMUN) {
    digitalWrite(LED_R_PIN, r ? LOW : HIGH);
    digitalWrite(LED_G_PIN, g ? LOW : HIGH);
    digitalWrite(LED_B_PIN, b ? LOW : HIGH);
  } else {
    digitalWrite(LED_R_PIN, r ? HIGH : LOW);
    digitalWrite(LED_G_PIN, g ? HIGH : LOW);
    digitalWrite(LED_B_PIN, b ? HIGH : LOW);
  }
}

// Secuencia rapida de prueba al encender o al conectar el Dashboard:
// Rojo -> Verde -> Azul (300 ms cada color)
void runLedSelfTest() {
  setRGB(true, false, false);   // Rojo
  delay(300);
  setRGB(false, true, false);   // Verde
  delay(300);
  setRGB(false, false, true);   // Azul
  delay(300);
  setRGB(false, false, false);  // Pausa breve
  delay(100);
}

void updateStatusLED() {
  unsigned long now = millis();
  if (now - lastLedUpdateMs < 100) return;
  lastLedUpdateMs = now;

  // 1) ROJO: Si no detecta el MPU6050
  if (!mpuOk) {
    setRGB(true, false, false);
    return;
  }

  // 2) AZUL: Todo bien en espera (MPU detectado y conectado)
  if (!streaming) {
    setRGB(false, false, true);
    return;
  }

  // 3) En captura activa:
  bool motorApagado = (now - lastMotionMs) >= 1200;

  if (recentMaxPeak >= umbralPeligro || motorApagado) {
    // ROJO: Pico muy alto o motor apagado sin vibracion
    setRGB(true, false, false);
  } else if (recentMaxPeak >= umbralAlerta) {
    // VERDE: Alerta (picos elevados)
    setRGB(false, true, false);
  } else {
    // AZUL: Todo bien (vibracion normal segura)
    setRGB(false, false, true);
  }

  // Decaimiento suave del pico para el LED
  recentMaxPeak *= 0.85f;
}

// ===================== RECUPERACION BUS I2C =======================
// Si un pico del motor AC deja SDA atascada en LOW, envia 9 pulsos en SCL
void recoverI2CBus() {
  Wire.end();
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, OUTPUT);

  for (int i = 0; i < 9; i++) {
    digitalWrite(SCL_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(SCL_PIN, LOW);
    delayMicroseconds(10);
  }

  // Generar condicion STOP manual
  pinMode(SDA_PIN, OUTPUT);
  digitalWrite(SDA_PIN, LOW);
  delayMicroseconds(10);
  digitalWrite(SCL_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(SDA_PIN, HIGH);
  delayMicroseconds(10);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(I2C_FREQ);
  Wire.setTimeOut(20);
}

bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission(true) == 0);
}

bool readReg(uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)mpuAddr, (uint8_t)1, (uint8_t)true) != 1) return false;
  val = Wire.read();
  return true;
}

bool readAccelRaw(int16_t &ax, int16_t &ay, int16_t &az) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;

  uint8_t count = Wire.requestFrom((uint8_t)mpuAddr, (uint8_t)6, (uint8_t)true);
  if (count != 6) return false;

  uint8_t xh = Wire.read(); uint8_t xl = Wire.read();
  uint8_t yh = Wire.read(); uint8_t yl = Wire.read();
  uint8_t zh = Wire.read(); uint8_t zl = Wire.read();

  ax = (int16_t)((xh << 8) | xl);
  ay = (int16_t)((yh << 8) | yl);
  az = (int16_t)((zh << 8) | zl);
  return true;
}

bool probeAddress(uint8_t addr, uint8_t &whoAmI) {
  mpuAddr = addr;
  if (!readReg(REG_WHO_AM_I, whoAmI)) return false;
  // Acepta MPU6050 original (0x68) y clones compatibles (mientras no sea 0x00 ni 0xFF)
  return (whoAmI != 0x00 && whoAmI != 0xFF);
}

bool initMPU6050() {
  uint8_t whoAmI = 0;
  bool found = probeAddress(0x68, whoAmI);
  if (!found) {
    found = probeAddress(0x69, whoAmI);
  }
  if (!found) {
    int sdaLevel = digitalRead(SDA_PIN);
    int sclLevel = digitalRead(SCL_PIN);
    Serial.print("DIAG,SIN_RESPUESTA,SDA=");
    Serial.print(sdaLevel);
    Serial.print(",SCL=");
    Serial.println(sclLevel);
    return false;
  }

  // Despertar sensor y usar reloj PLL del giroscopio X
  if (!writeReg(REG_PWR_MGMT_1, 0x01)) return false;
  delay(20);

  // DLPF_CFG = 0 -> Ancho de banda acelerometro 260 Hz (tasa interna 1 kHz)
  if (!writeReg(REG_CONFIG, 0x00)) return false;

  // SMPLRT_DIV = 0 -> Maxima velocidad de actualizacion
  if (!writeReg(REG_SMPLRT_DIV, 0x00)) return false;

  // ACCEL_CONFIG = 0x10 -> Rango +/-8g (AFS_SEL = 2)
  if (!writeReg(REG_ACCEL_CONFIG, 0x10)) return false;

  consecI2CErrors = 0;
  frozenCount = 0;
  gravInitialized = false;

  Serial.print("DIAG,MPU_OK,ADDR=0x");
  Serial.print(mpuAddr, HEX);
  Serial.print(",WHO=0x");
  Serial.println(whoAmI, HEX);
  return true;
}

// Inicializacion rapida y automatica del vector de gravedad (sin intervencion manual)
void autoInitGravity() {
  if (!mpuOk) return;
  const int N = 100; // ~150 ms
  double sx = 0.0, sy = 0.0, sz = 0.0;
  int valid = 0;
  for (int i = 0; i < N; i++) {
    int16_t ax, ay, az;
    if (readAccelRaw(ax, ay, az)) {
      sx += ax * ACCEL_SCALE_MS2;
      sy += ay * ACCEL_SCALE_MS2;
      sz += az * ACCEL_SCALE_MS2;
      valid++;
    }
    delayMicroseconds(1500);
  }
  if (valid > 0) {
    gravEstX = (float)(sx / valid);
    gravEstY = (float)(sy / valid);
    gravEstZ = (float)(sz / valid);
    gravInitialized = true;
  }
}

// ===================== PROCESAR COMANDOS SERIAL ===================
void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd == "START") {
    if (!mpuOk) {
      recoverI2CBus();
      mpuOk = initMPU6050();
    }
    if (mpuOk) {
      // Auto-inicializar estimador de gravedad al iniciar captura
      autoInitGravity();
      streaming = true;
      streamStartMs = millis();
      lastMotionMs = streamStartMs;
      recentMaxPeak = 0.0f;
      lastSampleUs = micros();
      Serial.println("OK,MPU_CONECTADO");
      Serial.println("INFO,INICIADO");
    } else {
      streaming = false;
      Serial.println("ERR,MPU_DESCONECTADO");
    }
  } else if (cmd == "STOP") {
    streaming = false;
    Serial.println("INFO,DETENIDO");
  } else if (cmd == "LEDTEST") {
    runLedSelfTest();
    Serial.println("INFO,LEDTEST_OK");
  } else if (cmd == "PING") {
    uint8_t who = 0;
    if (!readReg(REG_WHO_AM_I, who)) {
      mpuOk = false;
      streaming = false;
    }
    Serial.print("PONG,");
    Serial.print(mpuOk ? 1 : 0);
    Serial.print(",");
    Serial.println(streaming ? 1 : 0);
  } else if (cmd.startsWith("TH,")) {
    // Formato: TH,<alerta>,<peligro>,<reposo>
    int p1 = cmd.indexOf(',');
    int p2 = cmd.indexOf(',', p1 + 1);
    int p3 = cmd.indexOf(',', p2 + 1);
    if (p1 > 0 && p2 > p1 && p3 > p2) {
      umbralAlerta  = cmd.substring(p1 + 1, p2).toFloat();
      umbralPeligro = cmd.substring(p2 + 1, p3).toFloat();
      umbralReposo  = cmd.substring(p3 + 1).toFloat();
      Serial.println("INFO,UMBRALES_ACTUALIZADOS");
    }
  }
}

void readSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialCmdBuffer.length() > 0) {
        handleCommand(serialCmdBuffer);
        serialCmdBuffer = "";
      }
    } else if (serialCmdBuffer.length() < 64) {
      serialCmdBuffer += c;
    }
  }
}

// ===================== SETUP Y LOOP PRINCIPAL =====================
void setup() {
  Serial.begin(460800);
  pinMode(LED_R_PIN, OUTPUT);
  pinMode(LED_G_PIN, OUTPUT);
  pinMode(LED_B_PIN, OUTPUT);
  // Prueba visual al encender: Rojo -> Verde -> Azul
  runLedSelfTest();

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(I2C_FREQ);
  Wire.setTimeOut(20);

  delay(150);

  mpuOk = initMPU6050();
  if (mpuOk) {
    autoInitGravity();
    Serial.println("OK,MPU_CONECTADO");
  } else {
    Serial.println("ERR,MPU_DESCONECTADO");
  }

  lastSampleUs = micros();
}

void loop() {
  readSerialCommands();
  updateStatusLED();

  unsigned long nowMs = millis();

  // 1) Si el MPU esta desconectado, intentar recuperacion cada 1 segundo
  if (!mpuOk) {
    if (nowMs - lastReconnectMs >= 1000) {
      lastReconnectMs = nowMs;
      recoverI2CBus();
      if (initMPU6050()) {
        mpuOk = true;
        autoInitGravity();
        Serial.println("OK,MPU_CONECTADO");
        lastSampleUs = micros();
      } else {
        Serial.println("ERR,MPU_DESCONECTADO");
      }
    }
    return;
  }

  // 2) En modo espera (STOP), revisar cada 500 ms si el MPU sigue conectado
  if (!streaming) {
    if (nowMs - lastHealthCheckMs >= 500) {
      lastHealthCheckMs = nowMs;
      uint8_t who = 0;
      if (!readReg(REG_WHO_AM_I, who)) {
        mpuOk = false;
        Serial.println("ERR,MPU_DESCONECTADO");
      }
    }
    return;
  }

  // 3) Captura a tasa fija (500 Hz = cada 2000 us)
  unsigned long nowUs = micros();
  if (nowUs - lastSampleUs < SAMPLE_PERIOD_US) {
    return;
  }
  if (nowUs - lastSampleUs > SAMPLE_PERIOD_US * 4) {
    lastSampleUs = nowUs;
  } else {
    lastSampleUs += SAMPLE_PERIOD_US;
  }

  int16_t rawAx, rawAy, rawAz;
  if (!readAccelRaw(rawAx, rawAy, rawAz)) {
    consecI2CErrors++;
    if (consecI2CErrors >= 5) {
      mpuOk = false;
      streaming = false;
      Serial.println("ERR,MPU_DESCONECTADO");
    }
    return;
  }
  consecI2CErrors = 0;

  // Detectar si el sensor quedo congelado o en ceros exactos (MPU desconectado)
  if ((rawAx == 0 && rawAy == 0 && rawAz == 0) ||
      (rawAx == lastRawAx && rawAy == lastRawAy && rawAz == lastRawAz)) {
    frozenCount++;
    if (frozenCount >= 150) {
      uint8_t who = 0;
      if (!readReg(REG_WHO_AM_I, who) || (rawAx == 0 && rawAy == 0 && rawAz == 0)) {
        mpuOk = false;
        streaming = false;
        Serial.println("ERR,MPU_DESCONECTADO");
        return;
      }
      frozenCount = 0;
    }
  } else {
    frozenCount = 0;
    lastRawAx = rawAx;
    lastRawAy = rawAy;
    lastRawAz = rawAz;
  }

  // Convertir a m/s^2
  float axMs2 = rawAx * ACCEL_SCALE_MS2;
  float ayMs2 = rawAy * ACCEL_SCALE_MS2;
  float azMs2 = rawAz * ACCEL_SCALE_MS2;

  // Estimacion y resta AUTOMATICA de la gravedad (sin boton manual)
  if (!gravInitialized) {
    gravEstX = axMs2;
    gravEstY = ayMs2;
    gravEstZ = azMs2;
    gravInitialized = true;
  } else {
    gravEstX += GRAV_BETA * (axMs2 - gravEstX);
    gravEstY += GRAV_BETA * (ayMs2 - gravEstY);
    gravEstZ += GRAV_BETA * (azMs2 - gravEstZ);
  }

  float vibX = axMs2 - gravEstX;
  float vibY = ayMs2 - gravEstY;
  float vibZ = azMs2 - gravEstZ;

  // Actualizar pico reciente y deteccion de motor encendido para el LED RGB
  float maxAxis = fmaxf(fabsf(vibX), fmaxf(fabsf(vibY), fabsf(vibZ)));
  if (maxAxis > recentMaxPeak) {
    recentMaxPeak = maxAxis;
  }
  if (maxAxis > umbralReposo) {
    lastMotionMs = nowMs;
  }

  // Enviar paquete compacto: D,<tiempo_ms>,<ax>,<ay>,<az>
  unsigned long elapsedMs = nowMs - streamStartMs;
  Serial.print("D,");
  Serial.print(elapsedMs);
  Serial.print(",");
  Serial.print(vibX, 3);
  Serial.print(",");
  Serial.print(vibY, 3);
  Serial.print(",");
  Serial.println(vibZ, 3);
}
