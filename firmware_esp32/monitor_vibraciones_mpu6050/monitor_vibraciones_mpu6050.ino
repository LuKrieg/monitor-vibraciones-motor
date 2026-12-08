/*
 * Monitor de Vibraciones y Aceleracion para Motor AC (ESP32 + MPU6050 + LED RGB)
 * ==============================================================================
 * Caracteristicas:
 *  - Conectividad DUAL: funciona por Wi-Fi (TCP puerto 3333 + autodescubrimiento
 *    UDP puerto 4210) Y simultaneamente por USB Serial (460800 baudios).
 *  - Modo Wi-Fi flexible: se conecta a tu router Wi-Fi y, si no encuentra la red
 *    en 10 s (o si activas WIFI_MODO_AP = true), crea su propia red "MonitorMotorAC"
 *    en 192.168.4.1 para trabajar sin router ni PC pegada.
 *  - Lectura directa por registros I2C del MPU6050 a 500 Hz (rango +/-8g).
 *  - Autodeteccion de pines SDA/SCL (22/21 o 21/22) y direcciones 0x68/0x69.
 *  - Eliminacion AUTOMATICA de la gravedad (seguidor DC ~1.0 Hz).
 *  - Deteccion de MPU desconectado y recuperacion automatica del bus I2C.
 *  - LED RGB sincronizado:
 *      * Prueba R -> G -> B al encender o al conectar el Dashboard.
 *      * Azul:  Todo bien (en espera con MPU OK o vibracion segura).
 *      * Verde: Alerta (picos elevados).
 *      * Rojo:  MPU desconectado, motor apagado en captura o pico muy alto.
 *
 * Conexiones configuradas (ESP32 30 pines):
 *  - MPU6050 VCC -> 3V3 (o VIN 5V) con capacitor 100 nF a GND
 *  - MPU6050 GND -> GND (y AD0 -> GND)
 *  - MPU6050 SDA -> Resistencia 150 Ohm -> D22 (GPIO 22)
 *  - MPU6050 SCL -> Resistencia 150 Ohm -> D21 (GPIO 21)
 *  - LED RGB Rojo  -> D25 (GPIO 25)
 *  - LED RGB Azul  -> D26 (GPIO 26)
 *  - LED RGB Verde -> D27 (GPIO 27)
 */

#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>

// ===================== CONFIGURACION WI-FI ========================
// Pon el nombre y contrasena de tu Wi-Fi (red 2.4 GHz; ESP32 no soporta 5 GHz).
// Si no se conecta en 10 segundos, creara automaticamente su propia red Wi-Fi:
//   SSID: MonitorMotorAC  |  Pass: 12345678  |  IP: 192.168.4.1
#define WIFI_SSID         "TU_RED_WIFI"
#define WIFI_PASSWORD     "TU_CONTRASENA"

// Cambia a true si prefieres usar SIEMPRE la red propia del ESP32 sin router
#define WIFI_MODO_AP      false
#define AP_SSID           "MonitorMotorAC"
#define AP_PASSWORD       "12345678"

#define TCP_PORT          3333
#define UDP_BEACON_PORT   4210

// ===================== CONFIGURACION DE PINES =====================
#define SDA_PIN           22
#define SCL_PIN           21

#define LED_R_PIN         25
#define LED_B_PIN         26
#define LED_G_PIN         27

// Cambia a true si tu LED RGB es de ANODO COMUN (pin comun conectado a 3.3V)
// Dejalo en false si es de CATODO COMUN (pin comun conectado a GND)
#define LED_ANODO_COMUN   false

// ===================== CONFIGURACION I2C Y SENSOR =================
int activeSdaPin = SDA_PIN;
int activeSclPin = SCL_PIN;
uint8_t mpuAddr = 0x68;
#define I2C_FREQ          100000

// Frecuencia de muestreo: 500 Hz (periodo = 2000 us, Nyquist = 250 Hz)
#define SAMPLE_RATE_HZ    500
#define SAMPLE_PERIOD_US  (1000000UL / SAMPLE_RATE_HZ)

// Escala +/-8g (4096 LSB/g): 1 g = 9.80665 m/s^2
static const float ACCEL_SCALE_MS2 = 9.80665f / 4096.0f;

// Eliminacion automatica de gravedad (seguidor DC con corte fc ~= 1.0 Hz a 500 Hz)
static const float GRAV_BETA = 0.01249f;

// ===================== REGISTROS MPU6050 ==========================
#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_ACCEL_CONFIG  0x1C
#define REG_ACCEL_XOUT_H  0x3B
#define REG_PWR_MGMT_1    0x6B
#define REG_WHO_AM_I      0x75

// ===================== WI-FI / TCP / UDP ==========================
WiFiServer tcpServer(TCP_PORT);
WiFiClient tcpClient;
WiFiUDP udpBeacon;
bool wifiApActive = false;
String wifiIpStr = "0.0.0.0";

// Agrupacion de muestras para envio fluido a 500 Hz por Wi-Fi (10 muestras = 20 ms)
String wifiTxBatch = "";
int wifiBatchCount = 0;
String serialCmdBuffer = "";
String tcpCmdBuffer = "";

// ===================== VARIABLES DE ESTADO ========================
bool mpuOk = false;
bool streaming = false;
bool gravInitialized = false;

float gravEstX = 0.0f, gravEstY = 0.0f, gravEstZ = 0.0f;

// Umbrales sincronizables (manual o auto-calibrados por armonicos) en m/s^2
float umbralReposo  = 0.35f;
float umbralAlerta  = 5.0f;
float umbralPeligro = 12.0f;

int consecI2CErrors = 0;
int16_t lastRawAx = 0, lastRawAy = 0, lastRawAz = 0;
int frozenCount = 0;

unsigned long lastSampleUs = 0;
unsigned long lastReconnectMs = 0;
unsigned long lastHealthCheckMs = 0;
unsigned long lastLedUpdateMs = 0;
unsigned long lastBeaconMs = 0;
unsigned long streamStartMs = 0;

float recentMaxPeak = 0.0f;
unsigned long lastMotionMs = 0;

// ===================== ENVIO DUAL (SERIAL + WI-FI) ================
void sendLine(const String &line) {
  Serial.println(line);
  if (tcpClient && tcpClient.connected()) {
    tcpClient.println(line);
  }
}

void flushWifiBatch() {
  if (wifiBatchCount > 0 && tcpClient && tcpClient.connected()) {
    tcpClient.print(wifiTxBatch);
  }
  wifiTxBatch = "";
  wifiBatchCount = 0;
}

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

void runLedSelfTest() {
  setRGB(true, false, false);   // Rojo
  delay(300);
  setRGB(false, true, false);   // Verde
  delay(300);
  setRGB(false, false, true);   // Azul
  delay(300);
  setRGB(false, false, false);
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
    setRGB(true, false, false);   // ROJO: Pico muy alto o motor apagado
  } else if (recentMaxPeak >= umbralAlerta) {
    setRGB(false, true, false);   // VERDE: Alerta (picos elevados)
  } else {
    setRGB(false, false, true);   // AZUL: Todo bien (vibracion segura)
  }

  recentMaxPeak *= 0.85f;
}

// ===================== WI-FI SETUP Y SERVICIO =====================
void initWiFi() {
  WiFi.setSleep(false); // Desactivar ahorro de energia Wi-Fi para baja latencia a 500 Hz

  bool useApOnly = WIFI_MODO_AP || String(WIFI_SSID) == "TU_RED_WIFI";
  if (!useApOnly) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    Serial.print("INFO,WIFI_CONECTANDO,");
    Serial.println(WIFI_SSID);

    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 10000) {
      delay(250);
    }

    if (WiFi.status() == WL_CONNECTED) {
      wifiApActive = false;
      wifiIpStr = WiFi.localIP().toString();
      Serial.print("INFO,WIFI_IP,");
      Serial.println(wifiIpStr);
    } else {
      useApOnly = true;
    }
  }

  if (useApOnly) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASSWORD);
    wifiApActive = true;
    wifiIpStr = WiFi.softAPIP().toString();
    Serial.print("INFO,WIFI_AP,");
    Serial.print(AP_SSID);
    Serial.print(",");
    Serial.println(wifiIpStr);
  }

  tcpServer.begin();
  tcpServer.setNoDelay(true);
  udpBeacon.begin(UDP_BEACON_PORT);
}

void serviceWiFi() {
  // Aceptar nueva conexion TCP del Dashboard (reemplaza si habia una anterior)
  if (tcpServer.hasClient()) {
    WiFiClient incoming = tcpServer.available();
    if (incoming) {
      if (tcpClient && tcpClient.connected()) {
        tcpClient.stop();
      }
      tcpClient = incoming;
      tcpClient.setNoDelay(true);
      wifiTxBatch = "";
      wifiBatchCount = 0;
      Serial.println("INFO,WIFI_CLIENTE_CONECTADO");
    }
  }

  // Enviar beacon UDP cada 2 s para autodescubrimiento desde el Dashboard
  unsigned long now = millis();
  if (now - lastBeaconMs >= 2000) {
    lastBeaconMs = now;
    IPAddress bcast = wifiApActive ? IPAddress(192, 168, 4, 255) : IPAddress(255, 255, 255, 255);
    String msg = "MOTOR_ESP32," + wifiIpStr + "," + String(TCP_PORT) + "," + (mpuOk ? "1" : "0");
    udpBeacon.beginPacket(bcast, UDP_BEACON_PORT);
    udpBeacon.print(msg);
    udpBeacon.endPacket();
  }
}

// ===================== RECUPERACION BUS I2C =======================
void recoverI2CBusOnPins(int sda, int scl) {
  Wire.end();
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, OUTPUT);

  for (int i = 0; i < 9; i++) {
    digitalWrite(scl, HIGH);
    delayMicroseconds(10);
    digitalWrite(scl, LOW);
    delayMicroseconds(10);
  }

  pinMode(sda, OUTPUT);
  digitalWrite(sda, LOW);
  delayMicroseconds(10);
  digitalWrite(scl, HIGH);
  delayMicroseconds(10);
  digitalWrite(sda, HIGH);
  delayMicroseconds(10);

  Wire.begin(sda, scl);
  Wire.setClock(I2C_FREQ);
  Wire.setTimeOut(20);
}

void recoverI2CBus() {
  recoverI2CBusOnPins(activeSdaPin, activeSclPin);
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
  if (Wire.endTransmission(true) != 0) return false;
  if (Wire.requestFrom((uint8_t)mpuAddr, (uint8_t)1, (uint8_t)true) != 1) return false;
  val = Wire.read();
  return true;
}

bool readAccelRaw(int16_t &ax, int16_t &ay, int16_t &az) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(true) != 0) return false;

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
  return (whoAmI != 0x00 && whoAmI != 0xFF);
}

bool tryInitOnPins(int sda, int scl, uint8_t &whoAmI) {
  activeSdaPin = sda;
  activeSclPin = scl;
  recoverI2CBusOnPins(sda, scl);
  delay(5);

  if (probeAddress(0x68, whoAmI)) return true;
  if (probeAddress(0x69, whoAmI)) return true;
  return false;
}

String scanI2CAddresses() {
  String found = "";
  for (uint8_t addr = 0x03; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission(true) == 0) {
      if (found.length() > 0) found += ";";
      found += "0x";
      if (addr < 16) found += "0";
      found += String(addr, HEX);
    }
  }
  return found.length() > 0 ? found : "NINGUNO";
}

bool initMPU6050() {
  uint8_t whoAmI = 0;

  bool found = tryInitOnPins(SDA_PIN, SCL_PIN, whoAmI);
  if (!found) {
    found = tryInitOnPins(SCL_PIN, SDA_PIN, whoAmI);
  }

  if (!found) {
    activeSdaPin = SDA_PIN;
    activeSclPin = SCL_PIN;
    Wire.end();
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(I2C_FREQ);
    Wire.setTimeOut(20);
    String scanRes = scanI2CAddresses();
    int sdaLevel = digitalRead(SDA_PIN);
    int sclLevel = digitalRead(SCL_PIN);
    sendLine("DIAG,SIN_RESPUESTA,D22=" + String(sdaLevel) + ",D21=" + String(sclLevel) + ",SCAN=" + scanRes);
    return false;
  }

  if (!writeReg(REG_PWR_MGMT_1, 0x01)) return false;
  delay(20);
  if (!writeReg(REG_CONFIG, 0x00)) return false;
  if (!writeReg(REG_SMPLRT_DIV, 0x00)) return false;
  if (!writeReg(REG_ACCEL_CONFIG, 0x10)) return false;

  consecI2CErrors = 0;
  frozenCount = 0;
  gravInitialized = false;

  sendLine("DIAG,MPU_OK,SDA=D" + String(activeSdaPin) + ",SCL=D" + String(activeSclPin) +
           ",ADDR=0x" + String(mpuAddr, HEX) + ",WHO=0x" + String(whoAmI, HEX));
  return true;
}

void autoInitGravity() {
  if (!mpuOk) return;
  const int N = 100;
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

// ===================== PROCESAR COMANDOS ==========================
void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd == "START") {
    if (!mpuOk) {
      mpuOk = initMPU6050();
    }
    if (mpuOk) {
      autoInitGravity();
      streaming = true;
      streamStartMs = millis();
      lastMotionMs = streamStartMs;
      recentMaxPeak = 0.0f;
      wifiTxBatch = "";
      wifiBatchCount = 0;
      lastSampleUs = micros();
      sendLine("OK,MPU_CONECTADO");
      sendLine("INFO,INICIADO");
    } else {
      streaming = false;
      sendLine("ERR,MPU_DESCONECTADO");
    }
  } else if (cmd == "STOP") {
    flushWifiBatch();
    streaming = false;
    sendLine("INFO,DETENIDO");
  } else if (cmd == "LEDTEST") {
    runLedSelfTest();
    sendLine("INFO,LEDTEST_OK");
  } else if (cmd == "PING") {
    uint8_t who = 0;
    if (!readReg(REG_WHO_AM_I, who)) {
      mpuOk = false;
      streaming = false;
    }
    sendLine("PONG," + String(mpuOk ? 1 : 0) + "," + String(streaming ? 1 : 0) + "," + wifiIpStr);
  } else if (cmd.startsWith("TH,")) {
    int p1 = cmd.indexOf(',');
    int p2 = cmd.indexOf(',', p1 + 1);
    int p3 = cmd.indexOf(',', p2 + 1);
    if (p1 > 0 && p2 > p1 && p3 > p2) {
      umbralAlerta  = cmd.substring(p1 + 1, p2).toFloat();
      umbralPeligro = cmd.substring(p2 + 1, p3).toFloat();
      umbralReposo  = cmd.substring(p3 + 1).toFloat();
      sendLine("INFO,UMBRALES_ACTUALIZADOS");
    }
  }
}

void readCommandsFromStream(Stream &st, String &buf) {
  while (st.available() > 0) {
    char c = (char)st.read();
    if (c == '\n' || c == '\r') {
      if (buf.length() > 0) {
        handleCommand(buf);
        buf = "";
      }
    } else if (buf.length() < 64) {
      buf += c;
    }
  }
}

// ===================== SETUP Y LOOP PRINCIPAL =====================
void setup() {
  Serial.begin(460800);
  pinMode(LED_R_PIN, OUTPUT);
  pinMode(LED_G_PIN, OUTPUT);
  pinMode(LED_B_PIN, OUTPUT);

  runLedSelfTest();
  initWiFi();

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(I2C_FREQ);
  Wire.setTimeOut(20);
  delay(150);

  mpuOk = initMPU6050();
  if (mpuOk) {
    autoInitGravity();
    sendLine("OK,MPU_CONECTADO");
  } else {
    sendLine("ERR,MPU_DESCONECTADO");
  }

  lastSampleUs = micros();
}

void loop() {
  serviceWiFi();
  readCommandsFromStream(Serial, serialCmdBuffer);
  if (tcpClient && tcpClient.connected()) {
    readCommandsFromStream(tcpClient, tcpCmdBuffer);
  }
  updateStatusLED();

  unsigned long nowMs = millis();

  // 1) Si el MPU esta desconectado, intentar recuperacion cada 1 segundo
  if (!mpuOk) {
    if (nowMs - lastReconnectMs >= 1000) {
      lastReconnectMs = nowMs;
      if (initMPU6050()) {
        mpuOk = true;
        autoInitGravity();
        sendLine("OK,MPU_CONECTADO");
        lastSampleUs = micros();
      } else {
        sendLine("ERR,MPU_DESCONECTADO");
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
        sendLine("ERR,MPU_DESCONECTADO");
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
      flushWifiBatch();
      sendLine("ERR,MPU_DESCONECTADO");
    }
    return;
  }
  consecI2CErrors = 0;

  // Detectar si el sensor quedo congelado o en ceros exactos
  if ((rawAx == 0 && rawAy == 0 && rawAz == 0) ||
      (rawAx == lastRawAx && rawAy == lastRawAy && rawAz == lastRawAz)) {
    frozenCount++;
    if (frozenCount >= 150) {
      uint8_t who = 0;
      if (!readReg(REG_WHO_AM_I, who) || (rawAx == 0 && rawAy == 0 && rawAz == 0)) {
        mpuOk = false;
        streaming = false;
        flushWifiBatch();
        sendLine("ERR,MPU_DESCONECTADO");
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

  float axMs2 = rawAx * ACCEL_SCALE_MS2;
  float ayMs2 = rawAy * ACCEL_SCALE_MS2;
  float azMs2 = rawAz * ACCEL_SCALE_MS2;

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

  float maxAxis = fmaxf(fabsf(vibX), fmaxf(fabsf(vibY), fabsf(vibZ)));
  if (maxAxis > recentMaxPeak) {
    recentMaxPeak = maxAxis;
  }
  if (maxAxis > umbralReposo) {
    lastMotionMs = nowMs;
  }

  // Formatear linea de muestra: D,<tiempo_ms>,<ax>,<ay>,<az>
  unsigned long elapsedMs = nowMs - streamStartMs;
  char lineBuf[56];
  snprintf(lineBuf, sizeof(lineBuf), "D,%lu,%.3f,%.3f,%.3f\n", elapsedMs, vibX, vibY, vibZ);

  // Enviar por USB Serial
  Serial.print(lineBuf);

  // Agrupar de a 10 muestras (~20 ms) para maxima estabilidad a 500 Hz por Wi-Fi
  if (tcpClient && tcpClient.connected()) {
    wifiTxBatch += lineBuf;
    wifiBatchCount++;
    if (wifiBatchCount >= 10) {
      flushWifiBatch();
    }
  }
}
