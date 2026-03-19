#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_BMP280.h>
#include <SD.h>
#include <Servo.h> 

// --- CONFIGURACIÓN DE PINES (HARDWARE) ---
#define BMP_CS 10    
#define SD_CS 4      
#define LED_AMAR 5   
#define LED_VERD 6   
#define LED_ROJO 7   
#define BUZZER 8     
#define SERVO_PIN 9  

// --- ESTRUCTURA DE DATOS (29 BYTES TOTAL) ---
// Usamos __attribute__((packed)) para asegurar compatibilidad con el parser de Node-RED
struct __attribute__((packed)) Telemetria {
  uint32_t ms;        // Tiempo (ms)
  float alt;          // Altitud relativa (m)
  float pres;         // Presión (Pa)
  float temp;         // Temperatura (C)
  float bat;          // Batería (V)
  float vvel;         // Velocidad Vertical (m/s)
  uint32_t errorMask; // Bits de error (0-23)
  uint8_t state;      // Estado actual (0-6)
} tx;

// --- VARIABLES DE CONTROL ---
Adafruit_BMP280 bmp(BMP_CS);
Servo myservo; 
File flightLog;
char nombreArchivo[16];
float presSuelo = 0, altMax = 0;
unsigned long tRadio = 0, tSD = 0;
bool sdOK = false;

// --- VARIABLES DE HEARTBEAT (REDUNDANCIA) ---
unsigned long tHeartbeat = 0;
bool heartbeatArduino = false;  // Heartbeat del Arduino principal
bool heartbeatPC = false;       // Estado del heartbeat último recibido del PC

// ==========================================
// 1. FUNCIONES DE HARDWARE Y SEGURIDAD
// ==========================================

void inicializarSistemas() {
  // BIT 0: MAIN-PC - Error general del procesador central
  if (!bmp.begin()) {
    tx.errorMask |= (1UL << 0);
    digitalWrite(LED_ROJO, HIGH);
  }

  // BIT 5: SD-LOG - Error de escritura o tarjeta extraída
  if (!SD.begin(SD_CS)) {
    tx.errorMask |= (1UL << 5);
  } else {
    for (int i = 0; i < 100; i++) {
      sprintf(nombreArchivo, "V%02d.csv", i);
      if (!SD.exists(nombreArchivo)) {
        flightLog = SD.open(nombreArchivo, FILE_WRITE);
        if(flightLog) {
          flightLog.println("ms,alt,vvel,mask,state");
          sdOK = true;
        } else {
          tx.errorMask |= (1UL << 5); // BIT 5: Fallo archivo
        }
        break;
      }
    }
  }

  // Toma de presión de referencia para altitud cero relativa
  float sumPres = 0;
  for (int i = 0; i < 10; i++) {
    sumPres += bmp.readPressure();
    delay(10);
  }
  presSuelo = sumPres / 10.0;
  
  // OPCIÓN SERVO: Bloqueo inicial
  // myservo.attach(SERVO_PIN);
  // myservo.write(0); 
}

void actualizarSensores() {
  tx.ms = millis();
  float pLeida = bmp.readPressure();
  
  if (pLeida > 100) { 
    tx.pres = pLeida;
    tx.temp = bmp.readTemperature();
    if (presSuelo > 100) {
      tx.alt = 44330 * (1.0 - pow(tx.pres / presSuelo, 0.1903));
    }
  }

  // Derivada de velocidad vertical cada 100ms
  static unsigned long lastMsV = 0;
  static float prevAlt = 0;
  unsigned long dt = millis() - lastMsV;
  if(dt >= 100) {
    tx.vvel = (tx.alt - prevAlt) / (dt / 1000.0);
    prevAlt = tx.alt;
    lastMsV = millis();
  }
}

void logToSD() {
  if (sdOK) {
    flightLog.print(tx.ms);    flightLog.print(",");
    flightLog.print(tx.alt);   flightLog.print(",");
    flightLog.print(tx.vvel);  flightLog.print(",");
    flightLog.print(tx.errorMask); flightLog.print(",");
    flightLog.println(tx.state);
    flightLog.flush(); // Forzado de escritura para evitar pérdida en impacto
  }
}

void gestionarHeartbeat() {
  // HEARTBEAT ARDUINO -> PC: Alterna cada 500ms
  if (millis() - tHeartbeat >= 500) {
    heartbeatArduino = !heartbeatArduino;
    tHeartbeat = millis();
    // Aquí se envía el estado del heartbeat al PC o se controla un pin
    // digitalWrite(HEARTBEAT_PIN, heartbeatArduino); // DESCOMENTAR si hay pin disponible
  }
  
  // Verificación de heartbeat del PC: Si no cambia en 2s, marcar error
  // TODO: Implementar lectura del heartbeat del PC desde pin digital o comando serial
  // if (/* heartbeat del PC no ha cambiado en 2s */) {
  //   tx.errorMask |= (1UL << 22); // BIT 22: PC-2 (Fallo del PC de respaldo)
  // }
}

// ==========================================
// 2. MÁQUINA DE ESTADOS FINITOS (FSM)
// ==========================================

void gestionarVuelo() {
  bool blink = (millis() / 500) % 2;

  switch (tx.state) {
    case 0: // IDLE
      digitalWrite(LED_AMAR, blink);
      digitalWrite(LED_VERD, LOW);
      tx.errorMask &= ~(1UL << 21); // Limpiar BIT 21: ARM
      break;

    case 1: // ARMED
      digitalWrite(LED_AMAR, LOW);
      digitalWrite(LED_VERD, HIGH);
      tx.errorMask |= (1UL << 21); // BIT 21: ARM - SISTEMA ARMADO
      if (tx.alt > 10.0) { 
        tx.state = 2; 
        tx.errorMask |= (1UL << 23); // BIT 23: T.O. - TAKE-OFF
      }
      break;

    case 2: // BOOST
      tx.errorMask |= (1UL << 19); // BIT 19: IMP - IMPULSO
      if (tx.vvel < 10.0 && tx.alt > 20.0) tx.state = 3; 
      break;

    case 3: // COASTING
      tx.errorMask &= ~(1UL << 19); // Limpiar BIT 19: IMP
      if (tx.alt > altMax) altMax = tx.alt;
      if (altMax - tx.alt > 1.5) tx.state = 4;
      break;

    case 4: // DEPLOY (CLIC DE APERTURA)
      tx.errorMask |= (1UL << 20); // BIT 20: APOG - APOGEO
      tx.errorMask |= (1UL << 16); // BIT 16: CHUTE - PARACAÍDAS
      // myservo.write(90);        // <--- DESCOMENTAR PARA SERVO FÍSICO
      tx.state = 5; 
      break;

    case 5: // DESCENT
      digitalWrite(LED_VERD, LOW);
      digitalWrite(LED_ROJO, blink);
      digitalWrite(BUZZER, (millis() / 200) % 2); 
      if (tx.alt < 3.0 && abs(tx.vvel) < 1.0) tx.state = 6;
      break;

    case 6: // LANDED
      digitalWrite(BUZZER, LOW);
      digitalWrite(LED_ROJO, HIGH);
      if (sdOK) { flightLog.close(); sdOK = false; }
      break;
  }
}

// ==========================================
// 3. CONTROL POR SERIAL (COMANDOS)
// ==========================================

void procesarComandos() {
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim(); cmd.toUpperCase();

    if (cmd == "ARM") {
      tx.state = 1;
      presSuelo = bmp.readPressure();
      Serial.println("ACK: SISTEMA ARMADO");
    } 
    else if (cmd == "ABORT") {
      tx.state = 6;
      tx.errorMask |= (1UL << 31);
      if (sdOK) { flightLog.close(); sdOK = false; }
      Serial.println("ACK: ABORTO MANUAL");
    }
    else if (cmd == "RESET") {
      tx.state = 0; tx.errorMask = 0; altMax = 0;
      Serial.println("ACK: RESET LOGICO");
    }
    else if (cmd == "CALIB") {
      presSuelo = bmp.readPressure();
      Serial.println("ACK: SUELO CALIBRADO");
    }
  }
}

// ==========================================
// 4. CICLO PRINCIPAL
// ==========================================

void setup() {
  Serial.begin(115200);
  pinMode(LED_AMAR, OUTPUT); pinMode(LED_VERD, OUTPUT); 
  pinMode(LED_ROJO, OUTPUT); pinMode(BUZZER, OUTPUT);
  inicializarSistemas();
}

void loop() {
  actualizarSensores(); // Adquisición
  gestionarVuelo();     // Inteligencia
  procesarComandos();   // Control externo
  gestionarHeartbeat(); // Monitoreo de redundancia

  // Task Scheduler: Telemetría por Radio/Serial a 10Hz
  if (millis() - tRadio >= 100) { 
    Serial.write('$'); Serial.write('$');
    Serial.write((uint8_t*)&tx, sizeof(tx));
    Serial.write('\n');
    tRadio = millis(); 
  }

  // Task Scheduler: Grabación en SD a 5Hz
  if (millis() - tSD >= 200) { 
    logToSD();
    tSD = millis(); 
  }
}

// ==========================================
// 5. MAPEO COMPLETO DE BITS DE ERROR
// ==========================================
// INSTRUCCIONES: Descomentar y integrar según tus sensores disponibles
// Tabla de referencia para los 24 bits de diagnóstico
// 
// ==========================================
// FILA 1: ERRORES DE HARDWARE (BITS 0-7)
// ==========================================
/*
// BIT 0: MAIN-PC - Error general del procesador central
// Usar si hay detección de fallos críticos del sistema
// if (systemFailed) {
//   tx.errorMask |= (1UL << 0);
// } else {
//   tx.errorMask &= ~(1UL << 0);
// }

// BIT 1: IMU - Fallo de conexión/datos del acelerómetro/giro
// #include <MPU6050.h> o similar
// MPU6050 imu;
// void verificarIMU() {
//   if (!imu.testConnection()) {
//     tx.errorMask |= (1UL << 1);
//   } else {
//     tx.errorMask &= ~(1UL << 1);
//   }
// }

// BIT 2: BAR - Barómetro: Error de lectura o desconexión
// if (!bmp.begin()) {
//   tx.errorMask |= (1UL << 2);
// } else {
//   tx.errorMask &= ~(1UL << 2);
// }

// BIT 3: BATT - Voltaje por debajo de 3.6V (Batería crítica)
// #define BATT_PIN A0
// float voltage = analogRead(BATT_PIN) * (5.0 / 1023.0) * (voltage_divider);
// if (voltage < 3.6) {
//   tx.errorMask |= (1UL << 3);
// } else {
//   tx.errorMask &= ~(1UL << 3);
// }

// BIT 4: SERV - Fallo de corriente o bloqueo del Servo
// void verificarServo() {
//   int servoPos = myservo.read();
//   if (servoPos < 0 || servoPos > 180) { // Valor inválido
//     tx.errorMask |= (1UL << 4);
//   } else {
//     tx.errorMask &= ~(1UL << 4);
//   }
// }

// BIT 5: SD-LOG - Error de escritura o tarjeta extraída
// YA IMPLEMENTADO en inicializarSistemas()

// BIT 6: GPS - Sin señal de satélites o fallo de módulo
// #include <TinyGPS++.h>
// TinyGPSPlus gps;
// void verificarGPS() {
//   if (!gps.location.isValid()) {
//     tx.errorMask |= (1UL << 6);
//   } else {
//     tx.errorMask &= ~(1UL << 6);
//   }
// }

// BIT 7: RF-LINK - Pérdida de paquetes o señal débil (RSSI)
// if (rssi < RSSI_THRESHOLD) {
//   tx.errorMask |= (1UL << 7);
// } else {
//   tx.errorMask &= ~(1UL << 7);
// }
*/

// ==========================================
// FILA 2: ERRORES DINÁMICOS (BITS 8-15)
// ==========================================
/*
// BIT 8: TRACK - Seguimiento de trayectoria activo
// if (trackingActive) {
//   tx.errorMask |= (1UL << 8);
// } else {
//   tx.errorMask &= ~(1UL << 8);
// }

// BIT 9: SPEED - Superado límite de velocidad de diseño
// #define MAX_DESIGN_SPEED 150.0 // m/s
// if (abs(tx.vvel) > MAX_DESIGN_SPEED) {
//   tx.errorMask |= (1UL << 9);
// } else {
//   tx.errorMask &= ~(1UL << 9);
// }

// BIT 10: GIRO - Rotación excesiva (Roll) detectada
// #define MAX_ROLL 45.0 // grados
// if (imu.getRotationX() > MAX_ROLL) { // Necesita IMU
//   tx.errorMask |= (1UL << 10);
// } else {
//   tx.errorMask &= ~(1UL << 10);
// }

// BIT 11: C-ALT - Altitud de crucero / Target alcanzado
// #define TARGET_ALTITUDE 5000.0 // metros
// if (tx.alt >= TARGET_ALTITUDE) {
//   tx.errorMask |= (1UL << 11);
// } else {
//   tx.errorMask &= ~(1UL << 11);
// }

// BIT 12: MAX-G - Superadas las Gs máximas estructurales
// #define MAX_G_STRUCTURAL 20.0 // Gs
// float accelMagnitude = sqrt(ax*ax + ay*ay + az*az) / 9.81; // en Gs
// if (accelMagnitude > MAX_G_STRUCTURAL) {
//   tx.errorMask |= (1UL << 12);
// } else {
//   tx.errorMask &= ~(1UL << 12);
// }

// BIT 13: ACC-CAL - Calibración de acelerómetros en curso
// if (isCalibrating) {
//   tx.errorMask |= (1UL << 13);
// } else {
//   tx.errorMask &= ~(1UL << 13);
// }

// BIT 14: VIB - Vibración Crítica: Detectada en Max-Q
// if (detectarVibracionCritica()) {
//   tx.errorMask |= (1UL << 14);
// } else {
//   tx.errorMask &= ~(1UL << 14);
// }

// BIT 15: INTERF - Interferencias detectadas en el bus I2C/SPI
// if (i2cErrorCount > THRESHOLD || spiErrorCount > THRESHOLD) {
//   tx.errorMask |= (1UL << 15);
// } else {
//   tx.errorMask &= ~(1UL << 15);
// }
*/

// ==========================================
// FILA 3: ERRORES DE MISIÓN (BITS 16-23)
// ==========================================
/*
// BIT 16: CHUTE - PARACAÍDAS: Desplegado (Estado 4)
// YA IMPLEMENTADO en gestionarVuelo() - case 4

// BIT 17: TEMP - Temperatura interna fuera de rango
// if (tx.temp < -40 || tx.temp > 85) {
//   tx.errorMask |= (1UL << 17);
// } else {
//   tx.errorMask &= ~(1UL << 17);
// }

// BIT 18: PAYL - Carga útil (Payload) activada/liberada
// if (payloadActivated) {
//   tx.errorMask |= (1UL << 18);
// } else {
//   tx.errorMask &= ~(1UL << 18);
// }

// BIT 19: IMP - IMPULSO: Motor quemando (Estado 2)
// YA IMPLEMENTADO en gestionarVuelo() - case 2

// BIT 20: APOG - APOGEO: Punto de máxima altura detectado
// YA IMPLEMENTADO en gestionarVuelo() - case 4

// BIT 21: ARM - SISTEMA ARMADO: Listo para ignición
// YA IMPLEMENTADO en gestionarVuelo() - case 1 y case 0

// BIT 22: PC-2 - Fallo en el computador de respaldo
// if (heartbeatPC_Lost) {
//   tx.errorMask |= (1UL << 22);
// } else {
//   tx.errorMask &= ~(1UL << 22);
// }

// BIT 23: T.O. - TAKE-OFF: Despegue confirmado (+10m)
// YA IMPLEMENTADO en gestionarVuelo() - case 1 (cuando alt > 10m)
*/

// ==========================================
// 6. EXTENSIÓN: ESTRUCTURA DE TELEMETRÍA AMPLIADA (OPCIONAL)
// ==========================================
/*
// Si necesitas enviar más datos (IMU, GPS, batería, etc.), 
// considera expandir la estructura Telemetria. Ejemplo:

struct __attribute__((packed)) TelemetriaExtendida {
  uint32_t ms;           // Tiempo (ms)
  float alt;             // Altitud relativa (m)
  float pres;            // Presión (Pa)
  float temp;            // Temperatura (C)
  float bat;             // Batería (V)
  float vvel;            // Velocidad Vertical (m/s)
  float accelX, accelY, accelZ;  // Aceleración (m/s²) - IMU
  float gyroX, gyroY, gyroZ;     // Rotación (°/s) - IMU
  float lat, lon;        // Latitud, Longitud - GPS
  uint32_t errorMask;    // Bits de error (0-23)
  uint8_t state;         // Estado actual (0-6)
  uint8_t rssi;          // Potencia de señal RF (%)
} txExt;
// TOTAL TAMAÑO: ~60 bytes (ajustar según necesidad)

// Para usar en loop():
// Serial.write((uint8_t*)&txExt, sizeof(txExt));
*/

// ==========================================
// 7. NOTAS SOBRE SENSORES PENDIENTES
// ==========================================
/*
SENSORES A INTEGRAR (según tu plan):
- IMU (MPU6050 o MPU9250): Para aceleración y rotación
  → Conectar por I2C (SDA, SCL)
  → Bits relacionados: 1, 10, 12, 13, 14
  
- GPS (NEO-6M o similar): Para posición
  → Conectar por Serial (RX, TX) a UART 1 o software serial
  → Bits relacionados: 6, 11
  
- Sensor de Batería: Para voltaje
  → Conectar a puerto analógico (A0-A5)
  → Bits relacionados: 3
  
- Heartbeat PC Redundancia: Para monitoreo bidireccional
  → Conectar pin digital (entrada/salida)
  → Bits relacionados: 21, 22
  → Ya hay placeholder en gestionarHeartbeat()
*/
