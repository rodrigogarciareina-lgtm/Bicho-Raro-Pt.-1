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
  uint32_t errorMask; // Bits de error (0-7) y eventos (16-31)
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

// ==========================================
// 1. FUNCIONES DE HARDWARE Y SEGURIDAD
// ==========================================

void inicializarSistemas() {
  // BIT 0: Error en sensor de presión
  if (!bmp.begin()) {
    tx.errorMask |= (1UL << 0);
    digitalWrite(LED_ROJO, HIGH);
  }

  // Gestión de tarjeta SD y creación de archivo dinámico
  if (!SD.begin(SD_CS)) {
    tx.errorMask |= (1UL << 1); // BIT 1: Fallo SD
  } else {
    for (int i = 0; i < 100; i++) {
      sprintf(nombreArchivo, "V%02d.csv", i);
      if (!SD.exists(nombreArchivo)) {
        flightLog = SD.open(nombreArchivo, FILE_WRITE);
        if(flightLog) {
          flightLog.println("ms,alt,vvel,mask,state");
          sdOK = true;
        } else {
          tx.errorMask |= (1UL << 2); // BIT 2: Fallo archivo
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

// ==========================================
// 2. MÁQUINA DE ESTADOS FINITOS (FSM)
// ==========================================

void gestionarVuelo() {
  bool blink = (millis() / 500) % 2;

  switch (tx.state) {
    case 0: // IDLE
      digitalWrite(LED_AMAR, blink);
      digitalWrite(LED_VERD, LOW);
      tx.errorMask &= ~(1UL << 19); 
      break;

    case 1: // ARMED
      digitalWrite(LED_AMAR, LOW);
      digitalWrite(LED_VERD, HIGH);
      tx.errorMask |= (1UL << 19); 
      if (tx.alt > 10.0) { 
        tx.state = 2; 
        tx.errorMask |= (1UL << 18); // FLAG: T.O.
      }
      break;

    case 2: // BOOST
      if (tx.vvel < 10.0 && tx.alt > 20.0) tx.state = 3; 
      break;

    case 3: // COASTING
      tx.errorMask |= (1UL << 20); 
      if (tx.alt > altMax) altMax = tx.alt;
      if (altMax - tx.alt > 1.5) tx.state = 4;
      break;

    case 4: // DEPLOY (CLIC DE APERTURA)
      tx.errorMask |= (1UL << 17); // BIT APOGEO
      tx.errorMask |= (1UL << 16); // BIT PARACAIDAS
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