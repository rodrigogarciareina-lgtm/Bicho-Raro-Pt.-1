#include <Arduino.h> // Necesario en VS Code / PlatformIO
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_BMP280.h>
#include <SD.h>

// --- ASIGNACIÓN DE PINES ---
#define BMP_CS 10
#define SD_CS 4
#define LED_AMAR 5
#define LED_VERD 6
#define LED_ROJO 7
#define BUZZER 8

// --- ESTRUCTURA DE TELEMETRÍA (29 bytes) ---
struct __attribute__((packed)) Telemetria {
  uint32_t ms;        // 0-3
  float alt;          // 4-7
  float pres;         // 8-11
  float temp;         // 12-15
  float bat;          // 16-19
  float vvel;         // 20-23
  uint32_t errorMask; // 24-27 (Bits de diagnóstico)
  uint8_t state;      // 28
} tx;

// --- VARIABLES DE CONTROL ---
Adafruit_BMP280 bmp(BMP_CS);
File flightLog;
char nombreArchivo[16];
float presSuelo = 0, altMax = 0;
unsigned long tRadio = 0, tSD = 0;
bool sdOK = false;

// ==========================================
// FUNCIONES DE HARDWARE
// ==========================================

void inicializarSistemas() {
  // BIT 0: Fallo BMP280
  if (!bmp.begin()) {
    tx.errorMask |= (1UL << 0);
    digitalWrite(LED_ROJO, HIGH);
  }

  // BIT 1: Fallo SD | BIT 2: Fallo Archivo
  if (!SD.begin(SD_CS)) {
    tx.errorMask |= (1UL << 1);
  } else {
    for (int i = 0; i < 100; i++) {
      sprintf(nombreArchivo, "V%02d.csv", i);
      if (!SD.exists(nombreArchivo)) {
        flightLog = SD.open(nombreArchivo, FILE_WRITE);
        if(flightLog) {
          flightLog.println("ms,alt,pres,temp,vvel,mask,state");
          sdOK = true;
        } else {
          tx.errorMask |= (1UL << 2);
        }
        break;
      }
    }
  }
  
  presSuelo = bmp.readPressure();
  tx.state = 0; 
}

void actualizarSensores() {
  static unsigned long lastMsV = 0;
  static float prevAlt = 0;
  
  tx.ms = millis();
  float pLeida = bmp.readPressure();
  
  if (pLeida > 100) { // Protección contra lectura nula
    tx.pres = pLeida;
    tx.temp = bmp.readTemperature();
    if (presSuelo > 100) {
      tx.alt = 44330 * (1.0 - pow(tx.pres / presSuelo, 0.1903));
    }
  } else {
    tx.errorMask |= (1UL << 0);
  }
  
  // Velocidad Vertical (m/s) cada 100ms
  unsigned long dt = millis() - lastMsV;
  if(dt >= 100) {
    tx.vvel = (tx.alt - prevAlt) / (dt / 1000.0);
    prevAlt = tx.alt;
    lastMsV = millis();
  }
}

// ==========================================
// LÓGICA DE VUELO Y ESTADOS
// ==========================================

void gestionarVuelo() {
  bool blink = (millis() / 500) % 2;

  switch (tx.state) {
    case 0: // IDLE
      digitalWrite(LED_AMAR, blink);
      digitalWrite(LED_VERD, LOW);
      digitalWrite(BUZZER, LOW);
      tx.errorMask &= ~(1UL << 19); // Bit ARM off
      break;

    case 1: // ARMED
      digitalWrite(LED_AMAR, LOW);
      digitalWrite(LED_VERD, HIGH);
      tx.errorMask |= (1UL << 19); // Bit ARM on para Node-RED
      
      if (tx.alt > 10.0) { 
        tx.state = 2; 
        tx.errorMask |= (1UL << 18); // BIT LIFTOFF (T.O.)
      }
      break;

    case 2: // BOOST / ASCENSO
      if (tx.alt > altMax) altMax = tx.alt;
      if (altMax - tx.alt > 2.0) {
        tx.state = 5; 
        tx.errorMask |= (1UL << 17); // BIT APOGEO
        tx.errorMask |= (1UL << 16); // BIT PARACAÍDAS (CHUTE)
      }
      break;

    case 5: // DESCENSO
      digitalWrite(LED_VERD, LOW);
      digitalWrite(LED_ROJO, blink);
      digitalWrite(BUZZER, (millis() / 200) % 2); // Pitido apertura
      
      if (tx.alt < 3.0 && abs(tx.vvel) < 1.0) {
        tx.state = 6;
        tx.errorMask |= (1UL << 19); // Reusamos para marcar LANDED
      }
      break;

    case 6: // LANDED
      digitalWrite(BUZZER, LOW);
      digitalWrite(LED_ROJO, HIGH);
      if (sdOK) { flightLog.flush(); flightLog.close(); sdOK = false; }
      break;
  }
}

void procesarComandos() {
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim(); cmd.toUpperCase();

    if (cmd == "ARM") {
      tx.state = 1;
      presSuelo = bmp.readPressure();
      Serial.println("root@mt1:~$ ACK: ARMADO");
    } 
    else if (cmd == "ABORT") {
      tx.state = 6;
      tx.errorMask |= (1UL << 31);
      if (sdOK) { flightLog.close(); sdOK = false; }
      Serial.println("root@mt1:~$ ALERTA: ABORTO");
    }
    else if (cmd == "CHUTE") {
      tx.state = 5;
      tx.errorMask |= (1UL << 16);
      Serial.println("root@mt1:~$ ACK: CHUTE MANUAL");
    }
    else if (cmd == "RESET") {
      tx.state = 0; tx.errorMask = 0; altMax = 0;
      Serial.println("root@mt1:~$ ACK: RESET");
    }
    else if (cmd == "CALIB") {
      presSuelo = bmp.readPressure();
      Serial.println("root@mt1:~$ ACK: CALIBRADO");
    }
  }
}

// ==========================================
// SETUP & LOOP
// ==========================================

void setup() {
  Serial.begin(115200);
  pinMode(LED_AMAR, OUTPUT); pinMode(LED_VERD, OUTPUT); 
  pinMode(LED_ROJO, OUTPUT); pinMode(BUZZER, OUTPUT);
  inicializarSistemas();
}

void loop() {
  actualizarSensores();
  gestionarVuelo();
  procesarComandos();

  // Envío a Node-RED (10Hz)
  if (millis() - tRadio >= 100) { 
    Serial.write('$'); Serial.write('$');
    Serial.write((uint8_t*)&tx, sizeof(tx));
    Serial.write('\n');
    tRadio = millis(); 
  }

  // Guardado SD (5Hz)
  if (sdOK && (millis() - tSD >= 200)) { 
    flightLog.print(tx.ms);    flightLog.print(",");
    flightLog.print(tx.alt);   flightLog.print(",");
    flightLog.print(tx.vvel);  flightLog.print(",");
    flightLog.print(tx.errorMask); flightLog.print(",");
    flightLog.println(tx.state);
    flightLog.flush();
    tSD = millis(); 
  }
}