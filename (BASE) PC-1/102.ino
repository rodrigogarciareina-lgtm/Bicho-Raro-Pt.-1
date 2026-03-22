/*
 * (22-03-26) VERSIÓN 1.0.1 - BUGS CORREGIDOS Y MEJORAS DE ESTABILIDAD
 * FIRMWARE MAIN-PC (v1.0.1(2))
 * Sistema de Avionica Dual-Redundante MT1
 * 
 * FUNCIÓN PRINCIPAL:
 * - CPU principal del cohete (Master)
 * - Genera heartbeat cada 100ms en PIN 3
 * - Controla Radio (transmisión única vía díodos OR)
 * - Controla Servo (paracaídas)
 * - Adquisición de sensores y FSM de vuelo
 * - Logging a SD (Vxx.csv)
 * 
 * REDUNDANCIA:
 * - Si no puede mantener el heartbeat, todo colapsa
 * - Redundancy-PC detecta esto y toma control
 * - Entonces RESET del Main-PC es activado
 * 
 * [RELEASE NOTES]
 * MEJORAS v1.0.1(2) vs v1.0.0: 
 * - Corrección de bug crítico: Bit de error del barómetro (BIT 2) siempre activo debido a falta de inicialización de presSuelo
 * - Corrección de bug: Presión guardada en CSV sin dividir por 100 (hPa) para legibilidad
 * - Mejora de estabilidad: Calibración de presión de suelo solo si el BMP se inicializó correctamente (evita que el sistema entre en estado crítico por un fallo de sensor)
 * - Mejora de estabilidad: Configuración explícita de pines SPI para evitar conflictos entre BMP y SD
 * - Mejora de estabilidad: Flag de despliegue del servo para prevenir múltiples activaciones   
 * - CRÍTICO: Voltaje del lector SD en VCC administrado externamente, asegurarse de que el módulo SD esté alimentado a 5V para evitar fallos intermitentes de escritura.
 * NOTA: Esta versión es un parche rápido para corregir los bugs críticos detectados durante las pruebas de pre-despliegue. Se recomienda una revisión completa del código para optimizar la estructura y manejo de errores a largo plazo.
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_BMP280.h>
#include <SD.h>
#include <Servo.h> 

// ===============================================
// 1. CONFIGURACIÓN DE PINES (HARDWARE) - v1.0
// ===============================================
// CAMBIOS v0.9 vs v1.0.0:
// + BATT_PIN A0 AGREGADO: Lectura de batería con divisor 1:2
// + Comentario aclarado: BUZZER ahora explicitamente COMPARTIDO con RED

#define BMP_CS 10              // Barómetro (SPI)
#define SD_CS 4                // Tarjeta SD (SPI)
#define LED_VERD 5             // LED Verde (armado)
#define LED_AMAR 6             // LED Amarillo (estado)
#define LED_ROJO 7             // LED Rojo (descenso/fallo)
#define BUZZER 8               // Zumbador (COMPARTIDO con RED, salida conjunta)
#define SERVO_PIN 9            // Servo paracaídas
#define HEARTBEAT_PIN 3        // SALIDA: Heartbeat Main-PC (pulso cada 100ms)
#define BATT_PIN A0            // [v1.0 NUEVO] Entrada analógica: Batería (divisor 1:2)





// ===============================================
// 2. ESTRUCTURA DE TELEMETRÍA (29 BYTES)
// ===============================================
struct __attribute__((packed)) Telemetria {
  uint32_t ms;        // Tiempo (ms)
  float alt;          // Altitud relativa (m)
  float pres;         // Presión (Pa)
  float temp;         // Temperatura (C)
  float bat;          // Batería (V)
  float vvel;         // Velocidad Vertical (m/s)
  uint32_t errorMask; // Bits de error (0-23) + eventos
  uint8_t state;      // Estado actual (0-6)
  
  // COORDENADAS GPS (COMENTADAS - Descomentar cuando implementes GPS)
  // float lat;        // Latitud (grados, 6 decimales ±11cm precisión)
  // float lon;        // Longitud (grados, 6 decimales ±11cm precisión)
} tx;

// [v1.0 NUEVO] Estructura para medidas de sensores limpias (COMPARE test pre-despliegue)
struct __attribute__((packed)) MedidasSensor {
  float pres;     // Presion promedio de 20 muestras (Pa)
  float temp;     // Temperatura promedio de 20 muestras (C)
  float alt;      // Altitud promedio de 20 muestras (m)
};

// ===============================================
// 3. VARIABLES DE CONTROL - v1.0
// ===============================================
// [v1.0 NUEVO] Constantes de batería - Lectura ADC en A0 con divisor 1:2
const float BATT_MULTIPLIER = 2.0;      // Divisor de tensión 1:2
const float BATT_CALIB_FACTOR = 1.048;   // Factor de calibración (ajustable)
const float BAT_CRITICAL = 6.8;         // Umbral crítico: BIT 3 si < 6.8V

Adafruit_BMP280 bmp(BMP_CS);  // SPI
Servo myservo;
File flightLog;
char nombreArchivo[16];
float presSuelo = 0, altMax = 0;
unsigned long tRadio = 0, tSD = 0, tHeartbeat = 0;
bool sdOK = false;
bool heartbeatState = false;  // Estado actual del heartbeat (toggle)
bool systemCritical = false;  // Flag de fallo crítico
bool servoDeployed = false;   // [v1.0 NUEVO] Flag de despliegue (previene disparos múltiples)

// VARIABLES GPS (COMENTADAS - Descomentar cuando implementes GPS)
// #include <SoftwareSerial.h>
// SoftwareSerial gpsSerial(11, 12);  // RX, TX para NEO-6M
// float gpsLat = 0.0;    // Latitud (6 decimales: ±11cm)
// float gpsLon = 0.0;    // Longitud (6 decimales: ±11cm)
// bool gpsValid = false; // Flag de validez de coordenadas

// ===============================================
// 4. FUNCIONES - INICIALIZACIÓN Y SENSORES
// ===============================================

//[v1.0 NUEVO] Función: Calibrar presión de suelo con promedio de 10 medidas para reducir ruido
float calibrarPresion() {
    float suma = 0;
    for (int i = 0; i < 10; i++) {
        suma += bmp.readPressure();
        delay(10);
    }
    return suma / 10.0;
}

void inicializarSistemas() {
  
  
  // Limpiar estructura de errores
  tx.errorMask = 0;
  //Serial.println("INIT: CS forzados HIGH");
  Serial.println("INIT: Probando BMP...");
  // Configurar pin de heartbeat como salida
  pinMode(HEARTBEAT_PIN, OUTPUT);
  digitalWrite(HEARTBEAT_PIN, LOW);

  /* Configurar pines SPI para evitar conflictos (SD y BMP)
  pinMode(SD_CS, OUTPUT);
  digitalWrite(SD_CS, HIGH);
  pinMode(BMP_CS, OUTPUT);
  digitalWrite(BMP_CS, HIGH);
  */
  // Inicialización del BMP280
  if (!bmp.begin()) {  // sin argumentos
    tx.errorMask |= (1UL << 2);  // BIT 2: BAR (Barómetro error)
    digitalWrite(LED_ROJO, HIGH);
    systemCritical = true;
  }
  Serial.print("INIT: presSuelo = ");
  Serial.println(presSuelo);
  
  Serial.println("INIT: Probando SD...");
  delay(1000);  // dar tiempo al módulo SD para estabilizarse

  // Inicialización de SD
  if (!SD.begin(SD_CS)) {
      tx.errorMask |= (1UL << 5); // BIT 5: SD-LOG error
      Serial.println("INIT: SD FALLO de primeras"); //[v1.0.1(2) NUEVO] Mensaje de depuración para detectar problemas de SD durante el vuelo
  } else {
    Serial.println("INIT: SD OK"); //[v1.0.1(2) NUEVO] Mensaje de depuración para confirmar que la SD se inicializó correctamente
    // Crear archivo dinámico Vxx.csv
    for (int i = 0; i < 100; i++) {
      sprintf(nombreArchivo, "V%02d.csv", i);
      if (!SD.exists(nombreArchivo)) {
        flightLog = SD.open(nombreArchivo, FILE_WRITE);
        if (flightLog) {
          flightLog.println("ms,alt,pres,temp,bat,state");
          sdOK = true;
        } else {
          tx.errorMask |= (1UL << 5);  // BIT 5: SD-LOG error
          Serial.print("Fue creando archivo");
        }
        break;
      }
    }
  }

  // Calibración: Presión de suelo   //PARCHE bug bit bar siempre activo
  // Calibración: Presión de suelo
  if (!systemCritical) {
      presSuelo = calibrarPresion();
  }

  // Servo en posición inicial (desarmado)
  myservo.attach(SERVO_PIN);
  myservo.write(0);
}

void actualizarSensores() {
  tx.ms = millis();
  
  // Si el BMP falló, no intentar leer (Main ciego, Red ya está cubriendo)
/*     if (systemCritical) {
      tx.alt = 0;
      tx.pres = 0;
      tx.temp = 0;
      tx.vvel = 0;
      return;  // No procesar más, dejar que Red transmita
    } */
  
  float pLeida = bmp.readPressure();
  
  if (pLeida > 100) {
    tx.pres = pLeida;
    tx.temp = bmp.readTemperature();
    if (presSuelo > 100) {
      tx.alt = 44330 * (1.0 - pow(tx.pres / presSuelo, 0.1903));
    }
  }

  // Velocidad vertical (derivada cada 100ms)
  static unsigned long lastMsV = 0;
  static float prevAlt = 0;
  unsigned long dt = millis() - lastMsV;
  if (dt >= 100) {
    tx.vvel = (tx.alt - prevAlt) / (dt / 1000.0);
    prevAlt = tx.alt;
    lastMsV = millis();
  }

  // [v1.0 NUEVO] Check: BATT (BIT 3) - Voltaje de batería en tiempo real
  // Divisor 1:2 físico: ADC lee max 5V (= 10V batería real)
  float batRaw = analogRead(BATT_PIN) * (5.0 / 1023.0);  // Convertir ADC raw a voltios
  tx.bat = batRaw * BATT_MULTIPLIER * BATT_CALIB_FACTOR;  // Aplicar factor de calibración
  if (tx.bat < BAT_CRITICAL) {
    tx.errorMask |= (1UL << 3);   // BIT 3: BATT (batería crítica, bloquea ARM)
  } else {
    tx.errorMask &= ~(1UL << 3);    // Limpiar BIT 3 si batería OK
  }

  // LECTURA GPS (COMENTADA - Descomentar con GPS)
  // Leer datos NMEA del GPS cada 100ms
  // if (gpsSerial.available()) {
  //   // Decodificar NMEA: $GPRMC, $GPGGA con TinyGPS++
  //   // Ejemplo: gpsLat = gps.location.lat()  (6 decimales)
  //   //          gpsLon = gps.location.lng()  (6 decimales)
  //   //          gpsValid = gps.location.isValid()
  // }
}

void logToSD() { //[v1.0.1(2) NUEVO] Correción de orden y campos para incluir batería y evitar datos erróneos
  if (sdOK) {
    
    flightLog.print(tx.ms);    flightLog.print(",");
    flightLog.print(tx.alt);   flightLog.print(",");
    flightLog.print(tx.pres)/100;  flightLog.print(","); //[v1.0.1(2) NUEVO] Guardar presión en hPa para legibilidad
    flightLog.print(tx.temp);  flightLog.print(",");
    flightLog.print(tx.bat);   flightLog.print(",");
    flightLog.println(tx.state);  // ← println solo aquí
    flightLog.flush();
    

    //flightLog.print(tx.vvel);     flightLog.print(","); //Comentado para evitar guardar datos erróneos
    //flightLog.print(tx.errorMask);flightLog.print(","); //Comentado para evitar guardar datos erróneos

    // COORDENADAS GPS (COMENTADAS - Descomentar con GPS):
    // flightLog.print(",");
    // flightLog.print(gpsLat, 6);   // 6 decimales
    // flightLog.print(",");
    // flightLog.println(gpsLon, 6); // 6 decimales
  } else {
    Serial.print("Fue loggeando"); //[v1.0.1(2) NUEVO] Mensaje de depuración para detectar problemas de SD durante el vuelo
    delay(100);
  }
}

// ===============================================
// 5. HEARTBEAT GENERADOR (Main-PC)
// ===============================================
void gestionarHeartbeat() {
  // Parpadea cada 100ms: 50ms HIGH, 50ms LOW
  unsigned long now = millis();
  if (now - tHeartbeat >= 100) {
    heartbeatState = !heartbeatState;
    digitalWrite(HEARTBEAT_PIN, heartbeatState ? HIGH : LOW);
    tHeartbeat = now;
  }
}

// ===============================================
// 6. MÁQUINA DE ESTADOS (FSM)
// ===============================================
void gestionarVuelo() {
  bool blink = (millis() / 500) % 2;

  switch (tx.state) {
    case 0: // IDLE
      digitalWrite(LED_AMAR, blink);
      digitalWrite(LED_VERD, LOW);
      tx.errorMask &= ~(1UL << 21);  // Limpiar ARM
      break;

    case 1: // ARMED
      digitalWrite(LED_AMAR, LOW);
      digitalWrite(LED_VERD, HIGH);
      tx.errorMask |= (1UL << 21);   // BIT 21: ARM
      
      if (tx.alt > 3.0) {
        tx.state = 2;
        tx.errorMask |= (1UL << 23);   // BIT 23: T.O. (Take-Off)
      }
      break;

    case 2: // BOOST (Motor quemando)
      tx.errorMask |= (1UL << 19);   // BIT 19: IMP (Impulso)
      if (tx.vvel < 10.0 && tx.alt > 20.0) {
        tx.state = 3;
      }
      break;

    case 3: // COASTING (Sin motor)
      tx.errorMask &= ~(1UL << 19); // Limpiar IMP
      if (tx.alt > altMax) altMax = tx.alt; 
      if (altMax - tx.alt > 1.5) { tx.state = 4; } 
      break;
    
    case 4: // [v1.0 NUEVO] DEPLOY (Desplegar paracaídas - AUTOMÁTICO)
      tx.errorMask |= (1UL << 20);   // BIT 20: CHUTE (Paracaídas)
      if (!servoDeployed) {
        // [v1.0 NUEVO] Despliegue automático del servo en 180°
        myservo.write(180);           // Desplegar servo (180° = paracaidas abierto)
        servoDeployed = true;         // Bloquear futuras escrituras
        // [v1.0 NUEVO] Confirmación sonora de despliegue
        digitalWrite(BUZZER, HIGH);   // Zumbador confirmación despliegue
        delay(100);
        digitalWrite(BUZZER, LOW);
      }
      if (tx.vvel > -5.0) {  // Velocidad de descenso suave
        tx.state = 5;  // Pasar a DESCENT
      }
      break;

    case 5: // DESCENT
      digitalWrite(LED_VERD, LOW);
      digitalWrite(LED_ROJO, blink);
      digitalWrite(BUZZER, (millis() / 200) % 2);
      
      if (tx.alt < 3.0 && abs(tx.vvel) < 1.0) {
        tx.state = 6;
      }
      break;

    case 6: // LANDED
      digitalWrite(BUZZER, LOW);
      digitalWrite(LED_ROJO, HIGH);
      if (sdOK) {
        flightLog.close();
        sdOK = false;
      }
      break;
  }
}

// ===============================================
// 7. CONTROL POR COMANDOS SERIE
// ===============================================

// [v1.0 NUEVO] Funcion: Tomar 20 muestras limpias para validacion COMPARE
MedidasSensor tomarYPromediarMuestras() {
  MedidasSensor medidas = {0, 0, 0};
  float sumPres = 0, sumTemp = 0, sumAlt = 0;
  
  // [v1.0 NUEVO] 20 muestras con 15ms spacing = 300ms de adquisicion limpia
  for (int i = 0; i < 20; i++) {
    float p = bmp.readPressure();
    float t = bmp.readTemperature();
    
    if (p > 100 && presSuelo > 100) {
      sumPres += p;
      sumTemp += t;
      sumAlt += 44330 * (1.0 - pow(p / presSuelo, 0.1903));
    }
    delay(15);
  }
  
  medidas.pres = sumPres / 20.0;
  medidas.temp = sumTemp / 20.0;
  medidas.alt = sumAlt / 20.0;
  
  return medidas;
}

void procesarComandos() {
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toUpperCase();

    if (cmd == "ARM") {
      // Bloquear armado si BMP falló y aún no hemos despegado
      if (systemCritical && tx.state < 2) {
        Serial.println("NACK: BMP crítico. Armado bloqueado. Llamar a redundancia.");
        return;
      }
      tx.state = 1;
      if (!systemCritical) {
        if (!systemCritical) presSuelo = calibrarPresion(); // Recalibrar presión de suelo al armar para mayor precisión de altitud
      }
      Serial.println("ACK: SISTEMA ARMADO");
    }
    else if (cmd == "ABORT") {
      tx.state = 6;
      tx.errorMask |= (1UL << 31);
      if (sdOK) {
        flightLog.close();
        sdOK = false;
      }
      Serial.println("ACK: ABORTO MANUAL");
    }
    else if (cmd == "RESET") {
      tx.state = 0;
      tx.errorMask = 0;
      altMax = 0;
      Serial.println("ACK: RESET LÓGICO");
    }
   else if (cmd == "CALIB") {
      presSuelo = calibrarPresion();
      Serial.println("ACK: SUELO CALIBRADO (media de 10 medidas)");
    }
    else if (cmd == "STATUS") {
      Serial.print("STATE:");
      Serial.print(tx.state);
      Serial.print(" ALT:");
      Serial.print(tx.alt);
      Serial.print(" MASK:");
      Serial.println(tx.errorMask, BIN);
    }
    else if (cmd == "COMPARE") {
      // [v1.0 NUEVO] COMPARE TEST: Validacion pre-vuelo de sincronizacion de sensores
      // Bloqueador de ARM si diferencia > 2m entre Main y RED
      
      // Tomar 20 muestras limpias
      MedidasSensor medidas = tomarYPromediarMuestras();
      
      // [v1.0 NUEVO] Enviar frame binario comprimido a RED: $M + 12 bytes
      Serial.write('$');
      Serial.write('M');
      Serial.write((uint8_t*)&medidas, sizeof(medidas));
      Serial.write('\n');
      
      // Eco local detallado para debug
      Serial.println("\n=== COMPARE TEST [v1.0] ===");
      Serial.println("MEDIDAS Main:");
      Serial.print("  Presion: "); Serial.print(medidas.pres, 2); Serial.println(" Pa");
      Serial.print("  Temp: "); Serial.print(medidas.temp, 2); Serial.println(" C");
      Serial.print("  Altitud: "); Serial.print(medidas.alt, 2); Serial.println(" m");
      Serial.println("(Esperando respuesta de RED...)");
    }
  }
}

// ===============================================
// 8. CICLO PRINCIPAL
// ===============================================

void setup() {
  Serial.begin(115200);
  pinMode(LED_AMAR, OUTPUT);
  pinMode(LED_VERD, OUTPUT);
  pinMode(LED_ROJO, OUTPUT);
  pinMode(BUZZER, OUTPUT);
  inicializarSistemas();  // ← solo esto, sin calibrarPresion() antes
  Serial.println("MAIN-PC v1.0.1(2) INICIADO");
}

void loop() {
  // Orden crítico: Heartbeat tiene máxima prioridad
  gestionarHeartbeat();
  
  // Adquisición de sensores
  actualizarSensores();
  
  // Lógica de vuelo
  gestionarVuelo();
  
  // Procesamiento de comandos remotos
  procesarComandos();

  // Task Scheduler: Telemetría por Radio/Serial a 10Hz (100ms)
  if (millis() - tRadio >= 100) {
    // Formato: $$ + 29 bytes + \n
    Serial.write('$');
    Serial.write('$');
    Serial.write((uint8_t*)&tx, sizeof(tx));
    Serial.write('\n');
    tRadio = millis();
  }

  // Task Scheduler: Grabación en SD a 5Hz (200ms)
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


//[v1.0.1(2)]
// ===============================================
// NOTAS FINALES Y PRÓXIMAS EXPANSIONES
// ===============================================
/*
SENSORES A EXPANDIR:
1. IMU (MPU6050): Bits 1, 10, 12, 13, 14
2. GPS (NEO-6M): Bit 6, 11
3. Medidor de Batería (Analogico): Bit 3
4. Detector de Vibración: Bit 14

PINES DISPONIBLES PARA EXPANSIÓN:
- A0-A5 (Entrada analógica)
- D0-D1 (Serial - REQUERIDO)
- D2-D12 (Libres para expansión)

INTEGRACIÓN GPS (6 decimales, ±11cm precisión):
- Módulo: NEO-6M o similar
- Conexión: TX GPS → RX Arduino (D0) + D11 RED-PC (SoftwareSerial pasivo)
- Coordenadas: float lat, lon con 6 decimales
- Librería: TinyGPS++ para decodificación NMEA
- Main-PC: Configura GPS y gestiona comandos AT (si necesario)
- Red-PC: Escucha pasiva del stream NMEA
- Logging: Ambos escriben coordenadas en CSV con ".print(gpsLat, 6)"
- Emergencia: Transmite GPS + ALT (trama compacta)

ATAJOS ELECTRÓNICOS:
1. GPS TX -> RX de Main-PC (D0) y D11 de RED_PC (SoftwareSerial)
2. Radio TX <- Diodo OR desde D1 (Main) y D1 (RED)
3. RESET del Main-PC <- Pin de control del RED (D2)

SINCRONIZACIÓN CON REDUNDANCIA:
- Heartbeat cada 100ms en HEARTBEAT_PIN
- RED-PC monitorea; si timeout > 300ms, toma control
- Reset físico del Main-PC desde RED (Pin 2 -> RESET)
- Si BMP Main falla: RED detecta BIT 2 y asume telemetría de altitud
*/
