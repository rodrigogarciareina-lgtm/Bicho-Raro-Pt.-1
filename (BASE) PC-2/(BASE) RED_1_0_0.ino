/*
 * (20-03-26) VERSIÓN 1.0.0 - PRIMERA IMPLEMENTACIÓN COMPLETA
 * FIRMWARE REDUNDANCY-PC [RED v1.0.0 (base)]
 * Sistema de Avionica Dual-Redundante MT1
 * 
 * FUNCIÓN PRINCIPAL:
 * - CPU de redundancia (Backup/Watchdog)
 * - Monitorea heartbeat del Main-PC cada 100ms en PIN 3
 * - Si no hay pulso en 300ms: RESETA el Main-PC (PIN 2 -> RESET)
 * - TOMA CONTROL: Radio (transmisión única) + Servo (BLOQUEADO)
 * - Adquisición independiente con su propio BMP280
 * - Logging a SD propia (RED_xx.csv)
 * - GPS en modo "Escucha Pasiva" (SoftwareSerial RX-only)
 * 
 * ARQUITECTURA:
 * - Espera pasiva durante vuelo normal
 * - watchdog() detecta fallo de Main cada ciclo
 * - Si Main falla: entra en modo emergencia
 * - Transmisión reducida: GPS + ALT + errorMask (ligero y rápido)
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_BMP280.h>
#include <SD.h>
#include <SoftwareSerial.h>

// ===============================================
// 1. CONFIGURACIÓN DE PINES (HARDWARE)
// ===============================================
#define BMP_CS 10              // Barómetro (SPI) - Independiente
#define SD_CS 4                // Tarjeta SD (SPI) - Independiente
#define BUZZER 8               // Zumbador (COMPARTIDO con Main-PC)
#define BATT_PIN A0            // Entrada analógica: Batería (divisor 1:2, rango 5V=10.2V)

#define HEARTBEAT_INPUT 3      // ENTRADA: Monitorea heartbeat del Main-PC
#define RESET_MAIN_PIN 2       // SALIDA: Reset del Main-PC (activo bajo)

// GPS SoftwareSerial (PASIVO: sólo lectura desde Main-PC)
// Redé sólo escucha el TX del módulo GPS, no transmite
#define GPS_RX 11              // RX: Cable de TX del GPS (IMPORTANTE)
#define GPS_TX -1              // TX deshabilitado (-1 = no existe)
SoftwareSerial gpsSerial(GPS_RX, GPS_TX);  // RX-only mode

// ===============================================
// 2. ESTRUCTURA DE TELEMETRÍA LIVIANA (Emergencia)
// ===============================================
struct __attribute__((packed)) TelemetriaEmergencia {
  uint32_t ms;        // Tiempo (ms)
  float lat;          // Latitud GPS (grados, 6 decimales ±11cm)
  float lon;          // Longitud GPS (grados, 6 decimales ±11cm)
  float alt;          // Altitud (m)
  uint32_t errorMask; // Bits de error
  uint8_t state;      // Estado de vuelo estimado
} txEmerg;

// Estructura completa para logging
struct __attribute__((packed)) TelemetriaCompleta {
  uint32_t ms;
  float alt;
  float pres;
  float temp;
  float vvel;
  uint32_t errorMask;
  uint8_t state;
  // COORDENADAS GPS (COMENTADAS - Descomentar con GPS):
  // float lat;  // (6 decimales)
  // float lon;  // (6 decimales)
} txLog;

// ===============================================
// 3. VARIABLES DE CONTROL
// ===============================================
// Constantes de batería
const float BATT_MULTIPLIER = 2.0;      // Divisor de tensión 1:2 → multiplica por 2
const float BATT_CALIB_FACTOR = 1.048;   // Factor de calibración batería (ajustable)
const float BAT_CRITICAL = 6.8;         // Umbral crítico: BIT 3 (BATT) si < 6.8V

Adafruit_BMP280 bmp(BMP_CS);
File flightLogRED;
char nombreArchivoRED[16];
float presSuelo = 0, altMax = 0;
unsigned long tRadio = 0, tSD = 0, tHeartbeatCheck = 0;
bool sdOK = false;

// Watchdog
unsigned long lastHeartbeatTime = 0;
bool mainPCActive = true;
bool inEmergencyMode = false;
bool mainBMPFailed = false;  // Detecta si Main perdió su sensor
const unsigned long HEARTBEAT_TIMEOUT = 300;  // 300ms timeout

// Estado autónomo
uint8_t localState = 0;  // Estado estimado local (0-6)
float localAlt = 0, localVvel = 0, localTemp = 0;
float altura0 = 0;      // Altura de referencia en tierra (calibrada en setup)

// GPS pasivo
float gpsLat = 0.0, gpsLon = 0.0;
bool gpsValid = false;

// Estructura para medidas de sensores (COMPARE test)
struct __attribute__((packed)) MedidasSensor {
  float pres;     // Presión promedio (Pa)
  float temp;     // Temperatura promedio (°C)
  float alt;      // Altitud promedio (m)
};
// 4. INICIALIZACIÓN
// ===============================================

void inicializarSistemas() {
  // Limpiar estructuras de errores
  txLog.errorMask = 0;
  txEmerg.errorMask = 0;
  
  // Configurar pins de entrada/salida
  pinMode(HEARTBEAT_INPUT, INPUT);
  pinMode(RESET_MAIN_PIN, OUTPUT);
  digitalWrite(RESET_MAIN_PIN, HIGH);  // Alto = No reseteado (lógica normal)
  
  // NO configurar LEDs: RED no tiene panel visual propio
  // (Opcional: LED baliza potente en puerto I/O disponible para modo emergencia)
  
  pinMode(BUZZER, OUTPUT);  // Zumbador COMPARTIDO
  digitalWrite(BUZZER, LOW);

  // Inicialización del BMP280
  if (!bmp.begin()) {
    txLog.errorMask |= (1UL << 2);   // BIT 2: BAR (Barómetro error en RED)
    txEmerg.errorMask |= (1UL << 2); // También en estructura de emergencia
  }

  // Inicialización de SD
  if (!SD.begin(SD_CS)) {
    txEmerg.errorMask |= (1UL << 5);   // BIT 5: SD error
  } else {
    // Crear archivo dinámico RED_xx.csv
    for (int i = 0; i < 100; i++) {
      sprintf(nombreArchivoRED, "RED_%02d.csv", i);
      if (!SD.exists(nombreArchivoRED)) {
        flightLogRED = SD.open(nombreArchivoRED, FILE_WRITE);
        if (flightLogRED) {
          // Header con placeholders para GPS (descomentar cuando implemente coordenadas)
          flightLogRED.println("ms,alt,vvel,mask,state"); //comentar cuando se agreguen coordenadas
          // flightLogRED.println("ms,alt,vvel,mask,state,lat,lon");  // Con GPS (6 decimales)
          sdOK = true;
        } else {
          txEmerg.errorMask |= (1UL << 5);
        }
        break;
      }
    }
  }

  // Inicialización GPS (SoftwareSerial RX-only, 9600 baud)
  gpsSerial.begin(9600);

  // Calibración: Presión de suelo
  float sumPres = 0;
  for (int i = 0; i < 10; i++) {
    sumPres += bmp.readPressure(); 
    delay(10);
  }
  presSuelo = sumPres / 10.0;

  // Calcular altura de referencia en tierra
  localAlt = 44330 * (1.0 - pow(presSuelo / presSuelo, 0.1903));  // = 0
  altura0 = localAlt;  // Referencia fija en tierra

  // Inicializar timestamp del heartbeat
  lastHeartbeatTime = millis();
}

// ===============================================
// 5. MONITOREO DE HEARTBEAT (Watchdog)
// ===============================================

void monitoreHeartbeat() {
  // Detectar flanco del heartbeat (transición LOW->HIGH o HIGH->LOW)
  static int lastHeartbeatPin = LOW;
  int currentHeartbeatPin = digitalRead(HEARTBEAT_INPUT);
  
  // Si hay cambio (flanco), resetear timeout
  if (currentHeartbeatPin != lastHeartbeatPin) {
    lastHeartbeatTime = millis();
    mainPCActive = true;
    // LED removido (Main-PC controla LEDs)
    inEmergencyMode = false;
  }
  lastHeartbeatPin = currentHeartbeatPin;

  // Chequeo de timeout
  if (millis() - lastHeartbeatTime > HEARTBEAT_TIMEOUT) {
    if (mainPCActive) {
      // Primera detección de fallo
      mainPCActive = false;
      inEmergencyMode = true;
      
      // RESETEAR Main-PC (Activo bajo)
      digitalWrite(RESET_MAIN_PIN, LOW);
      delay(100);  // Mantener bajo 100ms
      digitalWrite(RESET_MAIN_PIN, HIGH);  // Liberar
      
      // Señalizar emergencia: BUZZER (compartido)
      tone(BUZZER, 1000, 500);  // Beep 1000Hz por 500ms
      
      txEmerg.errorMask |= (1UL << 0);  // BIT 0: MAIN-PC (Main-PC error detectado por RED)
      
      Serial.println("ALERT: MAIN-PC HEARTBEAT LOST! TAKING OVER");
    }
  }
}

// ===============================================
// 6. ADQUISICIÓN DE SENSORES AUTÓNOMA
// ===============================================

void actualizarSensoresLocales() {
  txLog.ms = millis();
  float pLeida = bmp.readPressure();
  
  if (pLeida > 100) {
    txLog.pres = pLeida;
    txLog.temp = bmp.readTemperature();
    localTemp = txLog.temp;
    
    if (presSuelo > 100) {
      localAlt = 44330 * (1.0 - pow(txLog.pres / presSuelo, 0.1903));
      txLog.alt = localAlt;
    }
  }

  // Velocidad vertical (derivada cada 100ms)
  static unsigned long lastMsV = 0;
  static float prevAlt = 0;
  unsigned long dt = millis() - lastMsV;
  if (dt >= 100) {
    txLog.vvel = (localAlt - prevAlt) / (dt / 1000.0);
    localVvel = txLog.vvel;
    prevAlt = localAlt;
    lastMsV = millis();
  }

  // Check: BATT (BIT 3) - Voltaje de batería
  // Divisor 1:2 físico: ADC lee max 5V (= 10V batería real)
  float batRaw = analogRead(BATT_PIN) * (5.0 / 1023.0);  // Convertir a voltios
  float batVoltage = batRaw * BATT_MULTIPLIER * BATT_CALIB_FACTOR;  // Aplicar factor
  if (batVoltage < BAT_CRITICAL) {
    txLog.errorMask |= (1UL << 3);   // BIT 3: BATT (batería crítica)
    txEmerg.errorMask |= (1UL << 3); // También en emergencia
  } else {
    txLog.errorMask &= ~(1UL << 3);    // Limpiar BIT 3
    txEmerg.errorMask &= ~(1UL << 3);
  }

  // Chequeos de temperatura (BIT 17)
  if (localTemp < -40 || localTemp > 85) {
    txLog.errorMask |= (1UL << 17);
  } else {
    txLog.errorMask &= ~(1UL << 17);
  }
}

// ===============================================
// 7. TRACKING AUTÓNOMO DE ESTADO DE VUELO
// ===============================================

void trackearEstadoLocal() {
  // RED-PC estima el estado de vuelo independientemente
  // Esto es crítico si Main falla durante el ascenso
  
  switch (localState) {
    case 0: // IDLE
      // Si Main está muerto y detectamos altura > 10m: tomar control
      if (!mainPCActive && localAlt > 10.0) {
        localState = 2;  // Asumir BOOST
        txLog.errorMask |= (1UL << 21);  // ARM
        txLog.errorMask |= (1UL << 23);  // T.O.
      }
      break;

    case 1: // ARMED (no se usa en RED normalmente)
      break;

    case 2: // BOOST
      txLog.errorMask |= (1UL << 19);  // IMP (Impulso)
      if (localVvel < 10.0 && localAlt > 20.0) {
        localState = 3;  // COASTING
      }
      break;

    case 3: // COASTING
      txLog.errorMask &= ~(1UL << 19); // Limpiar IMP
      if (localAlt > altMax) altMax = localAlt;
      
      if (altMax - localAlt > 1.5) {
        localState = 4;  // DEPLOY
      }
      break;

    case 4: // DEPLOY
      txLog.errorMask |= (1UL << 20);  // APOG (Detectar apogeo)
      txLog.errorMask |= (1UL << 16);  // CHUTE (Paracaídas) 
      localState = 5;  // DESCENT 
      break;

    case 5: // DESCENT
      if (localAlt < 3.0 && abs(localVvel) < 1.0) {
        localState = 6;  // LANDED 
      }
      break;

    case 6: // LANDED 
      // Cerrar logging en emergencia si es que estaba abierto
      if (sdOK && inEmergencyMode) {
        flightLogRED.close();
        sdOK = false;
      }
      break;
  }

  txLog.state = localState;
}

// ===============================================
// 8. GPS PASIVO (SoftwareSerial RX-only)
// ===============================================

void leerGPSPasivo() {
  // Escucha simple del stream NMEA del GPS
  // NO configura ni inicializa el GPS (Main-PC lo hace)
  // Solo extrae datos si están disponibles
  
  while (gpsSerial.available()) {
    char c = gpsSerial.read();
    // Aquí podrías decodificar NMEA si necesitas
    // Por ahora: solo escuchar para detectar si hay datos
  }
  
  // PLACEHOLDER para decodificación NMEA completa (6 decimales):
  // #include <TinyGPS++.h>
  // TinyGPSPlus gps;
  // if (gps.encode(c)) {
  //   if (gps.location.isValid()) {
  //     gpsLat = gps.location.lat();  // Precisión automática
  //     gpsLon = gps.location.lng();  // Precisión automática
  //     gpsValid = true;
  //   }
  // }
  
  // Por ahora, GPS siempre "no disponible" en modo pasivo
  txEmerg.lat = 0.0;
  txEmerg.lon = 0.0;
}

// ===============================================
// 9. FUNCIÓN AUXILIAR: Toma 20 muestras limpias (Presión, Temp, Alt)
// ===============================================
MedidasSensor tomarYPromediarMuestras() {
  MedidasSensor medidas = {0, 0, 0};
  float sumPres = 0, sumTemp = 0, sumAlt = 0;
  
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

// ===============================================
// 9. DETECTOR DE ESTADO DE MAIN-PC (Escucha Serial)
// ===============================================

void analizarEstadoMain() {
  // Recibe dos tipos de tramas:
  // 1. Telemetría normal: $$ | 29 bytes | \n
  // 2. COMPARE test: $C | altPromMain(4) | \n
  
  static uint8_t buffer[32];
  static uint8_t bufIdx = 0;
  static bool buscandoTrama = false;
  static char tipoTrama = 0;  // Tipo de trama esperada
  
  while (Serial.available()) {
    uint8_t byte = Serial.read();
    
    // Buscar inicio de trama: $ + tipo  
    if (!buscandoTrama) {
      if (byte == '$') {
        buscandoTrama = true;
        bufIdx = 0;
      }
      continue;
    }
    
    // Primer byte después de $ = tipo de trama
    if (bufIdx == 0) {
      tipoTrama = byte;
      bufIdx++;
      continue;
    }
    
    // Acumular bytes hasta \n
    if (byte == '\n') {
      // Procesar trama según tipo
      if (tipoTrama == '$' && bufIdx == 30) {
        // TELEMETRÍA NORMAL: $$ | 29 bytes | \n
        uint32_t mainErrorMask = *(uint32_t*)(&buffer[20]);
        uint8_t mainState = buffer[25];
        
        // Detectar ARM de Main: recapturar altura0 si Main se arma de nuevo
        if (mainState == 1) {  // ARMED
          altura0 = localAlt;
        }
        
        // Detectar BIT 2 (BAR - BMP fallido) en Main-PC
        if (mainErrorMask & (1UL << 2)) {
          mainBMPFailed = true;
          if (mainPCActive && !inEmergencyMode) {
            inEmergencyMode = true;
            Serial.println("RED: DETECTADO BMP FALLIDO EN MAIN.");
            // LED removido para esta CPU (Main-PC controla panel visual)
            tone(BUZZER, 1500, 300);  // Beep de alerta
          }
        } else {
          mainBMPFailed = false;
        }
      }
      else if (tipoTrama == 'M' && bufIdx == 13) {
        // MEDIDAS MAIN: $M | pres(4) | temp(4) | alt(4) | \n
        MedidasSensor medMain;
        medMain.pres = *(float*)(&buffer[0]);
        medMain.temp = *(float*)(&buffer[4]);
        medMain.alt = *(float*)(&buffer[8]);
        
        // RED toma 20 muestras limpias
        MedidasSensor medRed = tomarYPromediarMuestras();
        
        // Calcular diferencias
        float diffPres = abs(medMain.pres - medRed.pres);
        float diffTemp = abs(medMain.temp - medRed.temp);
        float diffAlt = abs(medMain.alt - medRed.alt);
        bool sincOK = (diffAlt <= 2.0);  // Sincronización OK si diferencia <= 2m
        
        // Salida serial detallada
        Serial.println("\n=== COMPARE TEST ===");
        Serial.println("PRESIÓN (Pa):");
        Serial.print("  Main: "); Serial.println(medMain.pres, 2);
        Serial.print("  Red:  "); Serial.println(medRed.pres, 2);
        Serial.print("  Diff: "); Serial.println(diffPres, 2);
        
        Serial.println("TEMPERATURA (°C):");
        Serial.print("  Main: "); Serial.println(medMain.temp, 2);
        Serial.print("  Red:  "); Serial.println(medRed.temp, 2);
        Serial.print("  Diff: "); Serial.println(diffTemp, 2);
        
        Serial.println("ALTITUD (m):");
        Serial.print("  Main: "); Serial.println(medMain.alt, 2);
        Serial.print("  Red:  "); Serial.println(medRed.alt, 2);
        Serial.print("  Diff: "); Serial.println(diffAlt, 2);
        
        Serial.print("SINCRONIZACIÓN: ");
        if (sincOK) {
          Serial.println("OK - Barómetros sincronizados");
          tone(BUZZER, 800, 200);  // Beep corto de confirmación
        } else {
          Serial.println("FALLO - Diferencia > 2m");
          txLog.errorMask |= (1UL << 2);
          txEmerg.errorMask |= (1UL << 2);
          tone(BUZZER, 2000, 500);  // Beep más fuerte de alerta
        }
        Serial.println("==================\n");
        
        // Log a SD
        if (sdOK) {
          flightLogRED.println("=== COMPARE TEST ===");
          flightLogRED.print("Main_Pres:"); flightLogRED.print(medMain.pres, 2);
          flightLogRED.print(" Red_Pres:"); flightLogRED.print(medRed.pres, 2);
          flightLogRED.print(" Diff:"); flightLogRED.println(diffPres, 2);
          
          flightLogRED.print("Main_Temp:"); flightLogRED.print(medMain.temp, 2);
          flightLogRED.print(" Red_Temp:"); flightLogRED.print(medRed.temp, 2);
          flightLogRED.print(" Diff:"); flightLogRED.println(diffTemp, 2);
          
          flightLogRED.print("Main_Alt:"); flightLogRED.print(medMain.alt, 2);
          flightLogRED.print(" Red_Alt:"); flightLogRED.print(medRed.alt, 2);
          flightLogRED.print(" Diff:"); flightLogRED.println(diffAlt, 2);
          
          flightLogRED.print("Status:"); flightLogRED.println(sincOK ? "OK" : "FALLO");
          flightLogRED.println("===================");
          flightLogRED.flush();
        }
      }
      
      buscandoTrama = false;
      bufIdx = 0;
      tipoTrama = 0;
      continue;
    }
    
    // Acumular datos
    if (bufIdx < 31) {
      buffer[bufIdx - 1] = byte;
      bufIdx++;
    }
  }
}

void logToSD() {
  if (sdOK) {
    flightLogRED.print(txLog.ms);         flightLogRED.print(",");
    flightLogRED.print(txLog.alt);        flightLogRED.print(",");
    flightLogRED.print(txLog.vvel);       flightLogRED.print(",");
    flightLogRED.print(txLog.errorMask);  flightLogRED.print(",");
    flightLogRED.println(txLog.state);
    // COORDENADAS GPS (COMENTADAS - Descomentar con GPS):
    // flightLogRED.print(",");
    // flightLogRED.print(gpsLat, 6);   // 6 decimales (±11cm precisión)
    // flightLogRED.print(",");
    // flightLogRED.println(gpsLon, 6); // 6 decimales
    flightLogRED.flush();
  }
}

// ===============================================
// 10. TRANSMISIÓN DE EMERGENCIA
// ===============================================

void transmitirEmergencia() {
  // En modo emergencia: transmitir solo GPS + ALT + errorMask (ligero)
  if (inEmergencyMode) {
    txEmerg.ms = millis();
    txEmerg.alt = localAlt;
    txEmerg.state = localState;
    txEmerg.errorMask = txLog.errorMask;

    Serial.write('$');
    Serial.write('$');
    Serial.write((uint8_t*)&txEmerg, sizeof(txEmerg));
    Serial.write('\n');
  }
}

// ===============================================
// 11. CICLO PRINCIPAL
// ===============================================

void setup() {
  Serial.begin(115200);
  
  inicializarSistemas();
  
  Serial.println("REDUNDANCY-PC v1.0 INICIADO (MODO ESCUCHA)");
}

void loop() {
  // Máxima prioridad: Monitoreo del heartbeat
  monitoreHeartbeat();
  
  // Segunda prioridad: Analizar estado de Main (detectar BMP fallido)
  analizarEstadoMain();
  
  // Adquisición de sensores locales
  actualizarSensoresLocales();
  
  // Tracking de estado de vuelo local
  trackearEstadoLocal();
  
  // Lectura pasiva de GPS
  leerGPSPasivo();

  // MODO EMERGENCIA (si Main heartbeat perdido O si Main BMP falló): Transmisión cada 200ms (5Hz)
  if (inEmergencyMode) {
    if (millis() - tRadio >= 200) {
      transmitirEmergencia();
      tRadio = millis();
    }
  } else {
    // MODO NORMAL: Solo logging local cada 200ms (sin transmisión)
    if (millis() - tSD >= 200) {
      logToSD();
      tSD = millis();
    }
  }
}

// ===============================================
// NOTAS Y PRÓXIMAS EXPANSIONES
// ===============================================
/*
FLUJOGRAMA DE CONTROL:
1. Loop inicia: monitoreHeartbeat()
2. Si hay pulso -> mainPCActive = true
3. Si timeout > 300ms -> Resetear Main (pin D2 -> LOW)
4. Entrar modo emergencia: inEmergencyMode = true
5. Transmitir GPS + ALT cada 200ms
6. Logging continuo a RED_xx.csv

PROTECCIONES:
- Servo: Bloqueado (no se compila control)
- Radio: Only TX desde RED, no colisión (díodos)
- Reset: Activado una sola vez por fallo
- Recuperación: Si Main reinicia bien, RED vuelve a escucha

INTEGRACIÓN GPS (6 decimales, ±11cm precisión):
- Main-PC: Configura GPS vía Serial/SoftwareSerial (TX → RX Arduino)
- Red-PC: Escucha pasiva (RX del GPS → SoftwareSerial D11)
- Coordenadas: float lat, lon (6 decimales)
- Librería recomendada: TinyGPS++ para decodificación NMEA
- Transmisión: En emergencia, envía GPS + ALT (trama ligera)
- Logging: Ambos escriben lat,lon en CSV con 6 decimales

EJEMPLO TRAMA EMERGENCIA CON GPS (19 bytes):
$$ | ms(4) | lat(4) | lon(4) | alt(4) | errorMask(4) | state(1) | \n
Ej: 40.416667, -3.703333 (Madrid)

EXPANSIONES FUTURAS:
- Decodificación NMEA completa (TinyGPS++)
- IMU en RED para cross-validation (Bits 1, 10, 12)
- Redundancia de barómetro (comparación altitudes)
- Log de eventos de cambio de estado
- Protocolo handshake entre Main y RED
- Predicción de punto de impacto (usando GPS + alt)

HARDWARE REQUERIDO:
- 1 Arduino Nano Redundancy (este código)
- 1 Arduino Nano Main (1_0_3.ino)
- 2x BMP280 independientes
- 2x SD Reader independientes
- 1x GPS (compartido, TX -> D0 + D11)
- 1x Radio (TX díodos OR desde D1 ambos)
- 1x Servo (solo Main controla)
- Cableado GND común obligatorio
*/
