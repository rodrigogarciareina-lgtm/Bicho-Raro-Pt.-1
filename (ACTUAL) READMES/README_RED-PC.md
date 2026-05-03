# 🛡️ RED-PC (v1.0.1(2)) - Sistema de Redundancia y Recuperación MT1

## 📋 Descripción General

El **RED-PC (Redundancy-PC)** es la CPU de redundancia del sistema MT1. Su función principal es:

- **Monitoreo pasivo** del Main-PC mediante heartbeat (Pin 3)
- **Detección de fallo** si heartbeat desaparece >300ms
- **Reset remoto** del Main-PC mediante Kill-Switch (Pin 2)
- **Telemetría autónoma** usando barómetro propio (BMP280 #2)
- **Logging independiente** en SD propia (RED_xx.csv)
- **Transición intelligente** a modo emergencia solo si es necesario

**Filosofía:** "Silencio total hasta que falle. Entonces actúa rápido."

---

## 🔧 Hardware Independiente de RED-PC

⚠️ CRÍTICO (Nano R4): SD requiere VCC a 5V obligatoriamente.

### Pines Configurados (Arduino Nano R4)

| Pin | Función | Tipo | Notas |
|-----|---------|------|-------|
| **D0** | No usado | — | Evita conflicto con Main RX |
| **D1** | No usado | — | Evita conflicto con Main TX |
| **D2** | Kill-Switch Output | Salida | Reset del Main-PC (activo LOW) |
| **D3** | Heartbeat Monitor | Entrada | Detecta pulso de Main |
| **D4** | SD CS | Salida | SELECT chip SD independiente |
| **D8** | Buzzer (COMPARTIDO) | Salida | Control: Alarmas, confirmación |
| **D10** | BMP280 CS | Salida | Barómetro independiente |
| **D11** | GPS RX (SoftwareSerial) | Entrada | Escucha pasiva TX GPS |
| **D12** | No se usa | — | (Reservado para futuro) |
| **A0** | Batería monitor | Entrada | Divisor 1:2 (compartido con Main) |
| **A4-A5** | I2C (BMP280) | I2C | SDA/SCL barómetro independiente |

**Nota:** RED-PC NO tiene LEDs; Panel visual controlado solo por Main-PC

### Independencia de Sensores

```
RED-PC tiene SUS PROPIOS:
├─ BMP280 #2 (I2C separado)
├─ SD Card Lector #2 (SPI CS dedicado D4)
└─ Buzzer compartido (pero control de RED independiente)

RED-PC MONITOREA (lectura pasiva):
├─ Batería (A0: mismo divisor que Main, lectura dual)
├─ Heartbeat Main (D3: input, sin interferencia)
├─ GPS (D11: SoftwareSerial RX-only, prohibido TX)
└─ Serial (puede recibir telemetría de Main para análisis)
```

---

## 🔄 Máquina de Estados RED-PC (FSM Espejo)

### Estados

RED-PC mantiene su **propia máquina de estados espejo** basada exclusivamente en:
- Presión del BMP280 propio
- Velocidad vertical derivada
- Historial de altitud máxima

```
STATE 0: IDLE (Escucha)
  ├─ Condición: Heartbeat activo + alt < 10m
  ├─ Acción: Silencio total
  ├─ Transmisión: NO
  └─ Log: NO

STATE 1: ARMED (Espera)
  ├─ Condición: Main envía estado 1 (deducible de telemetría)
  ├─ Acción: Calibra presión de referencia
  ├─ Transmisión: NO
  └─ Log: NO

STATE 2: BOOST (Motor)
  ├─ Condición: alt > 10m AND aceleración > X
  ├─ Acción: BIT 19 (IMP) = HIGH
  ├─ Transmisión: NO (Main transmite)
  └─ Log: Interno (RED_xx.csv) si en emergencia

STATE 3: COASTING (Inercia)
  ├─ Condición: vvel < 10 m/s AND alt > 20m
  ├─ Acción: Monitorea altMax
  ├─ Transmisión: NO
  └─ Log: Interno

STATE 4: APOGEE (Predicción)
  ├─ Condición: Velocidad vertical ≤ 0 (detecta transición)
  ├─ Acción: BIT 20 (CHUTE) detectado
  ├─ Transmisión: NO
  └─ Log: Timestamp de apogeo
  └─ NOTA: RED NO dispara servo (seguridad)

STATE 5: DESCENT (Caída)
  ├─ Condición: alt decreciendo rápido
  ├─ Acción: Monitorea tasa de descenso
  ├─ Transmisión: 5Hz si emergencia
  └─ Log: Telemetría de emergencia

STATE 6: LANDED (Aterrizaje)
  ├─ Condición: alt < 3m Y |vvel| < 1 m/s
  ├─ Acción: Cierra archivo SD
  ├─ Transmisión: Stop (o mensajes finales)
  └─ Log: Cierra RED_xx.csv
```

### Transiciones de Estado

```
IDLE (0)
  ↓ [Main = ARMED + alt=0 detectado]
ARMED (1)
  ↓ [alt > 10m + aceleración detectada]
BOOST (2)
  ↓ [vvel < 10 AND alt > 20m]
COASTING (3)
  ↓ [altMax - alt > 1.5m]
APOGEE (4)
  ↓ [Inmediato si en COASTING]
DESCENT (5)
  ↓ [alt < 3m AND |vvel| < 1m/s]
LANDED (6)
```

---

## 🚨 Lógica de Watchdog (Monitoreo de Heartbeat)

### Algoritmo en el Loop

```cpp
void monitoreHeartbeat() {
  // Detectar FLANCO (transición HIGH→LOW o LOW→HIGH)
  static int lastHeartbeatPin = LOW;
  int currentHeartbeatPin = digitalRead(HEARTBEAT_INPUT);
  
  // Hay transición = Main está vivo
  if (currentHeartbeatPin != lastHeartbeatPin) {
    lastHeartbeatTime = millis();    // Reset timeout
    mainPCActive = true;             // Flag "vivo"
    inEmergencyMode = false;         // No hay emergencia
  }
  lastHeartbeatPin = currentHeartbeatPin;

  // Timeout check: 300ms sin transición
  if (millis() - lastHeartbeatTime > HEARTBEAT_TIMEOUT) {
    if (mainPCActive) {  // Primera detección de fallo
      mainPCActive = false;
      inEmergencyMode = true;
      
      // RESET MAIN-PC (activo LOW, 100ms)
      digitalWrite(RESET_MAIN_PIN, LOW);
      delay(100);
      digitalWrite(RESET_MAIN_PIN, HIGH);
      
      // Señal de emergencia
      tone(BUZZER, 1000, 500);  // Beep alerta
      
      // Activar BIT 0 en errorMask
      txEmerg.errorMask |= (1UL << 0);
      
      txLog.errorMask |= (1UL << 0);
    }
  }
}
```

### Estados del Pin Heartbeat

```
Normal (Main vivo):
  ─┬─ ─┬─ ─┬─ ─┬─ (toggle cada 100ms)
   50m 50m 50m

Timeout (Main muerto):
  ─────────────────  (congelado LOW o HIGH)
  300ms sin cambio
   ↓
  RED toma acción
```

### Timing Crítico

| Evento | Tiempo | Acción |
|--------|--------|--------|
| Heartbeat normal | Cada 100ms | Transición detectada |
| Heartbeat perdido | 100-300ms | RED espera confirmación |
| Timeout confirmado | 300ms | RED ejecuta RESET |
| Duración RESET | 100ms | Main congelado |
| Liberación RESET | 400ms | Main inicia reboot |
| Main bootea | 500-1000ms | Heartbeat retorna (idealmente) |

---

## 💾 Protocolo de Datos (RED)

### Tipo 1: Telemetría Emergencia (19 bytes)

```cpp
struct TelemetriaEmergencia {
  uint32_t ms;        // Timestamp
  float lat;          // GPS Latitud (futuro)
  float lon;          // GPS Longitud (futuro)
  float alt;          // Altitud (m)
  uint32_t errorMask; // Bits de error
  uint8_t state;      // Estado FSM
};
```

**Uso:** Solo transmitida si `inEmergencyMode = true`
**Frecuencia:** 5Hz (200ms)

**Formato Serial:**
```
$$<19 bytes>\n
24 24 [ms:4][lat:4][lon:4][alt:4][mask:4][state:1] 0A
```

### Tipo 2: Telemetría Completa (Logging Interno)

```cpp
struct TelemetriaCompleta {
  uint32_t ms;
  float alt;          // Altitud
  float pres;         // Presión
  float temp;         // Temperatura
  float vvel;         // Velocidad vertical
  uint32_t errorMask;
  uint8_t state;      // Estado FSM
};
```

**Uso:** Grabado localmente en RED_xx.csv
**Frecuencia:** 5Hz (200ms) durante emergencia

### Tipo 3: Medidas para COMPARE Test (12 bytes)

```cpp
struct MedidasSensor {
  float pres;         // Promedio 20 muestras
  float temp;
  float alt;
};
```

**Uso:** Main envía `$M + medidas`, RED responde con análisis detallado
**Formato respuesta (DEBUG):**
```
=== COMPARE TEST ===
PRESIÓN (Pa):
  Main: 101325.50
  Red:  101323.50
  Diff: 2.00

TEMPERATURA (°C):
  Main: 22.50
  Red:  22.48
  Diff: 0.02

ALTITUD (m):
  Main: 0.10
  Red:  0.12
  Diff: 0.02

SINCRONIZACIÓN: OK - Barómetros sincronizados
==================
```

---

## 🎯 Procedimiento de Adquisición de Sensores

### 1. Barómetro (BMP280)

**Configuración:**
```cpp
#define BMP_CS 10
Adafruit_BMP280 bmp(BMP_CS);  // SPI mode

if (!bmp.begin()) {
  txLog.errorMask |= (1UL << 2);   // BIT 2: BAR
}
```

**Lectura continua:**
```cpp
void actualizarSensoresLocales() {
  txLog.ms = millis();
  float pLeida = bmp.readPressure();
  
  if (pLeida > 100) {
    txLog.pres = pLeida;
    txLog.temp = bmp.readTemperature();
    
    // Calcular altitud usando Barometric Formula
    if (presSuelo > 100) {
      localAlt = 44330 * (1.0 - pow(txLog.pres / presSuelo, 0.1903));
    }
  }
}
```

**Calibración en tierra (setup):**
```cpp
float sumPres = 0;
for (int i = 0; i < 10; i++) {
  sumPres += bmp.readPressure();
  delay(10);
}
presSuelo = sumPres / 10.0;  // Presión de referencia
```

### 2. Velocidad Vertical (Derivada Numérica)

```cpp
// Cálculo cada 100ms
static unsigned long lastMsV = 0;
static float prevAlt = 0;
unsigned long dt = millis() - lastMsV;

if (dt >= 100) {
  txLog.vvel = (localAlt - prevAlt) / (dt / 1000.0);
  localVvel = txLog.vvel;
  prevAlt = localAlt;
  lastMsV = millis();
}
```

**Ejemplo:**
```
t=0ms:    alt = 0m,      vvel = 0 m/s
t=100ms:  alt = 1m,      vvel = (1-0) / 0.1 = 10 m/s
t=200ms:  alt = 3m,      vvel = (3-1) / 0.1 = 20 m/s
t=300ms:  alt = 6m,      vvel = (6-3) / 0.1 = 30 m/s
```

### 3. Batería (Analógico, Compartido con Main)

```cpp
float batRaw = analogRead(BATT_PIN) * (5.0 / 1023.0);
float batVoltage = batRaw * BATT_MULTIPLIER * BATT_CALIB_FACTOR;

if (batVoltage < BAT_CRITICAL) {
  txLog.errorMask |= (1UL << 3);   // BIT 3: BATT
} else {
  txLog.errorMask &= ~(1UL << 3);
}
```

### 4. GPS (Escucha Pasiva SoftwareSerial)

```cpp
SoftwareSerial gpsSerial(GPS_RX, GPS_TX);  // GPS_TX = -1 (RX-only)

void leerGPSPasivo() {
  while (gpsSerial.available()) {
    char c = gpsSerial.read();
    // PLACEHOLDER: Decodificar NMEA con TinyGPS++
  }
  // Por ahora: GPS no disponible en modo pasivo
  txEmerg.lat = 0.0;
  txEmerg.lon = 0.0;
}
```

*NOTA: Implementación completa requiere librería TinyGPS++*

---

## 📊 Tracking de Estado de Vuelo

### Algoritmo de Estimación State

```cpp
void trackearEstadoLocal() {
  switch (localState) {
    
    case 0:  // IDLE
      // Si Main muerto Y detectamos alt > 10m: asumir BOOST
      if (!mainPCActive && localAlt > 10.0) {
        localState = 2;
        txLog.errorMask |= (1UL << 21);  // ARM
        txLog.errorMask |= (1UL << 23);  // T.O.
      }
      break;
    
    case 2:  // BOOST
      txLog.errorMask |= (1UL << 19);  // IMP
      if (localVvel < 10.0 && localAlt > 20.0) {
        localState = 3;  // COASTING
      }
      break;
    
    case 3:  // COASTING
      txLog.errorMask &= ~(1UL << 19);
      if (localAlt > altMax) altMax = localAlt;
      
      // Detectar apogeo: Transición de ascenso a descenso
      if (altMax - localAlt > 1.5) {
        localState = 4;  // DEPLOY
      }
      break;
    
    case 4:  // DEPLOY
      txLog.errorMask |= (1UL << 20);  // CHUTE
      txLog.errorMask |= (1UL << 16);  // APOGEE
      localState = 5;  // DESCENT
      break;
    
    case 5:  // DESCENT
      if (localAlt < 3.0 && abs(localVvel) < 1.0) {
        localState = 6;  // LANDED
      }
      break;
    
    case 6:  // LANDED
      // Cerrar logging
      if (sdOK && inEmergencyMode) {
        flightLogRED.close();
        sdOK = false;
      }
      break;
  }
  
  txLog.state = localState;
}
```

### Condiciones de Transición

| De → A | Condición | Bits Afectados |
|--------|-----------|----------------|
| 0 → 2 | !mainPCActive AND alt > 10m | 21, 23 |
| 2 → 3 | vvel < 10 AND alt > 20 | 19 limpia |
| 3 → 4 | altMax - alt > 1.5 | 20, 16 |
| 4 → 5 | Inmediato | — |
| 5 → 6 | alt < 3 AND \|vvel\| < 1 | Cierra SD |

---

## 💾 Logging a SD

### Estructura de Archivo RED_xx.csv

```csv
ms,alt,vvel,mask,state
0,0.00,0.00,0,0
100,0.05,0.05,0,0
200,0.12,0.08,0,0
[... datos normales, RED silencio ...]
[... Main falla en t=50000ms ...]
50100,245.50,5.20,1,3
50200,250.80,5.30,1,3
50300,256.20,5.40,1,3
[... RED toma telemetría de emergencia ...]
50400,261.50,5.50,1,3
[... hasta aterrizaje ...]
65000,0.10,0.05,1,6
```

**Condiciones de escritura:**
- Normal: RED en silencio, archivo vacío o mínimo
- Emergencia: RED escribe a 5Hz (200ms) mientras `inEmergencyMode = true`

### Algoritmo de Archivo Dinámico

```cpp
void inicializarSistemas() {
  // Buscar siguiente archivo disponible
  for (int i = 0; i < 100; i++) {
    sprintf(nombreArchivoRED, "RED_%02d.csv", i);
    if (!SD.exists(nombreArchivoRED)) {
      flightLogRED = SD.open(nombreArchivoRED, FILE_WRITE);
      if (flightLogRED) {
        flightLogRED.println("ms,alt,vvel,mask,state");
        sdOK = true;
      }
      break;
    }
  }
}

void logToSD() {
  if (sdOK) {
    flightLogRED.print(txLog.ms);
    flightLogRED.print(",");
    flightLogRED.print(txLog.alt);
    flightLogRED.print(",");
    flightLogRED.print(txLog.vvel);
    flightLogRED.print(",");
    flightLogRED.print(txLog.errorMask);
    flightLogRED.print(",");
    flightLogRED.println(txLog.state);
    flightLogRED.flush();
  }
}
```

---

## 🔀 Análisis de Trama COMPARE

### Procedimiento (Manual desde Estación)

```
ESTACIÓN envía a Main-PC: "COMPARE"
    ↓
Main-PC:
  1. Toma 20 muestras limpias de BMP (300ms total)
  2. Calcula promedios: pres, temp, alt
  3. Envía trama binaria: $M + 12 bytes
    ↓
RED-PC:
  1. Recibe trama $M
  2. Extrae medidas de Main
  3. Toma 20 PROPIAS muestras limpias (paralelo)
  4. Calcula promedios RED
  5. Compara diferencias:
       ΔAlt = |Main_Alt - RED_Alt|
       Si ΔAlt ≤ 2.0m → OK
       Si ΔAlt > 2.0m → FALLO (activa BIT 2)
  6. Transmite respuesta detallada por Serial
    ↓
ESTACIÓN verifica:
  - Barómetros sincronizados: ARM permitido ✓
  - Diferencia > 2m: Abortar lanzamiento ✗
```

### Formato de Respuesta RED

```
=== COMPARE TEST ===
PRESIÓN (Pa):
  Main: 101325.50
  Red:  101323.25
  Diff: 2.25

TEMPERATURA (°C):
  Main: 22.50
  Red:  22.45
  Diff: 0.05

ALTITUD (m):
  Main: 0.12
  Red:  0.10
  Diff: 0.02

SINCRONIZACIÓN: OK - Barómetros sincronizados
==================
```

**Si falla:**
```
=== COMPARE TEST ===
PRESIÓN (Pa):
  Main: 101325.50
  Red:  100925.50
  Diff: 400.00

TEMPERATURA (°C):
  Main: 22.50
  Red:  22.45
  Diff: 0.05

ALTITUD (m):
  Main: 0.12
  Red:  5.15
  Diff: 5.03

SINCRONIZACIÓN: FALLO - Diferencia > 2m
==================

[RED TOCA BUZZER 2000Hz X 500ms]
[RED ACTIVA Bit 2 - ERROR BAR]
```

---

## 🎯 Flujo de Control del Loop Principal

### Prioridades y Timing

```cpp
void loop() {
  // MÁXIMA PRIORIDAD: Watchdog (cada iteración)
  monitoreHeartbeat();       // ← Si timeout aquí: TODO lo demás está en peligro
  
  // SEGUNDA: Análisis de telemetría Main
  analizarEstadoMain();      // ← Detecta BMP fallido de Main
  
  // TERCERA: Sensores locales
  actualizarSensoresLocales();
  
  // CUARTA: Tracking de estado
  trackearEstadoLocal();
  
  // QUINTA: GPS pasivo
  leerGPSPasivo();
  
  // SEXTA: Condicionales de transmisión
  
  // MODO EMERGENCIA (inEmergencyMode = true)
  if (inEmergencyMode) {
    if (millis() - tRadio >= 200) {  // 5Hz
      transmitirEmergencia();
      tRadio = millis();
    }
  } else {
    // MODO NORMAL (Main vivo)
    if (millis() - tSD >= 200) {    // 5Hz
      logToSD();
      tSD = millis();
    }
  }
}
```

### Timing Absoluto

```
t=0ms:     monitoreHeartbeat()
t=1ms:     analizarEstadoMain()
t=2ms:     actualizarSensoresLocales()
t=3ms:     trackearEstadoLocal()
t=4ms:     leerGPSPasivo()
t=5ms:     Condicionales (radio/SD)
t=6-10ms:  Buffer, iteración siguiente

Loop repetido cada ~10-15ms (100kHz nominal)
Jitter: ±5ms típico
```

---

## 🚨 Detección de Fallo del BMP de Main

### Algoritmo

```cpp
void analizarEstadoMain() {
  // Red parsea telemetría de Main-PC
  // Formato: $$ + 29 bytes + \n
  
  while (Serial.available()) {
    // ... buffer management ...
    
    if (tipoTrama == '$' && bufIdx == 30) {
      uint32_t mainErrorMask = *(uint32_t*)(&buffer[20]);
      
      // Detectar BIT 2 (BAR - BMP fallido)
      if (mainErrorMask & (1UL << 2)) {
        mainBMPFailed = true;
        
        if (mainPCActive && !inEmergencyMode) {
          inEmergencyMode = true;  // Main BMP falló
          Serial.println("RED: DETECTADO BMP FALLIDO EN MAIN.");
          tone(BUZZER, 1500, 300);  // Beep de alerta
        }
      }
    }
  }
}
```

**Situación:** Main mantiene heartbeat, pero BMP falla
- Red detecta BIT 2 en Main
- Red entra en emergencia **sin resetear Main**
- Red transmite telemetría de su BMP a 5Hz
- Main puede intentar recuperación local o continuar ciego

---

## 🔊 Alertas de Sonido (Buzzer)

| Evento | Tono | Duración | Patrón |
|--------|------|----------|--------|
| Heartbeat Timeout | 1000 Hz | 500ms | Una vez |
| BMP Fall Detección | 1500 Hz | 300ms | Una vez |
| Test Sincronización OK | 800 Hz | 200ms | Una vez |
| Test Sincronización FALLO | 2000 Hz | 500ms | Una vez |
| Emergencia activa | — | — | Silencio |

**Configuración:**
```cpp
tone(BUZZER, frequency, duration);
// frequency: Hz (1000-2000 típico)
// duration: ms
```

---

## 📂 Estructura Interna de Código

### Archivo: RED_1_0_0.ino

```
┌─ SECCIÓN 0: Includes ────────────────────┐
│ Arduino.h, Wire.h, SPI.h,                │
│ Adafruit_BMP280.h, SD.h, SoftwareSerial  │
└────────────────────────────────────────────┘

┌─ SECCIÓN 1: Configuración de Pines ──────┐
│ #define BMP_CS, SD_CS, BUZZER, etc       │
└────────────────────────────────────────────┘

┌─ SECCIÓN 2: Estructuras de Datos ────────┐
│ TelemetriaEmergencia (19 bytes)           │
│ TelemetriaCompleta (30 bytes)             │
│ MedidasSensor (12 bytes)                  │
└────────────────────────────────────────────┘

┌─ SECCIÓN 3: Variables Globales ──────────┐
│ Constantes de batería, BMP, timeouts     │
│ Flags: mainPCActive, inEmergencyMode     │
│ Contadores: tRadio, tSD, tHeartbeatCheck │
└────────────────────────────────────────────┘

┌─ SECCIÓN 4: Inicialización ──────────────┐
│ void inicializarSistemas()                │
│ ├─ Setup de pines (I/O, DDR)            │
│ ├─ Inicio BMP280                          │
│ ├─ Inicio SD Card                         │
│ ├─ Calibración presión de suelo          │
│ └─ Inicialización GPS (SoftwareSerial)   │
└────────────────────────────────────────────┘

┌─ SECCIÓN 5: Watchdog ────────────────────┐
│ void monitoreHeartbeat()                  │
│ ├─ Detecta flanco (transición)            │
│ ├─ Timeout check (300ms)                 │
│ ├─ Reset del Main si timeout             │
│ └─ Activación de emergencia               │
└────────────────────────────────────────────┘

┌─ SECCIÓN 6: Adquisición Sensores ────────┐
│ void actualizarSensoresLocales()          │
│ ├─ Lectura BMP280                         │
│ ├─ Cálculo altitud                        │
│ ├─ Derivada velocidad vertical            │
│ └─ Check batería                          │
└────────────────────────────────────────────┘

┌─ SECCIÓN 7: Tracking de Estado ──────────┐
│ void trackearEstadoLocal()                │
│ ├─ FSM 0-6 espejo                        │
│ ├─ Transiciones de estado                 │
│ └─ Actualización de errorMask             │
└────────────────────────────────────────────┘

┌─ SECCIÓN 8: GPS Pasivo ──────────────────┐
│ void leerGPSPasivo()                      │
│ └─ Escucha SoftwareSerial (RX-only)      │
└────────────────────────────────────────────┘

┌─ SECCIÓN 9: Funciones Auxiliares ────────┐
│ MedidasSensor tomarYPromediarMuestras()   │
│ └─ 20 muestras limpias (300ms)           │
└────────────────────────────────────────────┘

┌─ SECCIÓN 10: Análisis de Main ───────────┐
│ void analizarEstadoMain()                 │
│ ├─ Parsea telemetría Main ($$ frame)     │
│ ├─ Detecta BMP fallido (BIT 2)            │
│ ├─ Analiza trama COMPARE ($M frame)      │
│ └─ Valida sincronización de barómetros   │
└────────────────────────────────────────────┘

┌─ SECCIÓN 11: Logging a SD ───────────────┐
│ void logToSD()                            │
│ └─ Escribe RED_xx.csv (solo emergencia)  │
└────────────────────────────────────────────┘

┌─ SECCIÓN 12: Transmisión Emergencia ─────┐
│ void transmitirEmergencia()               │
│ └─ Envía $$ + telemetría lite (5Hz)      │
└────────────────────────────────────────────┘

┌─ SECCIÓN 13: Main Loop ──────────────────┐
│ void setup()                              │
│ void loop()                               │
│ └─ Orquestación de tareas                 │
└────────────────────────────────────────────┘
```

---

## 🧪 Casos de Prueba

### Test 1: Funcionamiento Normal

```
Procedimiento:
  1. Carga firmware RED-PC en Arduino #2
  2. Conecta Main-PC (Arduino #1)
  3. Abre Serial Monitor RED a 115200 baud
  
Esperado:
  - Output: "REDUNDANCY-PC v1.0 INICIADO (MODO ESCUCHA)"
  - RED detecta heartbeat cada 100ms
  - RED no transmite (silencio)
  - RED_00.csv se crea pero está vacío
  
✓ PASS
```

### Test 2: Detección de Heartbeat Perdido

```
Procedimiento:
  1. Main-PC y RED-PC operando normalmente
  2. Desconecta Pin 3 de Main (simula fallo)
  
Esperado:
  - Inmediatamente (300ms): RED detecta timeout
  - RED ejecuta RESET_MAIN_PIN = LOW durante 100ms
  - RED.println("ALERT: MAIN-PC HEARTBEAT LOST!")
  - tone(BUZZER, 1000, 500) → Beep de alerta
  - Bit 0 (MAIN-PC) = HIGH en errorMask
  - RED inicia transmisión a 5Hz
  
✓ PASS
```

### Test 3: COMPARE Test (Sincronización)

```
Procedimiento:
  1. Setup pre-vuelo
  2. Serial → Main-PC: "COMPARE"
  
Esperado:
  - Main toma 20 muestras
  - Envía $M + 12 bytes
  - RED recibe y toma PROPIAS 20 muestras
  - RED compara: ΔAlt ≤ 2m → OK
  - RED responde con análisis detallado
  - Si OK: Buzzer 800Hz 200ms
  - Si FALLO: Buzzer 2000Hz 500ms + BIT 2 activado
  
✓ PASS (si sincronización OK)
✗ FAIL (si ΔAlt > 2m)
```

### Test 4: Recuperación de Main

```
Procedimiento:
  1. Simula fallo: RESET_MAIN_PIN = LOW
  2. Main se reinicia
  3. Main retoma heartbeat después de 500ms
  
Esperado:
  - RED detecta nueva transición en D3
  - lastHeartbeatTime se actualiza
  - mainPCActive = true
  - inEmergencyMode = false
  - RED vuelve a silencio pasivo
  - Transmisión se detiene
  - Logging se detiene
  
✓ PASS
```

### Test 5: Detección de BMP Fallido en Main

```
Procedimiento:
  1. Main-PC: Simula fallo BMP (desconecta sensor #1)
  2. Main mantiene heartbeat pero BIT 2 = HIGH
  
Esperado:
  - RED detecta BIT 2 en telemetría Main
  - RED entra en emergencia (NO reseteará Main)
  - RED transmite a 5Hz con su BMP
  - RED.println("RED: DETECTADO BMP FALLIDO EN MAIN.")
  - tone(BUZZER, 1500, 300)
  
✓ PASS
```

---

## 🔮 Roadmap de Mejoras

### v1.0
- [ ] Detección automática de BMP fallido en ambas CPUs
- [ ] Redundancia de verificación (3+ lecturas BMP antes de transición)
- [ ] Modo de conservación de energía si emergencia prolongada

### v1.2
- [ ] Comunicación bidireccional Main ↔ RED (handshake)
- [ ] Detección de fallo de batería baja con acción automática
- [ ] Servo backup (RED puede disparar si Main se corrompe)

### v2.0
- [ ] IMU redundante para detección de anomalías estructurales
- [ ] Lógica predictiva de apogeo (modelos de aerodinámica)
- [ ] Sistema de eventos sincronizados (timestamp absoluto)

---

## 🛠️ Debugging

### Comandos Útiles en Serial Monitor Red

```
No hay entrada de comandos en RED-PC (esclava pasiva)
Solo salida de debug/telemetría

Para forzar estados usar Script externo Python:
  1. Enviar tramas binarias sobre Serial
  2. Inyectar errores
  3. Monitorear respuestas
```

### Puntos de Breakpoint Útiles

1. En `monitoreHeartbeat()`: Verifica flanco detectado
2. En `actualizarSensoresLocales()`: Valida lecturas BMP
3. En `analizarEstadoMain()`: Parseo de trama Main
4. En `trackearEstadoLocal()`: Transiciones FSM

---

## 📚 Anatomía de una Emergencia (Paso a Paso)

```
ESCENARIO: Main-PC se reinicia bruscamente en COASTING

t=10.0s:   Main-PC operativo, alt=2500m, vvel=5 m/s
           Heartbeat toggle: ─┬─ ─┬─ ─┬─

t=10.3s:   Main-PC: Error de software/hardware
           Congelamiento inmediato
           Heartbeat: ─ (congelado)

t=10.4s:   RED-PC: ¿Transición? NO
           lastHeartbeatTime = 10.3s
           Timeout acumulado: 100ms

t=10.5s:   RED-PC: ¿Transición? NO
           Timeout acumulado: 200ms
           Espera confirmación

t=10.6s:   RED-PC: ¿Transición? NO
           Timeout acumulado: 300ms ← UMBRAL ALCANZADO
           mainPCActive = false
           inEmergencyMode = true
           
           ACCIÓN INMEDIATA:
           digitalWrite(RESET_MAIN_PIN, LOW)  // 100ms
           tone(BUZZER, 1000, 500)
           BIT 0 = HIGH
           Serial.println("ALERT: MAIN-PC HEARTBEAT LOST!")

t=10.7s:   digitalWrite(RESET_MAIN_PIN, HIGH)  // Libera reset
           Main-PC inicia reboot secuencia
           RED-PC comienza transmisión 5Hz
           logToSD() activado

t=10.8s:   Main-PC: setup() ejecutando
           RED-PC: Transmite GPS + ALT + errorMask
           Monitorea estado esclavo

t=11.0s:   Main-PC: Boot completado
           Heartbeat retorna
           RED detecta nueva transición en D3

t=11.1s:   RED-PC:
           mainPCActive = true
           inEmergencyMode = false
           Vuelve a silencio pasivo
           logToSD() se detiene
           
           Archivos generados:
           V00.csv: 0-10.6s (datos Main)
           RED_00.csv: 10.6s-11.1s (datos Red)

RESULTADO: Telemetría completa, recuperación exitosa ✓
```

---

## 📞 Referencia de Funciones

```cpp
// CORE
void setup()                          // Boot sequence
void loop()                           // Task scheduler
void inicializarSistemas()            // Hardware init

// WATCHDOG
void monitoreHeartbeat()              // Heartbeat detection + timeout

// SENSORES
void actualizarSensoresLocales()      // BMP + Batería + Vvel
MedidasSensor tomarYPromediarMuestras() // 20 muestras limpias

// CONTROL
void trackearEstadoLocal()            // FSM espejo
void analizarEstadoMain()             // Parse telemetría Main
void leerGPSPasivo()                  // GPS RX-only

// I/O
void logToSD()                        // Escribe RED_xx.csv
void transmitirEmergencia()           // Envía telemetría lite

// UTILIDADES
tone(BUZZER, freq, ms)               // Alertas acústicas
digitalWrite(pin, state)              // Control digital
digitalRead(pin)                      // Lectura digital
analogRead(A0)                        // Lectura ADC
```

---

## 📝 Notas Importantes

1. **RED es esclavo:** No toma decisiones sin confirmación de fallo
2. **Servo prohibido:** RED jamás instancia ni controla servo
3. **GPS pasivo:** RED solo escucha, no envía
4. **Timing crítico:** 300ms timeout es intocable
5. **GND común:** Imprescindible para sincronización
6. **Batería:** Compartida con Main, monitoreo dual

---

- **Proyecto:** Bicho-Raro Pt.1 (MT1 Aviónica Dual-Redundante)
- **Autor:** MT1 Redundancy Team (Rodrigo García Reina)
- **Lenguaje:** Arduino C++
- **Versión:** 1.0.0 
- **Fecha:** 22 Mar 2026
