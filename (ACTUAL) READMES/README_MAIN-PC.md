# 🚀 MAIN-PC (v1.0.0 (base)) - Firmware Principal del Cohete MT1

## 📋 Descripción General

El **Main-PC** es la CPU principal del sistema de aviónica dual-redundante MT1. Su función es:

- **Gestionar el vuelo completo** mediante máquina de estados (6 fases)
- **Adquirir telemetría** en tiempo real (sensores independientes)
- **Controlar actuadores críticos** (Servo de paracaídas, LEDs, Zumbador)
- **Generar heartbeat** cada 100ms para que el Redundancy-PC sepa que está vivo
- **Registrar datos** en SD independiente (Vxx.csv)
- **Comunicar** con la estación base vía radio

---

## 🔧 Hardware y Pines

### Configuración de Pines (Arduino Nano R4)

| Pin | Función | Tipo | Notas |
|-----|---------|------|-------|
| **D0** | RX Serial | Entrada | Comunicación (115200 baud) |
| **D1** | TX Serial + Radio | Salida | Compartido con RED vía OR diódica |
| **D2** | RESET (Kill-Switch) | Entrada | Desde RED-PC; si LOW = reset forzado |
| **D3** | Heartbeat Output | Salida | Toggle HIGH/LOW cada 100ms |
| **D5** | LED Verde   | Salida | Grabando datos, nominal (apagado en vuelo)|
| **D6** | LED Amarillo | Salida | Armado, Sats online
| **D7** | LED Rojo | Salida | DESCENT: blink; LANDED: fijo |
| **D8** | Buzzer (COMPARTIDO) | Salida | Sonido: despliegue, alarmas |
| **D9** | Servo Paracaídas | Salida | PWM: 0° (cerrado) → 180° (abierto) |
| **D10** | BMP280 CS | Salida | Selección chip del barómetro (SPI) |
| **D11-D12** | GPS RX/TX | Entrada | **D11 compartido**: RED también escucha |
| **A0** | Batería ADC | Entrada | Divisor 1:2; rango ADC 0-5V = 0-10V |
| **A4-A5** | I2C (BMP280) | I2C | SDA/SCL para comunicación con sensor |

### Divisor de Tensión (Batería - Pin A0)

```
Batería (7.4-8.4V)
    │
    R1 (10kΩ)
    │
    ├─── A0 (máx 5V) ← Lectura ADC
    │
    R2 (10kΩ)
    │
   GND
```

**Cálculo:**
- ADC lee: `batRaw = analogRead(A0) * (5.0 / 1023.0)` → rango 0-5V
- Convertir a voltaje real: `batVoltage = batRaw * 2.0 * 1.048` → factor 1.048 es calibración empírica

---

## 🏗️ Arquitectura de Sensores

### 1. **Barómetro BMP280 (SPI)**

```cpp
#define BMP_CS 10
Adafruit_BMP280 bmp(BMP_CS);

// Inicialización
if (!bmp.begin()) {
    tx.errorMask |= (1UL << 2);  // BIT 2: BAR (error crítico)
}

// Lectura
float pres = bmp.readPressure();   // Pa
float temp = bmp.readTemperature(); // °C
```

**Calibración en tierra (setup):**
- Media de 10 medidas: `presSuelo = suma/10`
- Cálculo de altitud: `alt = 44330 * (1 - (P/P₀)^0.1903)` metros

**Velocidad vertical:** Derivada cada 100ms
```cpp
vvel = (alt_actual - alt_anterior) / (dt_ms / 1000.0)  // m/s
```

### 2. **Medidor de Batería (Analógico)**

```cpp
float batRaw = analogRead(BATT_PIN) * (5.0 / 1023.0);
tx.bat = batRaw * BATT_MULTIPLIER * BATT_CALIB_FACTOR;

const float BAT_CRITICAL = 6.8V;  // Activa BIT 3 si < 6.8V
```

**Lógica de bloqueo (IMPORTANTE):**
- Si `tx.bat < 6.8V` y estado < 2 (pre-despegue): **ARM BLOQUEADO** ❌
- Si `tx.bat < 6.8V` y estado ≥ 2 (en vuelo): **WARNING** pero continúa ⚠️

### 3. **GPS (SoftwareSerial - Pasivo)**

**Estado actual:** Código comentado, preparado para expansión

```cpp
// Conexión: TX_GPS → RX_Main (D0) + D11_RED (SoftwareSerial pasivo)
// Main-PC: Configura módulo NEO-6M a 10Hz, 9600 baud
// RED-PC: Solo escucha, prohibido enviar

// float gpsLat, gpsLon;  // 6 decimales (±11cm precisión)
// bool gpsValid;
```

---

## 🔄 Máquina de Estados (FSM)

### Flujo de Estados

```
  IDLE (0)
    ↓ [Comando ARM válido]
  ARMED (1)
    ↓ [alt > 3m → Bit 23: T.O.]
  BOOST/IMP (2) [Motor encendido]
    ↓ [vvel < 10 m/s AND alt > 20m]
  COASTING (3)
    ↓ [Condición apogeo: está en COASTING]
  DEPLOY→DESCENT (4) [Servo disparado]
    ↓ [alt < 3m AND |vvel| < 1 m/s]
  LANDED (6)
```

### Detalles por Estado

| Estado | LED | Buzzer | Servo | Acciones | Transición |
|--------|-----|--------|-------|----------|-----------|
| **0: IDLE** | Amarillo parpadea | Bajo | 0° | Espera ARM | Por comando `ARM` |
| **1: ARMED** | Verde fijo | Bajo | 0° | Calibra alt=0 | alt > 3m |
| **2: BOOST** | Verde + Amarillo | Bajo | 0° | BIT 19 IMP | vvel < 10 m/s |
| **3: COAST** | Verde | Bajo | 0° | Track altMax | Apogeo |
| **4: DEPLOY** | Rojo + Verde | Confirmación 100ms | **180°** | BIT 20 CHUTE | vvel > -5 m/s |
| **5: DESCENT** | Rojo parpadea | Toggle | 180° | Emergencia | alt < 3m |
| **6: LANDED** | Rojo fijo | Parado | 180° | Cierra SD | — |

**CRÍTICO - Servo:**
- Se dispara **una sola vez** en DEPLOY (flag `servoDeployed` previene múltiples disparos)
- Escribe 180° al PWM del servo → abre paracaídas
- Confirmación acústica: BUZZER HIGH 100ms

---

## 📡 Protocolo de Telemetría

### Estructura del Paquete (29 bytes)

```cpp
struct Telemetria {
  uint32_t ms;        // Tiempo (ms)
  float alt;          // Altitud relativa (m)
  float pres;         // Presión (Pa)
  float temp;         // Temperatura (°C)
  float bat;          // Batería (V)
  float vvel;         // Velocidad vertical (m/s)
  uint32_t errorMask; // Bits de estado
  uint8_t state;      // Estado FSM (0-6)
};
```

### Formato Serial

```
[Iteración cada 100ms]
$$<29 bytes>\n

Ejemplo hexadecimal:
24 24 [ms:4][alt:4][pres:4][temp:4][bat:4][vvel:4][mask:4][state:1] 0A
```

### errorMask (Bits de Estado)

**FILA 1 - Hardware:**
- Bit 0: `MAIN-PC` (no usado en Main)
- Bit 2: `BAR` = Barómetro fallido
- Bit 3: `BATT` = Batería crítica (< 6.8V)
- Bit 5: `SD-LOG` = Fallo tarjeta SD
- Bit 6: `GPS` (reservado, GPS en D0)
- Bit 7: `RF-LINK` (reservado)

**FILA 2 - Dinámicos:**
- Bit 19: `IMP` = Motor en impulso (BOOST)
- Bit 20: `CHUTE` = Paracaídas desplegado
- Bit 21: `ARM` = Sistema armado
- Bit 23: `T.O.` = Take-Off confirmado (alt > 3m)

**FILA 3 - Misión:**
- Bit 17: `TEMP` = Temperatura fuera de rango (-40 a +85°C)
- Bit 31: `ABORT` = Aborto manual ejecutado

---

## 🎮 Control por Comandos Serial

### Comandos Soportados

```
ARM
  → Activa ARMED (1)
  → Bloquea si batería < 6.8V
  → Respuesta: "ACK: SISTEMA ARMADO"

ABORT
  → Fuerza LANDED (6) inmediato
  → Bit 31 = indicador de aborto
  → Respuesta: "ACK: ABORTO MANUAL"

RESET
  → Limpia estado (state=0, errorMask=0)
  → No desaktualiza el servo
  → Respuesta: "ACK: RESET LÓGICO"

CALIB
  → Recalibra presión de suelo (media de 10 medidas)
  → Útil si cambias altitud
  → Respuesta: "ACK: SUELO CALIBRADO"

STATUS
  → Retorna estado actual
  → Formato: "STATE:X ALT:Y MASK:Z"

COMPARE
  → Test de sincronización con RED-PC
  → Main toma 20 muestras limpias (300ms total)
  → Envía trama binaria: $M + 12 bytes
  → Espera respuesta detallada de RED
  → Bloqueador: Si diferencia > 2m, se activa BIT 2
```

### Ejemplo de Comunicación COMPARE

**Main-PC envía:**
```
$M <float:pres><float:temp><float:alt> \n
```

**RED-PC responde:**
```
=== COMPARE TEST === (EJEMPLO)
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

---

## 💾 Registro en SD

### Archivo: `Vxx.csv`

```csv
ms,alt,pres,temp,bat,state
0,0.00,101325.50,22.50,7.40,0
200,0.05,101324.80,22.51,7.40,0
400,0.12,101323.90,22.52,7.39,1
```

Con la documentación de columnas debajo:
```
ms        → Timestamp (ms)
alt       → Altitud relativa (m)
pres      → Presión absoluta (Pa)
temp      → Temperatura (°C)
bat       → Tensión batería (V)
state     → Estado FSM (0=IDLE, 1=ARMED, 2=BOOST, 3=COAST, 4=DEPLOY, 5=DESCENT, 6=LANDED)


**Frecuencia:** 5Hz (cada 200ms)

**Ciclo de vida:**
- Crea archivo dinámico: V00.csv, V01.csv... (si no existe)
- Abre en `FILE_WRITE` mode
- Flusha cada línea: `flightLog.flush()`
- Cierra en LANDED (estado 6)

---

## ⚡ Cron de Tareas (Task Scheduler)

### Ejecución en loop()

```cpp
void loop() {
  // T0: MÁXIMA PRIORIDAD (cada iteración)
  gestionarHeartbeat();       // Toggle cada 100ms
  
  // T1: SENSORES (cada iteración)
  actualizarSensores();       // BMP + Batería
  
  // T2: LÓGICA (cada iteración)
  gestionarVuelo();           // FSM
  
  // T3: CONTROL (cada iteración)
  procesarComandos();         // Serial RX

  // T4: RADIO - 10Hz (cada 100ms)
  if (millis() - tRadio >= 100) {
    Enviar trama $$
    tRadio = millis();
  }

  // T5: SD-LOG - 5Hz (cada 200ms)
  if (millis() - tSD >= 200) {
    logToSD();
    tSD = millis();
  }
}
```

**Jitter máximo:** ±10ms (depende de proceso serial)

---

## 🚨 Manejo de Errores y Estados Críticos

### Critical Flag: `systemCritical`

**Se activa si:**
- Barómetro BMP280 falla en setup
- Bit 2 (BAR) está activo

**Consecuencias:**
```cpp
if (systemCritical) {
    actualizarSensores() retorna sin hacer nada
    alt = 0, pres = 0, temp = 0, vvel = 0
    Main "está ciego" de altitud
    → RED-PC toma el relevo con su propio BMP
}
```

### Bloqueos de Armado

1. **Batería crítica:** `tx.bat < 6.8V` → ARM rechazado
2. **BMP fallido + Pre-despegue:** `systemCritical && state < 2` → ARM rechazado
3. **After take-off:** Continúa aunque BMP falle (RED transmite)

---

## 🔌 Interfaz con RED-PC

### Heartbeat Monitoring (RED observa)

**Main-PC:**
```cpp
// Cada 100ms en HEARTBEAT_PIN (D3)
heartbeatState = !heartbeatState;
digitalWrite(HEARTBEAT_PIN, heartbeatState ? HIGH : LOW);
```

**RED-PC (3 líneas después):**
```cpp
// Si no hay transición en 300ms = fallo
if (millis() - lastHeartbeatTime > 300) {
    // Activar Kill-Switch (Pin 2 → LOW)
    digitalWrite(RESET_MAIN_PIN, LOW);
    delay(100);
    digitalWrite(RESET_MAIN_PIN, HIGH);
    // Main-PC se reseteará
}
```

### Protocolo Bidireccional Serial

```
[Main → RED] 
$$<telemetría 29 bytes>\n        (cada 100ms)
$M<medidas comprimidas 12 bytes>\n (solo en COMPARE)

[RED → Main]
$$<telemetría emergencia>\n        (solo si fallo)
Mensajes de debug (Serial.println)
```

---

## 🛠️ Expansiones Futuras (v1.2+)

### IMU (MPU6050) - I2C Alt

- Bits 1, 10, 12, 13, 14
- Acelerómetro: Detección de motor
- Giroscopio: Estabilidad

### GPS Completo - D11 + Librería TinyGPS++

```cpp
// Tomar 6 decimales (±11cm)
// tx.lat, tx.lon
// Agregar a trama telemetría
```

### Sensor de Vibración - ADC adicional

- Bit 14: `VIB`
- Detecta anomalías de estructura

---

## 📊 Debugging y Monitoreo

### Serial Monitor (115200 baud)

```
MAIN-PC v1.0.0 (base) INICIADO
ACK: SISTEMA ARMADO
STATE:1 ALT:0.0 MASK:2097152

[RED responde al COMPARE]
=== COMPARE TEST [v1.0] ===
MEDIDAS Main:
  Presion: 101325.50 Pa
  ...
```

### Herramientas Recomendadas

- **Arduino IDE:** Monitor Serial a 115200 baud
- **Python:** Script para parsear CSV y graficar trayectoria
- **Node-RED:** Dashboard en tiempo real (futura integración)

---

## 📝 Notas Importantes

1. **Heartbeat = Lifeline:** Si falla, RED lo reseteará en 300ms
2. **Servo una sola vez:** El objeto Servo no se puede "detener" una vez disparado a 180°
3. **Latencia BMP:** ~5ms por lectura, acumula en dt
4. **Conflicto Serial:** Main y RED usan mismo bus; main primero (maestro)
5. **GPS pasivo RED:** No interfiere con Main, solo escucha TX
6. **SD requiere 5V en VCC:** En el Arduino Nano R4, el módulo SD
   no funciona con VCC a 3.3V. Conectar obligatoriamente a 5V.
   Los pines de datos (MOSI, MISO, SCK, CS) van a 3.3V lógico sin problema.

---

## 📦 Dependencias

```
Arduino.h
Wire.h (I2C)
SPI.h
Adafruit_BMP280.h (https://github.com/adafruit/Adafruit_BMP280_Library)
SD.h
Servo.h
```

---

- **Proyecto:** Bicho-Raro Pt.1 (MT1 Aviónica Dual-Redundante)
- **Autor:** MT1 Flight Computer Team (Rodrigo García Reina)
- **Lenguaje:** Arduino C++
- **Versión:** 1.0.0 
- **Fecha:** 20 Mar 2026