# 🚀 MT1 - SISTEMA DE AVIÓNICA DUAL-REDUNDANTE (Proyecto Bicho-Raro Pt.1)

## 📋 Descripción del Sistema

**MT1** es un sistema de aviónica completo para cohetes de sondeo de altitud media, basado en dos microcontroladores independientes que coordinan operación mediante hardware pasivo isolado:

- **PC-1 (Main-PC):** CPU maestro, gestiona vuelo, controla actuadores
- **PC-2 (RED-PC):** CPU esclava en redundancia, toma mando si PC-1 falla

**Objetivos:**
- Máxima confiabilidad mediante redundancia de sensores
- Operación autónoma sin intervención externa
- Registro completo de telemetría (dual SD-log)
- Recuperación automática en caso de fallo

---

## 🏗️ Arquitectura del Sistema

### Diagrama de Bloques

```
┌─────────────────────────────────────────────────────────────┐
│                    COHETE MT1                               │
├─────────────────────────────────────────────────────────────┤
│                                                             │
│  ┌──────────────┐                    ┌──────────────┐       │
│  │  MAIN-PC     │                    │  RED-PC      │       │
│  │  (PC-1)      │                    │  (PC-2)      │       │
│  │              │                    │              │       │
│  │ BMP280 #1    │                    │ BMP280 #2    │       │
│  │ SD Reader #1 │                    │ SD Reader #2 │       │
│  │ (Vxx.csv)    │                    │ (RED_xx.csv) │       │
│  │              │                    │              │       │
│  └──────────────┘                    └──────────────┘       │
│         │                                    │              │
│         │ Heartbeat (D3 → D3)                │              │
│         ├────────────────────────────────────│              │
│         │                                    │              │
│         │ Kill-Switch                        │              │
│         │ (D2_RED → RESET_Main)              │              │
│         ├────────────────────────────────────│              │
│         │                                    │              │
│         └────────────────────────────────────┘              │
│                      │                                      │
│         ┌────────────┼────────────┐                         │
│         │            │            │                         │
│    ┌─────────┐  ┌─────────┐  ┌─────────┐                    │ 
│    │  GPS    │  │  RADIO  │  │  SERVO  │                    │ 
│    │ (UART)  │  │(OR díods)  │(PWM-D9) │                    │
│    └─────────┘  └─────────┘  └─────────┘                    │
│         ↑           ↑            ↑                          │
│      Escucha     TX solo      Control                       │
│       solo       Main/RED     solo Main                     │
└─────────────────────────────────────────────────────────────┘
```

---

## 🔌 Esquema de Conexiones Físicas

### 1. Heartbeat (Monitoreo de Vida)

```
MAIN-PC (D3)
    │
    └─────────────[Resistencia:10kΩ]─────────┬───── GND
                                             │
                                        RED-PC (D3)
                                      (INPUT mode)
```

**Lógica:**
- Main-PC: Output, toggle HIGH/LOW cada 100ms (50% duty)
- RED-PC: Input, detecta transiciones (flancos)
- Timeout: Si RED no ve transición en 300ms → fallo detectado

**Estados del Pin:**
```
Operación Normal:    ─┬─ ─┬─ ─┬─ ─┬─ (toggle 100ms)
                      50ms
Fallo (timeout):     LOW (congelado)
```

### 2. Kill-Switch (Reset Remoto)

```
MAIN-PC
    └──── Pin RESET (hardware, reset automático)
           ↑
           │
        100Ω * [Capacitor 100nF]
           │
    RED-PC (D2)
    (OUTPUT mode, open-drain simulado)

*En realidad es un pull-up interno del MCU
```

**Protocolo:**
```
Normal:     RED-PC D2 = INPUT (alta impedancia)
            Main RESET = HIGH (oscilador funcionando)

Fallo:      RED-PC D2 = OUTPUT LOW (100ms)
            Main RESET = LOW (congelado)
            → Main-PC se resetea al liberar D2

Recovery:   RED-PC D2 = HIGH (INPUT nuevamente)
            Main-PC inicia setup()
```

### 3. GPS Compartido (Conexión en Y)

```
NEO-6M GPS Module
    │
    ├─── TX (9600 baud, NMEA)
         │
         ├─────────[Resistencia 1kΩ]────┬──── MAIN-PC (D0 RX)
         │                              │
         └──────────────────────────────┼──── RED-PC (D11 RX SoftwareSerial)
                                        │
                                      GND (retorno)
```

**Características:**
- GPS emite NMEA cada 100ms (10Hz output rate en Main)
- Ambas CPUs reciben el mismo stream
- Main-PC: Maestro, configura módulo, puede enviar comandos AT si necesario
- RED-PC: Esclava pasiva, solo escucha TX → ningún TX desde RED

**Tramas NMEA típicas:**
```
$GPRMC,123519,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n
$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*42\r\n
```

### 4. Radio TX (Puerta OR con Diodos)

```
MAIN-PC (D1 TX)
    │
    ├──[Diodo 1N4148 + R:1kΩ]──┬──[R pull-up 10kΩ]──── RADIO TX Input
    │                          │
RED-PC (D1 TX)                 ├──── GND
    │                          │
    └──[Diodo 1N4148 + R:1kΩ]──┘
```

**Lógica OR:**
- Si Main envía HIGH: diodo Main conduce, entrada RADIO = HIGH
- Si RED envía HIGH: diodo RED conduce, entrada RADIO = HIGH
- Si ambos LOW: pull-up mantiene RADIO = HIGH (reposo)
- **Conflicto impedido:** Diodos + resistencias evitan backfeed

**Reglas de uso:**
- Normal: Main transmite, RED silencio
- Emergencia: Si RED detecta fallo → toma relevo, Main ya está reseteado

### 5. Servo Paracaídas

```
MAIN-PC (D9 PWM)
    │
    ├─── Signal (0-180° control)
    │
    ├─── GND (retorno)
    │
    └─── VCC 5V (potencia)

RED-PC (¡NO CONECTADO!)
    (Servo solo controlado por Main en operación normal)
    (Si Main falla: Servo se deja en último estado conocido = 0°)
```

**Control:**
```cpp
myservo.attach(SERVO_PIN);  // Main inicializa
myservo.write(0);           // Reposo (paracaídas cerrado)
myservo.write(180);         // Despliegue (paracaídas abierto)
```

**Seguridad:** RED no instancia Servo(); evita interferencias

### 6. Barómetro BMP280 (I2C SPI)

```
┌─────────── BMP280 #1 (Main-PC) ───────────┐
│                                           │
│  VCC (3.3V) ← Main-PC 3.3V                │
│  GND                                      │
│  SCL ← Main-PC A5 (I2C)                   │
│  SDA ← Main-PC A4 (I2C)                   │
│  CSB = VCC (I2C mode)                     │
│                                            │
└────────────────────────────────────────────┘

┌─────────── BMP280 #2 (RED-PC) ───────────┐
│                                          │
│  VCC (3.3V) ← RED-PC 3.3V                │
│  GND                                     │
│  SCL ← RED-PC A5 (I2C)                   │
│  SDA ← RED-PC A4 (I2C)                   │
│  CSB = VCC (I2C mode)                    │
│                                          │
└──────────────────────────────────────────┘

Conexión de GND (CRÍTICA):
┌────────────────────┐
│  GND COMÚN         │
├────────────────────┤
│ Main-PC GND ├──┐   │
│ RED-PC GND  ├──┼──┬┤ Muy importante: GND unificado
│ GPS GND     ├──┴─┐│ para sincronización de medidas
│ RADIO GND   ├────┤│
│ Batería GND ├────┤│
└─────────────┴────┴┘
```

**Independencia:**
- Cada CPU tiene su BMP280 con CS dedicado (CS#1 vs CS#2)
- Direcciones I2C son iguales (0x76), pero en buses separados
- SPI o I2C: ambos confiogurados de forma independiente

### 7. Tarjeta SD (SPI)

```
┌─────────── SD Card #1 (Main-PC) ───────┐
│                                        │
│  VCC ← 5V  ⚠️ OBLIGATORIO 5V en R4    │
│  GND                                   │
│  CS ← Main-PC D4 (Chip Select)         │
│  MOSI ← Main-PC D11 (SPI)              │
│  MISO → Main-PC D12 (SPI)              │
│  CLK ← Main-PC D13 (SPI)               │
│                                        │
└────────────────────────────────────────┘

┌─────────── SD Card #2 (RED-PC) ───────┐
│                                       │
│  VCC ← 5V  ⚠️ OBLIGATORIO 5V en R4   │
│  GND                                  │
│  CS ← RED-PC D4 (Chip Select)         │
│  MOSI ← RED-PC D11 (SPI)              │
│  MISO → RED-PC D12 (SPI)              │
│  CLK ← RED-PC D13 (SPI)               │
│                                       │
└───────────────────────────────────────┘

Nota: Bus SPI compartido (D11-D13), pero CS aislados
      → Sin conflicto, cada MCU elige su SD con su CS

⚠️ CRÍTICO (Arduino Nano R4): El módulo SD requiere VCC a 5V
   obligatoriamente. Con 3.3V el módulo no inicializa aunque
   los pines de datos funcionen a 3.3V lógico sin problema.
   Este bug costó 9 horas de debugging (22/03/2026).
```

### 8. Medidor de Batería (Divisor Analógico)

```
Batería (+12V nominal)
    │
    R____|1 (10kΩ)
    │
    ├──[A0 ADC Main-PC]
    │
    R____|2 (10kΩ)
    │
   GND

Conversión:
  ADC_raw = analogRead(A0)           [0-1023]
  V_ADC = ADC_raw * (5.0 / 1023)     [0-5V]
  V_bat = V_ADC * 2.0 * 1.048        [0-10.48V real]
  
  Umbral crítico: 6.8V → Bloquea ARM si < 6.8V
```

---

## 📊 Especificaciones Eléctricas

| Parámetro | Valor | Notas |
|-----------|-------|-------|
| **Tensión Nominal** | 12V | Batería LiPo 3S típica |
| **Rango Input** | 8-14V | Reguladores 3.3V/5V incluidos |
| **Corriente Main-PC** | ~150mA | Normal flight ops |
| **Corriente RED-PC** | ~100mA | Sensores únicamente |
| **Corriente Servo** | 500mA pico | Solo durante despliegue |
| **Corriente Radio TX** | 200mA | Depende de potencia |
| **Consumo Buzzer** | 50mA | Continuos o pulsos >1s son dañinos |
| **Regulador 3.3V** | AMS1117 | Protegido en ambas CPUs |
| **Regulador 5V** | 7805 o similar | Para sensores SPI/I2C |

**Protecciones incluidas:**
- Diodos Schottky en entrada (protección inversa)
- Capacitores de decoupling en todas las líneas VCC
- Resistencias series en líneas críticas (GPS, RESET)

---

## 💾 Protocolo de Datos

### Trama Telemetría Principal (29 bytes)

```
START: $$  (2 bytes)
┌─────────────────────────────────────────────────────────┐
│ PAYLOAD (27 bytes):                                     │
│                                                         │
│ ms (uint32_t)    : Timestamp (bytes 0-3)                │
│ alt (float)      : Altitud relativa (bytes 4-7)         │
│ pres (float)     : Presión Pa (bytes 8-11)              │
│ temp (float)     : Temperatura °C (bytes 12-15)         │
│ bat (float)      : Batería V (bytes 16-19)              │
│ vvel (float)     : Vel vert m/s (bytes 20-23)           │
│ errorMask (u32)  : Bits de estado (bytes 24-27)         │
│ state (uint8_t)  : Estado FSM (byte 28)                 │
└─────────────────────────────────────────────────────────┘
STOP: \n (1 byte)

TOTAL: 2 + 27 + 1 = 30 bytes por trama
```

### Trama Medidas Sensor (COMPARE, 14 bytes)

```
START: $M (2 bytes)
┌─────────────────────────────────────────────────┐
│ PAYLOAD (12 bytes):                             │
│                                                 │
│ pres (float)  : Presión Pa (bytes 0-3)          │
│ temp (float)  : Temperatura °C (bytes 4-7)      │
│ alt (float)   : Altitud m (bytes 8-11)          │
└─────────────────────────────────────────────────┘
STOP: \n (1 byte)

TOTAL: 2 + 12 + 1 = 15 bytes
```

### Frecuencias

| Tipo | Origen | Destino | Frecuencia | Notas |
|------|--------|---------|-----------|-------|
| Telemetría | Main | Estación | 10Hz (100ms) | Si OK |
| Telemetría | RED | Estación | 5Hz (200ms) | Solo si fallo Main |
| Heartbeat | Main → RED | RED-PC | Cada 100ms | Toggle |
| COMPARE | Main | RED | Manual | Before launch |
| COMPARE resp | RED | Main | Manual | Validación |

---

## 🎯 Flujo de Misión

### Fase 1: Prepreparación (En Campo, Pre-Load)

```
[Usuario en tierra]
    │
    ├─ Conecta batería 12V
    │  └─ Main-PC: Boot → IDLE (LED ambar parpadea)
    │  └─ RED-PC: Boot → IDLE (pasivo, sin LEDs)
    │
    ├─ Verifica Heartbeat (RED detecta toggle)
    │  └─ Si OK: RED entra en "escucha activa"
    │
    ├─ Comando COMPARE desde estación
    │  ├─ Main toma 20 muestras limpias (BMP)
    │  ├─ RED toma 20 muestras limpias (BMP)
    │  └─ Compara: Si ΔAlt ≤ 2m → OK, Si > 2m → BIT 2 alerta
    │
    ├─ Verifica Batería
    │  └─ Si < 6.8V: ARM rechazado ❌
    │
    └─ COMANDO ARM desde estación
       └─ Main → ARMED (LED verde fijo)
          └─ Calibra alt=0 (presión en tierra)
```

### Fase 2: Cartucho Insertado (Ignición Proxima)

```
[Cohete en rampa, carga activa]
    │
    ├─ Main: Estado ARMED
    │  └─ Monitorea alt continuamente (< 3m aún)
    │
    ├─ RED: Escucha heartbeat + telemetría Main
    │  └─ Monitorea BMP propio (calibración de respaldo)
    │
    └─ Señal de Ignición (externa, botón manual)
       └─ [Motor encendido, cohete despega]
```

### Fase 3: Ascenso (Motor + Inercia)

```
t=0: Ignición
     └─ alt > 3m → BOOST (estado 2, LED verde + amarillo)
        └─ BIT 23 (T.O.) activado
        └─ BIT 19 (IMP) = Motor encendido

t=500ms: Motor quemado, inercia
         └─ vvel < 10 m/s AND alt > 20m
            └─ COASTING (estado 3)
            └─ Monitorea altMax continuamente

t=2500ms: Apogeo (velocidad → vertical ≤ 0)
          └─ DEPLOY (estado 4) → Servo 180°
          └─ Paracaídas abierto
          └─ Confirmación acústica: BUZZER 100ms
          └─ BIT 20 (CHUTE) activado

t=5000ms: Descenso controlado
          └─ DESCENT (estado 5)
          └─ LED rojo parpadea
          └─ Monitorea suelo

t=8000ms: Aterrizaje (alt < 3m, |vvel| < 1 m/s)
          └─ LANDED (estado 6)
          └─ LED rojo fijo
          └─ Cierra archivos SD
          └─ Buzzer silencio
```

### Fase 4: Recuperación (Post-Vuelo)

```
[Cohete en tierra, motor inerte]
    │
    ├─ Main: LANDED (estado 6)
    │  └─ SD cerrado, archivo guardado: V00.csv
    │
    ├─ RED: Continúa monitoreando
    │  └─ Si Main sigue vivo → RED en espera
    │  └─ Si Main muere → RED toma telemetría propia: RED_xx.csv
    │
    └─ Usuario recupera SD, analiza datos
       └─ Puede extraer Vxx.csv (Main) + RED_xx.csv (si hubo fallo)
```

---

## 🚨 Escenario de Emergencia (Fallo de Main-PC)

### Timeline

```
t=0: Main-PC operación normal
     → Heartbeat toggle cada 100ms en D3
     → RED-PC detecta transiciones

t=300ms: NO hay transición detectada por RED
         → RED entra en modo emergencia
         → Init: digitalWrite(RESET_MAIN_PIN, LOW)

t=400ms: Main-PC recibe RESET
         → Congelamiento inmediato
         → Oscilador detiene

t=500ms: RED-PC libera RESET
         → digitalWrite(RESET_MAIN_PIN, INPUT)
         → Main-PC inicia boot sequence

t=600ms: Main-PC en setup()
         → Si el mismo error → falla nuevamente
         → Si diferente error → operación limitada
         → Si BMP fallido → RED transmite

ACCIÓN INMEDIATA DE RED (paralela):
├─ Bit 0 = HIGH (MAIN-PC error detectado por RED)
├─ Bit 3 = Copia batería
├─ Activar modo transmisión GPS + ALT a 5Hz
├─ Logging local a RED_xx.csv continúa
└─ Si Servo nunca se disparó: paracaídas sigue cerrado (mala suerte)
   Si Servo ya se disparó: paracaídas queda abierto (buena suerte)
```

### Protocolo de Recuperación

```
Si Main-PC reseteado pero vuelve a fallar:
  - RED detecta SEGUNDO fallo
  - RED mantiene reset continuo (opcional: lógica de reintentos)
  - RED transmite telemetría de emergencia indefinidamente

Si Main-PC se recupera:
  - Heartbeat retorna
  - RED cancela emergencia
  - RED vuelve a modo "escucha pasiva"
  - Ambos SDs contienen el evento documentado
```

---

## 📈 Mapeo de Bits errorMask

### Estructura (3 filas x 8 columnas = 24 bits)

```
      Bit 0   1    2    3    4    5    6    7
FILA 1: MAIN  IMU  BAR  BATT SRV  SD   GPS  RF
FILA 2: TRCK  SPD  GIR  ROC  ALT  MAX  ACC  CAVIB
FILA 3: CHUTE TEMP PAYL IMP  APOG ARM  PC2  LIFTOFF

En la telemetría actual:
Activos:
  Bit 0: MAIN-PC (red lo pone si Main falla) [RED_PC únicamente]
  Bit 2: BAR (BMP fallido)
  Bit 3: BATT (Batería crítica < 6.8V)
  Bit 5: SD (Error tarjeta SD)
  Bit 17: TEMP (Temperatura fuera rango)
  Bit 19: IMP (Motor, impulso en BOOST)
  Bit 20: CHUTE (Paracaídas desplegado)
  Bit 21: ARM (Sistema armado)
  Bit 23: LIFTOFF (Take-off confirmado)
  Bit 31: ABORT (Aborto manual)

Libres:
  Bits 1, 4, 6, 7, 8-18, 22, 24-30: Futuras expansiones
```

### Ejemplo de Mascara

```
Inicio normal:       errorMask = 0b00000000000000000000000000000000
Después de ARM:      errorMask = 0b00000000000000000010000000000000   (Bit 21)
Después de T.O.:     errorMask = 0b10000000000000000010000000000000   (Bits 21, 23)
Desplegando CHUTE:   errorMask = 0b10000000000000100010000000000000   (Bits 20, 21, 23)
Batería crítica:     errorMask = 0b10000000000000100010001000000000   (Bits 3, 20, 21, 23)
```

---

## 📂 Estructura de Archivos en SD

### Main-PC (SD #1)

```
SD Card #1 (MAIN-PC)
├─ V00.csv
│  ├─ Vuelo 1 de Main-PC
│  └─ Columnas: ms,alt,vvel,mask,state
│
├─ V01.csv
│  ├─ Vuelo 2 (por si reset)
│  └─ Mismo formato
│
└─ V99.csv
   └─ Máximo 100 archivos antes de wrap-around
```

### RED-PC (SD #2)

```
SD Card #2 (RED-PC)
├─ RED_00.csv
│  ├─ Normalmente vacío (RED silencio)
│  ├─ Si Main falla: RED registra telemetría alt,vvel,etc
│  └─ Columnas: ms,alt,vvel,mask,state
│
└─ RED_99.csv
   └─ Máximo 100 archivos
```

### Análisis Post-Vuelo

```
Caso 1: Vuelo exitoso sin fallos
  ├─ Recuperar V00.csv (Main)
  ├─ RED_00.csv vacío o datos iniciales
  └─ Análisis: Cambio de estado, perfiles de alt/temp

Caso 2: Fallo de Main en medio del vuelo
  ├─ V00.csv: Datos hasta fallo
  ├─ RED_00.csv: Datos desde fallo hasta aterrizaje
  ├─ Comparar timestamps
  └─ Diagnosticar causa del fallo
```

---

## 🔧 Montaje y Ensamble

### Bill of Materials (BOM)

| Componente | Cantidad | Notas |
|------------|----------|-------|
| Nano R4 | 2 | Main-PC + RED-PC |
| BMP280 I2C | 2 | Barómetro, independientes |
| SD Card + Lector SPI | 2 | Logging independiente |
| NEO-6M GPS | 1 | Compartido, escucha activa |
| Servo SG90 (o similar) | 1 | PWM, Main controla |
| Radio TX/RX (433MHz) | 1 | Compartido, OR diódica |
| Zumbador Piezo | 1 | COMPARTIDO Main+RED |
| LED (RGB o individual) | 3 | Amarillo, Verde, Rojo (Main) |
| Batería LiPo 3S | 1 | 12V nominal, 1000-2000mAh |
| Regulador 3.3V (AMS1117) | 2 | Cada CPU |
| Regulador 5V (7805) | 1 | Sensores SPI |
| Diodo 1N4148 | 2 | OR puerta (Radio TX) |
| Diodo Schottky (1N5819) | 8 | Protección líneas VCC |
| Capacitor 100nF | 10+ | Decoupling |
| Capacitor 10μF | 4+ | Filtrado |
| Resistencias (varias) | 20+ | Pull-up, series, divisores |

### Esquema de Montaje en PCB (Propuesto)

```
┌─────────────────────────────────┐
│  Main-PC Section                │
├─────────────────────────────────┤
│ ┌─────────────────┐             │
│ │  Nano 1         │             │
│ │  (Main-PC)      │             │
│ └─────────────────┘             │
│        │                        │
│   ┌────┴────┬─────────┐         │
│   │         │         │         │
│  BMP1    SD1       Servo        │
│  (I2C)  (SPI)     (PWM-D9)      │
│                                 │
└─────────────────────────────────┘
          ↓ [Shared GND]
┌─────────────────────────────────┐
│  Redundancy-PC Section          │
├─────────────────────────────────┤
│ ┌─────────────────┐             │
│ │  Nano 2         │             │
│ │  (RED-PC)       │             │
│ └─────────────────┘             │
│        │                        │
│   ┌────┴───────┐                │
│   │            │                │
│  BMP2         SD2               │
│  (I2C)       (SPI)              │
│                                 │
└─────────────────────────────────┘
          ↓ [Shared GND]
┌─────────────────────────────────┐
│  Shared Interfaces              │
├─────────────────────────────────┤
│ GPS ← (Y connector, TX dual)    │
│ RADIO ← OR puerta (diódica)     │
│ BUZZER ← Ambas CPUs             │
│ GND Common (retorno único)      │
│ BAT 12V (divisor analógico)     │
└─────────────────────────────────┘
```

---

## 🧪 Validación Pre-Vuelo

### Checklist

- [ ] **Heartbeat:** RED detecta toggle Main cada 100ms
  ```
  Serial Main: "MAIN-PC v1.0.0 (base) INICIADO"
  Serial RED: "REDUNDANCY-PC v1.0 INICIADO (MODO ESCUCHA)"
  ```

- [ ] **Barómetros Sincronizados:** Comando COMPARE
  ```
  Enviar: "COMPARE"
  Esperar: ΔAlt ≤ 2m entre Main y RED
  Si > 2m: BIT 2 activado (alerta)
  ```

- [ ] **Batería Crítica:**
  ```
  Tensión real: > 10V (margen para descenso)
  Si < 6.8V: ARM rechazado
  ```

- [ ] **SD Logs Funcionales:**
  ```
  Enviar: "STATUS"
  Verificar Bit 5 = 0 (SD OK)
  Archivos V00.csv / RED_00.csv existen
  ```

- [ ] **Servos Posición Inicial:**
  ```
  Main-PC D9: 0° (cerrado)
  Verificar movimiento al comando "ARM"
  ```

- [ ] **GPS Lock (si está implementado):**
  ```
  NEO-6M LED parpadea
  Main y RED reciben coordenadas válidas
  ```

---

## 📊 Casos de Estudio

### Caso 1: Operación Nominal (Sin Fallos)

```
Timeline:
t=0s        Main: IDLE,      RED: Escucha
t=5s        Main: ARMED,     RED: Detecta heartbeat
t=10s       Main: BOOST,     Cohete en aire
t=30s       Main: APOGEE,    Servo 180°
t=45s       Main: LANDED,    Fin misión

Resultados:
  V00.csv:      0s-45s datos completos
  RED_00.csv:   Vacío o datos sincronizados
  Evaluación:   Exitoso ✓
```

### Caso 2: Fallo de Main BMP Antes de Despegue

```
Timeline:
t=0s        Main: IDLE,      BMP#1 falla
              Bit 2 = HIGH
t=5s        Main: No puede armar
            Usuario: "COMPARE"
              Diferencia > 2m
              RED BIT 2 activado (alerta pre-lanzamiento)

Resultado:   Abort misión, reemplaza Main-PC

Lección:     COMPARE es esencial antes de lanzar
```

### Caso 3: Fallo de Main en Coasting

```
Timeline:
t=0s-25s    Main: Vuelo normal
t=25s       Main-PC falla (power glitch)
              Borra heartbeat
t=25.3s     RED detecta timeout
              RESET_MAIN_PIN → LOW (100ms)
t=25.4s     RED toma telemetría
              Transmite a 5Hz: GPS + ALT + errorMask
t=25.5s     Main-PC reset finaliza, reboot
              BMP sigue OK, retoma heartbeat
t=45s       RED detecta heartbeat nuevamente
              Vuelve a escucha pasiva

Resultado:
  V00.csv:      0s-25s (antes fallo)
  RED_00.csv:   25.3s-45s (telemetría emergencia)
  Evaluación:   Parcialmente exitoso con recuperación ✓✓
```

### Caso 4: Fallo de Main en DEPLOY

```
Timeline:
t=0s-30s    Main: Vuelo normal, Servo sin disparar
t=30s       Main-PC falla JUSTO EN APOGEE
              Servo nunca recibe comando 180°
t=30.3s     RED detecta fallo
              Main-PC ya sin servo
              RED NO PUEDE DISPARAR SERVO (safety rules)

Resultado:
  Cohete cae sin paracaídas → IMPACTO DURO
  V00.csv:      0s-30s datos
  RED_00.csv:   30.3s datos de caída libre
  Evaluación:   Catastrófico ✗ (Single point of failure: servo)
  
LECCIÓN: Considerar mecanismo pasivo de despliegue
         o duplicar servo en versión 2.0
```

---

## 🔮 Roadmap (Versiones Futuras)

### v1.2 (Próxima)
- [ ] IMU (MPU6050) en ambas CPUs
- [ ] GPS completo con TinyGPS++
- [ ] Sensor vibración

### v2.0 (Futura)
- [ ] Servo redundante (RED puede desviar si Main falla)
- [ ] Más sensores BMP (3+ barómetros para consenso)
- [ ] Comunicación bidireccional Main ↔ RED

### v3.0 (Largo plazo)
- [ ] Paracaídas dual (pirotécnico pasivo)
- [ ] Telemetría a 100Hz para análisis dinámico
- [ ] Integración LoRa para alcance > 100km

---

## 📚 Referencias y Librerías

```cpp
#include <Adafruit_BMP280.h>
  https://github.com/adafruit/Adafruit_BMP280_Library

#include <SD.h>
  Built-in Arduino SD library

#include <Servo.h>
  Built-in Arduino Servo library

// FUTURE: GPS
#include <TinyGPS++.h>
  http://arduiniana.org/libraries/tinygps/

// FUTURE: IMU
#include <MPU6050.h>
  https://github.com/jrowberg/i2cdevlib
```

---

## 🎓 Glosario

| Término | Definición |
|---------|-----------|
| **Heartbeat** | Pulso periódico que indica que un sistema está vivo |
| **Watchdog** | Circuito que detecta fallo por timeout y ejecuta reset |
| **Kill-Switch** | Interruptor de emergencia que congela un sistema |
| **Redundancia Activa** | Dos sistemas funcionan en paralelo, uno toma mando si falla |
| **Failover** | Cambio automático a sistema backup |
| **SPI** | Protocolo serial para SD, BMP |
| **I2C** | Protocolo serial para barómetro (alternativa a SPI) |
| **PWM** | Modulación por ancho de pulso (control servo) |
| **Apogeo** | Punto de máxima altitud en la trayectoria |
| **errorMask** | Campo de bits que codifica estado de sistema |

---

## 📞 Contacto y Soporte

- **Proyecto:** Bicho-Raro Pt.1 (MT1 Aviónica Dual-Redundante)
- **Autor:** MT1 Flight Computer Team (Rodrigo García Reina)
- **Lenguaje:** Arduino C++
- **Versión:** 1.0.0 
- **Fecha:** 22 Mar 2026