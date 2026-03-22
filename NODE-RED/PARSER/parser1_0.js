// 1. Cabecera y Buffer
const buf = msg.payload;
const header = "$$";
const offset = buf.indexOf(header);

if (offset === -1 || buf.length < (offset + 2 + 29)) {
    return null; // Paquete corrupto o incompleto
}

// 2. Extraer Payload (Saltamos los $$)
const data = buf.slice(offset + 2);

// 3. Lectura Binaria (Little Endian)
const telemetry = {
    ms:        data.readUInt32LE(0),
    alt:       data.readFloatLE(4),
    pres:      data.readFloatLE(8)/100,
    temp:      data.readFloatLE(12),
    bat:       data.readFloatLE(16),
    vvel:      data.readFloatLE(20),
    errorMask: data.readUInt32LE(24),
    state:     data.readUInt8(28)
};

// 4. Mapeo de Flags (Para tus botones verdes/rojos)
const m = telemetry.errorMask;

telemetry.flags = {
    // FILA 1: Hardware
    imu_ok:  !(m & (1 << 1)),  // Si quieres añadir IMU luego
    bar_ok:  !(m & (1 << 2)),  // BIT 2: Fallo BMP (En tu debug está en false, ¡Correcto!)
    sd_ok:   !(m & (1 << 5)),  // BIT 5: SD
    sd_log:  !(m & (1 << 5)),  // BIT 5: Archivo CSV    
    batt:    !(m & (1 << 3)),  // Reservado para batería
    
    // FILA 3: Eventos (Seguimos tu imagen)
    chute:   !!(m & (1 << 20)), // BIT 20: Paracaídas
    apog:    !!(m & (1 << 20)), // BIT 20: Apogeo
    to:      !!(m & (1 << 23)), // BIT 23: Take-Off / Despegue
    arm:     !!(m & (1 << 21)), // BIT 21: Sistema Armado
    
    // Otros
    abort:   !!(m & (1 << 31))  // BIT 31: Aborto manual
};

msg.payload = telemetry;
return msg;