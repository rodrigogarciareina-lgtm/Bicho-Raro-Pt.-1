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
//[v1.1] Ajuste de mapeo de flags para reflejar correctamente los bits según tu imagen de referencia. ¡Revisa los comentarios para entender cada uno!
telemetry.flags = {
    // FILA 1: Hardware
    imu_ok:  !(m & (1 << 1)),  // BIT 1: IMU
    bar_ok:  !(m & (1 << 2)),  // BIT 2: Barómetro
    batt_ok: !(m & (1 << 3)),  // BIT 3: Batería
    sd_ok:   !(m & (1 << 5)),  // BIT 5: SD

    // FILA 2: Eventos de vuelo
    imp:   !!(m & (1 << 19)),  // BIT 19: Motor quemando
    chute: !!(m & (1 << 20)),  // BIT 20: Paracaídas (Main)
    arm:   !!(m & (1 << 21)),  // BIT 21: Sistema armado
    to:    !!(m & (1 << 23)),  // BIT 23: Take-Off confirmado

    // Otros
    abort: !!(m & (1 << 31)) // BIT 31: Aborto manual (si lo implementas)
};

msg.payload = telemetry;
return msg;