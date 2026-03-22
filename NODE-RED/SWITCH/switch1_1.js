
//[v1.1] CAMBIO COMPLETO: Nuevo enfoque para manejar múltiples frames en un solo mensaje. Ahora el switch puede detectar y separar frames de telemetría, compare y texto libre, enviándolos por separado a cada salida. ¡Revisa los comentarios para entender la lógica detrás de cada paso!
const buf = msg.payload;
if (!Buffer.isBuffer(buf)) return null;

const results = [];
let i = 0;
let textStart = -1;

while (i < buf.length - 1) {
    if (buf[i] === 0x24 && buf[i+1] === 0x24) {
        // Guardar texto previo si lo hay
        if (textStart !== -1 && textStart < i) {
            const text = buf.slice(textStart, i).toString('utf8').trim();
            if (text.length > 0) results.push({ ...msg, payload: text, frameType: "other" });
            textStart = -1;
        }
        if (i + 32 <= buf.length && buf[i+31] === 0x0A) {
            const frame = buf.slice(i, i + 32);
            results.push({ ...msg, payload: frame, frameType: "telemetry" });
            i += 32;
            continue;
        }
        if (i + 15 <= buf.length && buf[i+2] === 0x4D && buf[i+14] === 0x0A) {
            const frame = buf.slice(i, i + 15);
            results.push({ ...msg, payload: frame, frameType: "compare" });
            i += 15;
            continue;
        }
    }
    if (textStart === -1) textStart = i;
    i++;
}

// Texto al final del buffer
if (textStart !== -1 && textStart < buf.length) {
    const text = buf.slice(textStart).toString('utf8').trim();
    if (text.length > 0) results.push({ ...msg, payload: text, frameType: "other" });
}

if (results.length === 0) return null;

return [
    results.filter(r => r.frameType === "telemetry"),
    results.filter(r => r.frameType === "compare"),
    results.filter(r => r.frameType === "other")
];