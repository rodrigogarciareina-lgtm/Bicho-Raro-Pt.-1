let p = msg.payload;

if (!Buffer.isBuffer(p)) {
    return null;
}

// Telemetría: $$ + 29 bytes + \n = 32 bytes
if (p.length >= 32 && p[0] === 36 && p[1] === 36 && p[31] === 10) {
    msg.frameType = "telemetry";
    return [msg, null, null];
}

// Compare: $M + 12 bytes + \n = 15 bytes
if (p.length >= 15 && p[0] === 36 && p[1] === 77 && p[14] === 10) {
    msg.frameType = "compare";
    return [null, msg, null];
}

// Texto o basura
msg.frameType = "other";
return [null, null, msg];