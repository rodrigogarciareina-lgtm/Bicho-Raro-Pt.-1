// ==========================================
// CONFIGURACIÓN Y MAPEOS
// ==========================================
const SENSOR_MAP = [
    { n: "MAIN-PC", d: "Computador Central" }, { n: "IMU", d: "Inercial" }, { n: "BAR", d: "Barómetro" },
    { n: "BATT", d: "Batería" }, { n: "SERV", d: "Servomotores" }, { n: "SD-LOG", d: "Grabación SD" },
    { n: "GPS", d: "Satélites" }, { n: "RF-LINK", d: "Radioenlace" }, { n: "TRACK", d: "Tracking Beacon" },
    { n: "SPEED", d: "Pitot/Velocidad" }, { n: "GIRO", d: "Giroscopio" }, { n: "C-ALT", d: "Altitud Cruzada" },
    { n: "MAX-G", d: "Alarma Gs" }, { n: "ACC-CAL", d: "Calibración" }, { n: "VIB", d: "Vibración" },
    { n: "INTERF", d: "Interferencia" }, { n: "CHUTE", d: "Paracaídas" }, { n: "TEMP", d: "Térmico" },
    { n: "PAYL", d: "Carga Útil" }, { n: "IMP", d: "Impacto" }, { n: "APOG", d: "Detección Apogeo" },
    { n: "ARM", d: "Sistema Armado" }, { n: "PC-2", d: "Backup" }, { n: "T.O.", d: "Timeout" }
];

const STATES = ["IDLE", "ARMED", "BOOST", "COAST", "APOGEE", "DESCENT", "LANDED"];

// Variables Globales
let map, rocket, scene, camera, renderer;
let charts = {};
window.beepDone = false;

// ==========================================
// INICIALIZACIÓN
// ==========================================
document.addEventListener('DOMContentLoaded', () => {
    initLEDs();
    initCharts();
    initMap();
    init3D();
    initConsole();

    // Reloj de la estación
    setInterval(() => {
        const clock = document.getElementById('clock');
        if (clock) clock.innerText = new Date().toLocaleTimeString();
    }, 1000);

    // ESCUCHA DE DATOS (uibuilder)
    uibuilder.onChange('msg', (msg) => {
        try {
            // Mensajes de consola del Arduino
            if (msg.topic === "console") {
                printConsole(msg.payload);
                return;
            }
            
            const d = msg.payload;
            if (!d) return;
            processData(d);
        } catch (err) {
            console.error("Error:", err);
        }
    });
});

// ==========================================
// PROCESAMIENTO DE TELEMETRÍA
// ==========================================
function processData(d) {
    // 1. Estado y RSSI
    const statusEl = document.getElementById('global-status');
    if (statusEl && d.state !== undefined) {
        statusEl.innerText = STATES[d.state] || "DESCONOCIDO";
    }

    const rVal = document.getElementById('rssi-val');
    if (rVal && d.rssi !== undefined) {
        rVal.innerText = d.rssi;
        rVal.style.color = d.rssi > -75 ? 'var(--neon)' : 'var(--red)';
    }

    // 2. HUD y Resumen (Números)
    const updateUI = (id, val, dec = 1) => {
        const el = document.getElementById(id);
        if (el && val !== undefined && val !== null) el.innerText = val.toFixed(dec);
    };

    updateUI('sum-alt', d.alt, 1);
    updateUI('hud-alt', d.alt, 0);
    updateUI('sum-pres', d.pres, 1);
    updateUI('sum-bat', d.bat, 2);
    updateUI('sum-v-vel', d.vvel, 1);
    updateUI('hud-v-vel', d.vvel, 1);

    // 3. Lógica de LEDs y Pánico
    if (d.errorMask !== undefined) {
        let hasError = false;
        const EVENT_BITS = (1 << 19) | (1 << 20) | (1 << 21) | (1 << 23); // IMP, CHUTE, ARM, T.O.

        for (let i = 0; i < 24; i++) {
            const bit = (d.errorMask >> i) & 1;
            const el = document.getElementById(`led-${i}`);
            if (el) {
                el.className = bit === 1 ? 'led err' : 'led ok';
                if (bit === 1 && !(d.errorMask & EVENT_BITS & (1 << i))) hasError = true;
            }
        }
        document.body.classList.toggle('panic', hasError);
        // Si hay error en bit 16 (paracaídas) según tu código
        if (((d.errorMask >> 16) & 1) && !window.beepDone) playChuteBeep();
    }

    // 4. Actualizar Gráficas
    if (d.alt !== undefined) pushChart(charts.alt, d.alt);
    if (d.bat !== undefined) pushChart(charts.bat, d.bat);
    if (d.pres !== undefined) pushChart(charts.pres, d.pres);
    if (d.vvel !== undefined) pushChart(charts.vVel, d.vvel);

    // 5. Modelo 3D
    if (rocket) {
        rocket.rotation.x = d.pitch || rocket.rotation.x;
        rocket.rotation.z = d.roll || rocket.rotation.z;
    }

    // 6. Mapa
    if (map && d.lat && d.lng) {
        L.circleMarker([d.lat, d.lng], { radius: 2, color: '#0f0' }).addTo(map);
    }
}

// ==========================================
// FUNCIONES AUXILIARES (UI)
// ==========================================

function showTab(id) {
    document.querySelectorAll('.view').forEach(v => v.classList.remove('active'));
    document.querySelectorAll('.tab-btn').forEach(b => b.classList.remove('active'));

    const targetView = document.getElementById('tab-' + id);
    const targetBtn = document.getElementById('btn-' + id);

    if (targetView && targetBtn) {
        targetView.classList.add('active');
        targetBtn.classList.add('active');
    }

    // Despertar Mapa y 3D al cambiar de pestaña
    if (id === 'mapa' && map) setTimeout(() => map.invalidateSize(), 200);
    if (id === 'vuelo' && renderer) {
        const container = document.getElementById('container-3d');
        renderer.setSize(container.clientWidth, container.clientHeight);
    }
}

function pushChart(chart, val) {
    if (!chart) return;
    chart.data.labels.push("");
    chart.data.datasets[0].data.push(val);
    if (chart.data.labels.length > 30) {
        chart.data.labels.shift();
        chart.data.datasets[0].data.shift();
    }
    chart.update('none'); // Update sin animación para ahorrar CPU
}

function playChuteBeep() {
    const ctx = new (window.AudioContext || window.webkitAudioContext)();
    const osc = ctx.createOscillator();
    osc.type = 'square';
    osc.frequency.setValueAtTime(880, ctx.currentTime);
    osc.connect(ctx.destination);
    osc.start();
    osc.stop(ctx.currentTime + 0.5);
    window.beepDone = true;
}

// ==========================================
// INICIALIZADORES DE MÓDULOS
// ==========================================

function initLEDs() {
    const container = document.getElementById('led-container');
    if (!container) return;
    container.innerHTML = '';
    SENSOR_MAP.forEach((s, i) => {
        const div = document.createElement('div');
        div.className = 'led ok'; // Por defecto OK
        div.id = `led-${i}`;
        div.innerText = s.n;
        div.onclick = () => printConsole(`INFO: ${s.d}`);
        container.appendChild(div);
    });
}

// [v1.0.3] - Mejora de rendimiento en gráficos y ajuste de tamaño dinámico
function initCharts() {
    const cfg = (col, min, max) => ({
        type: 'line',
        data: { labels: [], datasets: [{ data: [], borderColor: col, borderWidth: 2, fill: false, pointRadius: 0 }] },
        options: {
            responsive: true, maintainAspectRatio: false, animation: false, layout: { padding: 5 },  // ← añadir esto
            plugins: { legend: { display: false } },
            scales: {
                x: { display: false },
                y: { min: min, max: max, grid: { color: '#1a1a1a' }, ticks: { color: '#444', font: { size: 11,        /* ← sube de 9 a 11*/ family: 'monospace'} } } 
            }
        }
    });

    charts.alt  = new Chart(document.getElementById('c-alt'),   cfg('#0f0', 0, 100));
    charts.vVel = new Chart(document.getElementById('c-v-vel'), cfg('#0ff', -20, 50));
    charts.pres = new Chart(document.getElementById('c-pres'),  cfg('#fb0', 930, 1020));
    charts.bat  = new Chart(document.getElementById('c-bat'),   cfg('#f0f', 6, 9));

    // ← AÑADIR AQUÍ
    const resizeObserver = new ResizeObserver(() => {
        Object.values(charts).forEach(chart => {
            if (chart) {
                chart.options.scales.y.ticks.font.size = 11;  // ← 11 en vez de 9
                chart.update();
                chart.resize();
            }
        });
    });
    resizeObserver.observe(document.getElementById('tab-datos'));

}

function init3D() {
    const container = document.getElementById('container-3d');
    if (!container) return;

    scene = new THREE.Scene();
    camera = new THREE.PerspectiveCamera(75, container.clientWidth / container.clientHeight, 0.1, 1000);
    renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setSize(container.clientWidth, container.clientHeight);
    container.appendChild(renderer.domElement);

    const group = new THREE.Group();
    const mat = new THREE.MeshBasicMaterial({ color: 0x00ff00, wireframe: true });
    const body = new THREE.Mesh(new THREE.CylinderGeometry(0.5, 0.5, 4, 10), mat);
    const nose = new THREE.Mesh(new THREE.ConeGeometry(0.5, 1, 10), mat);
    nose.position.y = 2.5;
    group.add(body); group.add(nose);
    rocket = group;
    scene.add(rocket);
    camera.position.z = 8;

    function animate() {
        requestAnimationFrame(animate);
        if (rocket) rocket.rotation.y += 0.005;
        renderer.render(scene, camera);
    }
    animate();
}

function initMap() {
    const container = document.getElementById('map-container');
    if (!container) return;
    map = L.map('map-container', { zoomControl: false }).setView([40.4167, -3.703], 16);
    L.tileLayer('https://{s}.basemaps.cartocdn.com/dark_all/{z}/{x}/{y}{r}.png').addTo(map);
}

function initConsole() {
    const input = document.getElementById('cmd-input');
    if (!input) return;
    input.addEventListener('keypress', (e) => {
        if (e.key === 'Enter') {
            const cmd = input.value;
            printConsole(`root@mt1:~$ ${cmd}`, true);
            uibuilder.send({ topic: "command", payload: cmd });
            input.value = '';
        }
    });
}

function printConsole(msg, isUser = false) {
    const out = document.getElementById('console-out');
    if (!out) return;
    const d = document.createElement('div');
    d.innerText = (isUser ? "" : "[SISTEMA] ") + msg;
    d.style.color = isUser ? "#fff" : "var(--neon)";
    out.appendChild(d);
    out.scrollTop = out.scrollHeight;
}