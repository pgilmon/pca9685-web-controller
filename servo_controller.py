import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse
import json
import board
import asyncio
from adafruit_motor import servo, motor
from adafruit_pca9685 import PCA9685

app = FastAPI()

# Inicializamos el hardware
i2c = board.I2C()  
pca = PCA9685(i2c)
pca.frequency = 50

# Canales reservados para motores DC (canales 3 al 6)
# Motor 0: canales 3 y 4
# Motor 1: canales 5 y 6
MOTOR_CHANNELS = {3, 4, 5, 6}

# Inicializamos los servos en los canales disponibles (excluyendo los canales de motores)
servos = {i: servo.Servo(pca.channels[i]) for i in range(16) if i not in MOTOR_CHANNELS}

# Inicializamos los 2 motores DC en los canales 3-6
# Intercambiamos los canales de cada motor (4, 3) y (6, 5) para invertir la dirección (adelante <-> atrás)
motors = {
    0: motor.DCMotor(pca.channels[4], pca.channels[3]),  # Motor 0: Izquierdo (Left)
    1: motor.DCMotor(pca.channels[6], pca.channels[5]),  # Motor 1: Derecho (Right)
}

# Nos aseguramos de que los motores arranquen apagados (sin tensión)
for m in motors.values():
    m.throttle = None

# Configuración física de los servos
SERVO_CONFIG = {
    0: {"min_angle": 50, "max_angle": 170, "inverted": False, "name": "Brazo derecho"},
    1: {"min_angle": 10,  "max_angle": 120, "inverted": True,  "name": "Brazo izquierdo"},
    2: {"min_angle": 30,  "max_angle": 150, "inverted": False, "name": "Cabeza"},
}
DEFAULT_CONFIG = {"min_angle": 80, "max_angle": 100, "inverted": False}

# Configuración de los motores DC
MOTOR_CONFIG = {
    0: {"channels": (4, 3), "inverted": False, "name": "Motor 0 (Izquierdo / Left)"},
    1: {"channels": (6, 5), "inverted": False, "name": "Motor 1 (Derecho / Right)"},
}

# =========================================================
# CONTROL DE MOVIMIENTO SUAVE (SERVOS)
# =========================================================
def mapear_angulo(id_servo: int, angulo_solicitado: float) -> int:
    """Mapea linealmente un ángulo de entrada (0-180º) al rango físico [min_angle, max_angle] del servo."""
    config = SERVO_CONFIG.get(id_servo, DEFAULT_CONFIG)
    min_a = config["min_angle"]
    max_a = config["max_angle"]
    angulo_efectivo = (180 - angulo_solicitado) if config["inverted"] else angulo_solicitado
    angulo_mapeado = min_a + (angulo_efectivo / 180.0) * (max_a - min_a)
    return round(max(min_a, min(max_a, angulo_mapeado)))

# Asumimos que al arrancar, los servos están en el punto medio (entrada lógica 90º)
posicion_actual = {i: mapear_angulo(i, 90) for i in servos.keys()} 
tareas_activas = {} # Guarda los movimientos en curso de servos para poder cancelarlos

async def mover_suavemente(id_servo, angulo_destino, delay, websocket, msg_id):
    origen = posicion_actual[id_servo]
    
    if origen == angulo_destino:
        # Si ya estaba en la posición, avisamos a Scratch inmediatamente
        if msg_id and websocket:
            await websocket.send_text(json.dumps({"msg_id": msg_id, "status": "done"}))
        return

    paso = 1 if angulo_destino > origen else -1
    
    try:
        for angulo in range(origen, angulo_destino + paso, paso):
            servos[id_servo].angle = angulo
            posicion_actual[id_servo] = angulo
            
            if delay > 0:
                await asyncio.sleep(delay) 
                
        # Movimiento completado con éxito, avisamos a Scratch
        if msg_id and websocket:
            await websocket.send_text(json.dumps({"msg_id": msg_id, "status": "done"}))
            
    except asyncio.CancelledError:
        # Si Scratch envía otra orden a la mitad, liberamos el bloque antiguo
        if msg_id and websocket:
            await websocket.send_text(json.dumps({"msg_id": msg_id, "status": "cancelled"}))

# =========================================================
# CONTROL DE MOTORES DC
# =========================================================
tareas_activas_motores = {} # Guarda las tareas temporizadas de motores en curso

async def accionar_motor(id_motor, throttle_val, duration, websocket=None, msg_id=None):
    m_obj = motors[id_motor]
    cfg = MOTOR_CONFIG.get(id_motor, {})
    try:
        th = throttle_val
        if th is not None and cfg.get("inverted", False):
            th = -th
        m_obj.throttle = th

        if duration and duration > 0:
            await asyncio.sleep(duration)
            m_obj.throttle = None  # Apagar motor al finalizar la duración

        if msg_id and websocket:
            await websocket.send_text(json.dumps({"msg_id": msg_id, "status": "done"}))
        elif websocket and duration:
            m_name = MOTOR_CONFIG.get(id_motor, {}).get("name", f"Motor {id_motor}")
            await websocket.send_text(f"{m_name}: tiempo de ejecución finalizado (apagado).")

    except asyncio.CancelledError:
        if tareas_activas_motores.get(id_motor) is asyncio.current_task():
            m_obj.throttle = None
        if msg_id and websocket:
            await websocket.send_text(json.dumps({"msg_id": msg_id, "status": "cancelled"}))
        raise

def parar_todos_los_motores():
    for m_id, m in motors.items():
        if m_id in tareas_activas_motores and not tareas_activas_motores[m_id].done():
            tareas_activas_motores[m_id].cancel()
        m.throttle = None

# =========================================================
# INTERFAZ WEB
# =========================================================
html = """
<!DOCTYPE html>
<html>
    <head>
        <meta charset="utf-8">
        <title>Control de Servos y Motores DC (PCA9685)</title>
        <style>
            body { font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif; padding: 25px; max-width: 850px; margin: 0 auto; background-color: #f4f6f8; color: #2c3e50; }
            h1 { color: #1a73e8; margin-bottom: 5px; }
            .subtitle { color: #666; margin-top: 0; margin-bottom: 25px; }
            .card { background: white; border-radius: 8px; padding: 20px; margin-bottom: 20px; box-shadow: 0 2px 6px rgba(0,0,0,0.08); }
            .card h2 { margin-top: 0; font-size: 1.25rem; border-bottom: 2px solid #eef2f5; padding-bottom: 10px; color: #34495e; }
            .row { display: flex; align-items: center; margin-bottom: 12px; gap: 10px; }
            label { width: 190px; font-weight: 600; font-size: 14px; }
            input, select { padding: 8px 10px; border: 1px solid #ccd0d5; border-radius: 4px; font-size: 14px; }
            input[type="number"] { width: 90px; }
            input[type="range"] { flex-grow: 1; max-width: 260px; }
            button { padding: 8px 16px; cursor: pointer; border: none; border-radius: 4px; font-size: 14px; font-weight: 600; transition: background 0.15s; }
            .btn-primary { background-color: #1a73e8; color: white; }
            .btn-primary:hover { background-color: #1558b0; }
            .btn-action { background-color: #e8f0fe; color: #1a73e8; border: 1px solid #1a73e8; }
            .btn-action:hover { background-color: #d2e3fc; }
            .btn-stop { background-color: #ea4335; color: white; }
            .btn-stop:hover { background-color: #c5221f; }
            .btn-brake { background-color: #f29900; color: white; }
            .btn-brake:hover { background-color: #d48200; }
            .btn-group { display: flex; gap: 8px; margin-top: 10px; flex-wrap: wrap; }
            .badge { display: inline-block; padding: 4px 8px; border-radius: 4px; font-size: 12px; background: #e8eaed; color: #3c4043; font-weight: bold; }
            #messages { background: #1e1e1e; color: #d4d4d4; font-family: monospace; font-size: 13px; padding: 12px; border-radius: 6px; max-height: 220px; overflow-y: auto; list-style-type: none; margin: 0; }
            #messages li { margin-bottom: 5px; }
        </style>
    </head>
    <body>
        <h1>Control de Servos y Motores DC</h1>
        <p class="subtitle">Placa PCA9685 conectada por I2C &bull; Servos (Brazo derecho: 0, Brazo izquierdo: 1, Cabeza: 2) &bull; Motores DC (Izquierdo: 0, Derecho: 1)</p>
        
        <!-- SECCIÓN SERVOS -->
        <div class="card">
            <h2>🦾 Control de Servos (Canales 0, 1 y 2)</h2>
            <form onsubmit="enviarComandoServo(event)">
                <div class="row">
                    <label>Servo:</label>
                    <select id="servoId">
                        <option value="0">Brazo derecho (Canal 0)</option>
                        <option value="1">Brazo izquierdo (Canal 1)</option>
                        <option value="2">Cabeza (Canal 2)</option>
                    </select>
                </div>
                <div class="row">
                    <label>Ángulo (0-180º):</label>
                    <input type="number" id="servoAngle" min="0" max="180" value="90" required/>
                </div>
                <div class="row">
                    <label>Velocidad (1-100%):</label>
                    <input type="number" id="servoSpeed" min="1" max="100" value="100"/>
                </div>
                <button type="submit" class="btn-primary">Enviar al Servo</button>
            </form>
        </div>

        <!-- SECCIÓN MOTORES DC -->
        <div class="card">
            <h2>🏎️ Control de Motores DC (Izquierdo: 0, Derecho: 1)</h2>
            <form onsubmit="enviarComandoMotor(event)">
                <div class="row">
                    <label>Motor:</label>
                    <select id="motorSelect">
                        <option value="0">Motor 0 (Izquierdo / Left)</option>
                        <option value="1">Motor 1 (Derecho / Right)</option>
                        <option value="all">Ambos motores (Izquierdo y Derecho)</option>
                    </select>
                </div>
                <div class="row">
                    <label>Velocidad (-100% a 100%):</label>
                    <input type="range" id="motorSpeedSlider" min="-100" max="100" value="0" oninput="actualizarSlider(this.value)"/>
                    <span id="speedDisplay" class="badge">0%</span>
                </div>
                <div class="row">
                    <label>Duración (s, opcional):</label>
                    <input type="number" id="motorDuration" min="0.1" max="60" step="0.1" placeholder="Continuo"/>
                    <small style="color: #666;">(Dejar vacío para marcha continua)</small>
                </div>
                
                <div class="btn-group">
                    <button type="submit" class="btn-primary">Aplicar Velocidad</button>
                    <button type="button" class="btn-action" onclick="accionRapida(100)">⬆️ Adelante (+100%)</button>
                    <button type="button" class="btn-action" onclick="accionRapida(-100)">⬇️ Atrás (-100%)</button>
                    <button type="button" class="btn-stop" onclick="accionParar('stop')">⏹️ Detener (Coast)</button>
                    <button type="button" class="btn-brake" onclick="accionParar('brake')">🛑 Frenar (Brake)</button>
                </div>
            </form>
        </div>

        <!-- REGISTRO DEL SERVIDOR -->
        <div class="card">
            <h2>📋 Registro del servidor (WebSocket)</h2>
            <ul id='messages'></ul>
        </div>

        <script>
            var ws = new WebSocket("ws://" + window.location.host + "/ws");
            var messages = document.getElementById('messages');
            
            ws.onopen = function() {
                var message = document.createElement('li');
                message.innerHTML = "<b style='color:#4caf50'>🟢 Conectado al hardware correctamente</b>";
                messages.appendChild(message);
            };

            ws.onerror = function(error) {
                var message = document.createElement('li');
                message.innerHTML = "<b style='color:#f44336'>🔴 Error: No se pudo conectar al WebSocket</b>";
                messages.appendChild(message);
            };
            
            ws.onmessage = function(event) {
                var message = document.createElement('li');
                message.textContent = event.data;
                messages.appendChild(message);
                messages.scrollTop = messages.scrollHeight;
            };

            function actualizarSlider(val) {
                document.getElementById('speedDisplay').textContent = val + "%";
            }

            function enviarComandoServo(event) {
                if (event) event.preventDefault();
                var inputId = document.getElementById("servoId").value;
                var inputAngle = document.getElementById("servoAngle").value;
                var inputSpeed = document.getElementById("servoSpeed").value || 100;
                
                var comando = {
                    "servo": parseInt(inputId),
                    "angle": parseInt(inputAngle),
                    "speed": parseInt(inputSpeed)
                };
                ws.send(JSON.stringify(comando));
            }

            // Compatibilidad hacia atrás con el formulario original
            function enviarComando(event) {
                enviarComandoServo(event);
            }

            function enviarComandoMotor(event) {
                if (event) event.preventDefault();
                var motorVal = document.getElementById("motorSelect").value;
                var speedVal = parseInt(document.getElementById("motorSpeedSlider").value);
                var durationVal = parseFloat(document.getElementById("motorDuration").value);

                var comando = {
                    "motor": motorVal === "all" ? "all" : parseInt(motorVal),
                    "throttle": speedVal / 100.0
                };
                if (!isNaN(durationVal) && durationVal > 0) {
                    comando["duration"] = durationVal;
                }
                ws.send(JSON.stringify(comando));
            }

            function accionRapida(speedVal) {
                document.getElementById("motorSpeedSlider").value = speedVal;
                actualizarSlider(speedVal);
                var motorVal = document.getElementById("motorSelect").value;
                var durationVal = parseFloat(document.getElementById("motorDuration").value);

                var comando = {
                    "motor": motorVal === "all" ? "all" : parseInt(motorVal),
                    "throttle": speedVal / 100.0
                };
                if (!isNaN(durationVal) && durationVal > 0) {
                    comando["duration"] = durationVal;
                }
                ws.send(JSON.stringify(comando));
            }

            function accionParar(tipo) {
                document.getElementById("motorSpeedSlider").value = 0;
                actualizarSlider(0);
                var motorVal = document.getElementById("motorSelect").value;
                var comando = {
                    "motor": motorVal === "all" ? "all" : parseInt(motorVal),
                    "action": tipo
                };
                ws.send(JSON.stringify(comando));
            }
        </script>
    </body>
</html>
""" 

@app.get("/")
async def get():
    return HTMLResponse(html)

@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()
    while True:
        try:
            data = await websocket.receive_text()
        except WebSocketDisconnect:
            break
        except Exception:
            break

        try:
            comando = json.loads(data)
            msg_id = comando.get("msg_id")

            # ==========================================
            # 1. PARAR TODO
            # ==========================================
            if comando.get("action") == "stop_all" or comando.get("stop") == "all":
                parar_todos_los_motores()
                await websocket.send_text("Todos los motores detenidos.")
                if msg_id:
                    await websocket.send_text(json.dumps({"msg_id": msg_id, "status": "done"}))

            # ==========================================
            # 2. COMANDO PARA MOTORES DC
            # ==========================================
            elif "motor" in comando or comando.get("type") == "motor" or ("throttle" in comando and "angle" not in comando):
                id_motor_raw = comando.get("motor", comando.get("motor_id", comando.get("id", 0)))

                if str(id_motor_raw).strip().lower() in ("all", "ambos", "both", "-1"):
                    ids_a_controlar = list(motors.keys())
                else:
                    if isinstance(id_motor_raw, str):
                        id_str = id_motor_raw.strip().lower()
                        if id_str in ("0", "left", "izq", "izquierdo"):
                            id_motor_raw = 0
                        elif id_str in ("1", "right", "der", "derecho"):
                            id_motor_raw = 1
                        elif id_str.isdigit():
                            id_motor_raw = int(id_str)

                    if id_motor_raw in (0, 1):
                        ids_a_controlar = [id_motor_raw]
                    elif id_motor_raw in (3, 4):  # referencia por canales
                        ids_a_controlar = [0]
                    elif id_motor_raw in (5, 6):  # referencia por canales
                        ids_a_controlar = [1]
                    else:
                        raise ValueError(f"ID del motor inválido ({id_motor_raw}). Opciones: 0 ('left'/'izquierdo'), 1 ('right'/'derecho'), o 'all'.")

                action = str(comando.get("action", "")).lower()
                direction = str(comando.get("direction", "")).lower()

                throttle = None
                if action in ("stop", "parar", "coast", "apagar"):
                    throttle = None
                elif action in ("brake", "frenar"):
                    throttle = 0.0
                elif "throttle" in comando and comando["throttle"] is not None:
                    t_val = float(comando["throttle"])
                    if abs(t_val) > 1.0:
                        t_val = t_val / 100.0
                    throttle = max(-1.0, min(1.0, t_val))
                elif "speed" in comando and comando["speed"] is not None:
                    s_val = float(comando["speed"])
                    if abs(s_val) > 1.0:
                        s_val = s_val / 100.0
                    s_val = max(-1.0, min(1.0, s_val))
                    if direction in ("reverse", "backward", "atras", "atrás", "rev"):
                        throttle = -abs(s_val)
                    elif direction in ("stop", "parar"):
                        throttle = None
                    elif direction in ("brake", "frenar"):
                        throttle = 0.0
                    else:
                        throttle = s_val
                elif direction in ("reverse", "backward", "atras", "atrás", "rev"):
                    throttle = -1.0
                elif direction in ("forward", "adelante", "fwd"):
                    throttle = 1.0
                elif direction in ("stop", "parar"):
                    throttle = None
                elif direction in ("brake", "frenar"):
                    throttle = 0.0
                else:
                    throttle = None

                duration = comando.get("duration", comando.get("time"))
                if duration is not None:
                    duration = float(duration)
                    if duration <= 0:
                        duration = None

                for idx, m_id in enumerate(ids_a_controlar):
                    old_task = tareas_activas_motores.pop(m_id, None)
                    if old_task is not None and not old_task.done():
                        old_task.cancel()

                    m_msg_id = msg_id if idx == len(ids_a_controlar) - 1 else None

                    if duration:
                        tareas_activas_motores[m_id] = asyncio.create_task(
                            accionar_motor(m_id, throttle, duration, websocket, m_msg_id)
                        )
                    else:
                        cfg = MOTOR_CONFIG.get(m_id, {})
                        th = throttle
                        if th is not None and cfg.get("inverted", False):
                            th = -th
                        motors[m_id].throttle = th

                if not duration:
                    if msg_id:
                        await websocket.send_text(json.dumps({"msg_id": msg_id, "status": "done"}))
                    else:
                        m_nombres = ", ".join(MOTOR_CONFIG.get(i, {}).get("name", f"Motor {i}") for i in ids_a_controlar)
                        th_desc = "apagado (coast)" if throttle is None else ("frenado" if throttle == 0 else f"{throttle*100:.0f}%")
                        await websocket.send_text(f"{m_nombres}: {th_desc}")

            # ==========================================
            # 3. COMANDO PARA SERVOS
            # ==========================================
            elif "servo" in comando or comando.get("type") == "servo" or "angle" in comando:
                id_servo = comando.get("servo")
                angulo_solicitado = comando.get("angle")
                velocidad = comando.get("speed", 100)

                if id_servo is None or angulo_solicitado is None:
                    raise ValueError("El comando de servo requiere 'servo' y 'angle'.")

                id_servo = int(id_servo)
                angulo_solicitado = int(angulo_solicitado)
                velocidad = int(velocidad)

                if id_servo in MOTOR_CHANNELS:
                    raise ValueError(f"El canal {id_servo} está reservado para los motores DC (canales 3-6).")
                if id_servo not in servos:
                    raise ValueError(f"ID del servo fuera de límites ({id_servo}).")
                if angulo_solicitado < 0 or angulo_solicitado > 180:
                    raise ValueError("Ángulo fuera de límites (0-180).")

                velocidad = max(1, min(100, velocidad))
                delay_calculado = 0.05 * ((100 - velocidad) / 100.0)
                config = SERVO_CONFIG.get(id_servo, DEFAULT_CONFIG)
                
                angulo_real = mapear_angulo(id_servo, angulo_solicitado)

                if id_servo in tareas_activas and not tareas_activas[id_servo].done():
                    tareas_activas[id_servo].cancel()
                
                tareas_activas[id_servo] = asyncio.create_task(
                    mover_suavemente(id_servo, angulo_real, delay_calculado, websocket, msg_id)
                )
                if not msg_id:
                    s_nombre = config.get("name", f"Servo {id_servo}")
                    await websocket.send_text(
                        f"{s_nombre} (Canal {id_servo}): moviendo a {angulo_solicitado}º (real: {angulo_real}º)"
                    )

            else:
                raise ValueError("Comando no reconocido. Debe especificar 'servo' o 'motor'.")

        except Exception as e:
            await websocket.send_text(f"Error: {str(e)}")

# =========================================================
# ENDPOINTS REST (API HTTP)
# =========================================================
@app.post("/api/motor")
async def api_motor(comando: dict):
    id_motor_raw = comando.get("motor", 0)
    if isinstance(id_motor_raw, str):
        id_str = id_motor_raw.strip().lower()
        if id_str in ("0", "left", "izq", "izquierdo"):
            id_motor = 0
        elif id_str in ("1", "right", "der", "derecho"):
            id_motor = 1
        elif id_str.isdigit():
            id_motor = int(id_str)
        else:
            id_motor = id_motor_raw
    else:
        id_motor = id_motor_raw

    if id_motor not in motors:
        return {"error": f"ID motor inválido: {id_motor}. Opciones: 0 ('left'), 1 ('right')"}
    throttle = comando.get("throttle")
    if throttle is not None:
        throttle = max(-1.0, min(1.0, float(throttle)))
        cfg = MOTOR_CONFIG.get(id_motor, {})
        if cfg.get("inverted", False):
            throttle = -throttle
    motors[id_motor].throttle = throttle
    return {
        "status": "ok",
        "motor": id_motor,
        "name": MOTOR_CONFIG[id_motor]["name"],
        "throttle": throttle,
    }

@app.post("/api/servo")
async def api_servo(comando: dict):
    id_servo = comando.get("servo", 0)
    if id_servo not in servos:
        return {"error": f"ID servo inválido: {id_servo}"}
    requested_angle = int(comando.get("angle", 90))
    if requested_angle < 0 or requested_angle > 180:
        return {"error": "Ángulo fuera de límites (0-180)."}
    physical_angle = mapear_angulo(id_servo, requested_angle)
    servos[id_servo].angle = physical_angle
    posicion_actual[id_servo] = physical_angle
    return {
        "status": "ok",
        "servo": id_servo,
        "name": SERVO_CONFIG.get(id_servo, {}).get("name", f"Servo {id_servo}"),
        "requested_angle": requested_angle,
        "angle": physical_angle,
    }

@app.get("/api/status")
async def api_status():
    return {
        "servos": {i: posicion_actual.get(i) for i in servos.keys()},
        "servo_names": {i: SERVO_CONFIG[i]["name"] for i in SERVO_CONFIG.keys()},
        "motors": {i: motors[i].throttle for i in motors.keys()},
        "motor_names": {i: MOTOR_CONFIG[i]["name"] for i in motors.keys()},
    }

@app.on_event("shutdown")
def shutdown_event():
    parar_todos_los_motores()

if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=8000)
