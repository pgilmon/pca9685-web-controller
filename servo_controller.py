import uvicorn
from fastapi import FastAPI, WebSocket
from fastapi.responses import HTMLResponse
import json
import board
import asyncio  # <--- NUEVA LIBRERÍA
from adafruit_motor import servo
from adafruit_pca9685 import PCA9685

app = FastAPI()

# Inicializamos el hardware
i2c = board.I2C()  
pca = PCA9685(i2c)
pca.frequency = 50

# Creamos una lista con los 16 servos
servos = [servo.Servo(pca.channels[i]) for i in range(16)]

# Configuración física
SERVO_CONFIG = {
    0: {"min_angle": 50, "max_angle": 170, "inverted": False},
    1: {"min_angle": 10,  "max_angle": 120, "inverted": True},
}
DEFAULT_CONFIG = {"min_angle": 80, "max_angle": 100, "inverted": False}

# =========================================================
# CONTROL DE MOVIMIENTO SUAVE
# =========================================================
# Asumimos que al arrancar, los servos están físicamente a 90º
posicion_actual = {i: 90 for i in range(16)} 
tareas_activas = {} # Guarda los movimientos en curso para poder cancelarlos si cambias de idea a mitad de camino

async def mover_suavemente(id_servo, angulo_destino, delay, websocket, msg_id):
    origen = posicion_actual[id_servo]
    
    if origen == angulo_destino:
        # Si ya estaba en la posición, avisamos a Scratch inmediatamente
        if msg_id:
            await websocket.send_text(json.dumps({"msg_id": msg_id, "status": "done"}))
        return

    paso = 1 if angulo_destino > origen else -1
    
    try:
        for angulo in range(origen, angulo_destino + paso, paso):
            servos[id_servo].angle = angulo
            posicion_actual[id_servo] = angulo
            
            if delay > 0:
                await asyncio.sleep(delay) 
                
        # 2. NUEVO: Movimiento completado con éxito, avisamos a Scratch
        if msg_id:
            await websocket.send_text(json.dumps({"msg_id": msg_id, "status": "done"}))
            
    except asyncio.CancelledError:
        # 3. NUEVO: Si Scratch envía otra orden a la mitad, liberamos el bloque antiguo
        if msg_id:
            await websocket.send_text(json.dumps({"msg_id": msg_id, "status": "cancelled"}))

# =========================================================

# (El bloque html es igual al que ya tenías)
html = """
<!DOCTYPE html>
<html>
    <head>
        <title>Control de Servos</title>
        <style>
            body { font-family: sans-serif; padding: 20px; }
            input { margin-bottom: 10px; padding: 5px; }
            button { padding: 5px 15px; cursor: pointer; }
        </style>
    </head>
    <body>
        <h1>Control de Servos por Número</h1>
        
        <form action="" onsubmit="enviarComando(event)">
            <label>ID del Servo (0-15): </label>
            <input type="number" id="servoId" min="0" max="15" value="0" required/><br>

            <label>Ángulo (0-180): </label>
            <input type="number" id="servoAngle" min="0" max="180" autocomplete="off" required/><br>

            <button type="submit">Enviar al Servo</button>
        </form>

        <h3>Registro del servidor:</h3>
        <ul id='messages'></ul>

        <script>
            var ws = new WebSocket("ws://" + window.location.host + "/ws");
            var messages = document.getElementById('messages');
            
            ws.onopen = function() {
                var message = document.createElement('li');
                message.innerHTML = "<b>🟢 Conectado al hardware correctamente</b>";
                messages.appendChild(message);
            };

            ws.onerror = function(error) {
                var message = document.createElement('li');
                message.innerHTML = "<b>🔴 Error: No se pudo conectar al WebSocket</b>";
                messages.appendChild(message);
            };
            
            ws.onmessage = function(event) {
                var message = document.createElement('li');
                message.textContent = event.data;
                messages.appendChild(message);
                window.scrollTo(0, document.body.scrollHeight);
            };

            function enviarComando(event) {
                event.preventDefault(); 
                
                var inputId = document.getElementById("servoId").value;
                var inputAngle = document.getElementById("servoAngle").value;
                
                var comando = {
                    "servo": parseInt(inputId),
                    "angle": parseInt(inputAngle)
                };
                
                ws.send(JSON.stringify(comando));
                document.getElementById("servoAngle").value = '';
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
        data = await websocket.receive_text()
        try:
            comando = json.loads(data)
            id_servo = comando.get("servo")
            angulo_solicitado = comando.get("angle")
            velocidad = comando.get("speed", 100)
            
            # 4. NUEVO: Recogemos el ticket de Scratch
            msg_id = comando.get("msg_id") 

            # ... (Tus validaciones de seguridad se quedan igual) ...
            if angulo_solicitado < 0 or angulo_solicitado > 180:
                raise ValueError("Ángulo fuera de límites.")
            if id_servo < 0 or id_servo > 15:
                raise ValueError("ID del servo fuera de límites.")

            velocidad = max(1, min(100, velocidad))
            delay_calculado = 0.05 * ((100 - velocidad) / 100.0)
            config = SERVO_CONFIG.get(id_servo, DEFAULT_CONFIG)
            
            angulo_real = 180 - angulo_solicitado if config["inverted"] else angulo_solicitado
            angulo_real = max(config["min_angle"], min(config["max_angle"], angulo_real))

            if id_servo in tareas_activas and not tareas_activas[id_servo].done():
                tareas_activas[id_servo].cancel()
            
            # 5. ACTUALIZADO: Pasamos el websocket y el msg_id al crear la tarea
            tareas_activas[id_servo] = asyncio.create_task(
                mover_suavemente(id_servo, angulo_real, delay_calculado, websocket, msg_id)
            )

        except Exception as e:
            await websocket.send_text(f"Error: {str(e)}")

if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=8000)
