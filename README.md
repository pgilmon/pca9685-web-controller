# Adafruit PCA9685 Servo & DC Motor Controller

A FastAPI + WebSocket server for controlling servo motors and DC motors connected to an Adafruit **PCA9685** 16-channel PWM driver over I2C (e.g., on a Raspberry Pi).

It includes:
- A built-in **web interface** for manual control and live WebSocket logging.
- A **WebSocket API** with smooth speed-controlled servo motion, timed DC motor execution, and `msg_id` acknowledgements for block-based clients like **Scratch**.
- A **REST API** for direct control and status inspection.

---

## Hardware & Channel Mapping

The server connects to the PCA9685 over I2C (`board.I2C()`) at **50 Hz**.

| PCA9685 Channel(s) | Device | Default Configuration |
| :--- | :--- | :--- |
| `0` | Brazo derecho (Servo 0) | `min_angle: 50°`, `max_angle: 170°`, `inverted: False` |
| `1` | Brazo izquierdo (Servo 1) | `min_angle: 10°`, `max_angle: 120°`, `inverted: True` |
| `2` | Cabeza (Servo 2) | `min_angle: 30°`, `max_angle: 150°`, `inverted: False` |
| `7–15` | Additional Servos | `min_angle: 80°`, `max_angle: 100°`, `inverted: False` |
| `4` (+), `3` (−) | Motor 0 (Left / Izquierdo) | DC motor via `adafruit_motor.motor.DCMotor` |
| `6` (+), `5` (−) | Motor 1 (Right / Derecho) | DC motor via `adafruit_motor.motor.DCMotor` |

- Channels `3–6` are reserved for DC motors (`MOTOR_CHANNELS = {3, 4, 5, 6}`) and cannot be addressed as servos.
- Input angles (`0–180°`) are linearly mapped to each servo's physical `[min_angle, max_angle]` range (with inversion applied when `inverted: True`). For example, for a servo with `min_angle: 40` and `max_angle: 70`, input `0` maps to `40°`, `90` maps to `55°`, and `180` maps to `70°`.
- All servos are assumed to start at their midpoint (logical `90°`) on server boot.
- All DC motors start powered off (`throttle = None`) and are automatically stopped on server shutdown.

---

## Requirements

- Python 3.9+ (tested with Python 3.13)
- I2C enabled on your host board (on Raspberry Pi: `sudo raspi-config` → **Interface Options** → **I2C**)
- Python packages:
  - `fastapi`
  - `uvicorn[standard]` (includes `websockets`)
  - `adafruit-blinka`
  - `adafruit-circuitpython-pca9685`
  - `adafruit-circuitpython-motor`

---

## Installation

Create a virtual environment and install the required packages:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install fastapi "uvicorn[standard]" adafruit-blinka adafruit-circuitpython-pca9685 adafruit-circuitpython-motor
```

---

## Usage

Start the server:

```bash
.venv/bin/python servo_controller.py
```

Or run it with Uvicorn directly:

```bash
.venv/bin/uvicorn servo_controller:app --host 0.0.0.0 --port 8000
```

Once running, open the web UI in a browser at:

```text
http://<host-ip>:8000/
```

The web UI provides:
- **Servo Control**: select Brazo derecho (`0`), Brazo izquierdo (`1`), or Cabeza (`2`), target angle (`0–180°`), and movement speed (`1–100%`).
- **DC Motor Control**: select Left (`0`), Right (`1`), or Both (`all`), speed slider (`-100%` to `100%`), optional duration in seconds, and quick buttons for Forward, Reverse, Stop (Coast), and Brake.
- **WebSocket Log**: real-time view of server responses and connection status.

---

## WebSocket API (`/ws`)

Connect to `ws://<host-ip>:8000/ws` and send JSON messages.

### 1. Move a Servo

```json
{
  "servo": 0,
  "angle": 120,
  "speed": 50,
  "msg_id": "cmd-1"
}
```

| Field | Type | Required | Description |
| :--- | :--- | :--- | :--- |
| `servo` | `int` | Yes | Servo channel (`0–2`, `7–15`). Channels `3–6` are rejected. |
| `angle` | `int` | Yes | Logical target angle (`0–180`). Inverted if `inverted: True`, then linearly mapped to `[min_angle, max_angle]` from `SERVO_CONFIG`. |
| `speed` | `int` | No | Movement speed `1–100` (default `100`). Controls the per-degree delay: `0.05 * ((100 - speed) / 100)` seconds. |
| `msg_id` | `string` | No | Optional correlation ID (e.g., for Scratch). When set, the server replies with `{"msg_id": "...", "status": "done"}` or `{"msg_id": "...", "status": "cancelled"}` if superseded by a new command. |

### 2. Control DC Motors

```json
{
  "motor": "all",
  "throttle": 0.75,
  "duration": 2.0,
  "msg_id": "cmd-2"
}
```

| Field | Type | Required | Description |
| :--- | :--- | :--- | :--- |
| `motor` | `int \| string` | No | Target motor (also accepts `motor_id` or `id`; defaults to `0`):<br>• Motor 0 (Left): `0`, `"0"`, `"left"`, `"izq"`, `"izquierdo"`, `3`, `4`<br>• Motor 1 (Right): `1`, `"1"`, `"right"`, `"der"`, `"derecho"`, `5`, `6`<br>• Both motors: `"all"`, `"ambos"`, `"both"`, `"-1"` |
| `throttle` | `float \| null` | No | Speed from `-1.0` to `1.0` (values with `|v| > 1.0` are treated as percentages and divided by `100`). `null` coasts/turns off; `0.0` brakes. |
| `speed` | `float` | No | Alternative to `throttle` (same scaling); can be paired with `direction`. |
| `direction` | `string` | No | `"forward"` / `"adelante"` / `"fwd"`, `"reverse"` / `"backward"` / `"atras"` / `"atrás"` / `"rev"`, `"stop"` / `"parar"`, or `"brake"` / `"frenar"`. |
| `action` | `string` | No | Takes precedence over `throttle`/`speed`: `"stop"` / `"parar"` / `"coast"` / `"apagar"` (coasts/off) or `"brake"` / `"frenar"` (active brake). |
| `duration` | `float` | No | Optional run time in seconds (also accepts `time`). Automatically turns the motor off (`throttle = None`) when finished. |
| `msg_id` | `string` | No | Optional correlation ID; replies with `done` when completed (or `cancelled` if interrupted by another command). |

### 3. Stop All Motors

Cancels any running motor timers and cuts power to all DC motors:

```json
{
  "action": "stop_all"
}
```

*(Also accepts `{"stop": "all"}` and an optional `msg_id`.)*

---

## REST API

### `GET /api/status`

Returns the last tracked angle for each servo and current throttle for each motor.

```bash
curl http://localhost:8000/api/status
```

Example response:

```json
{
  "servos": {"0": 90, "1": 90, "2": 90},
  "servo_names": {
    "0": "Brazo derecho",
    "1": "Brazo izquierdo",
    "2": "Cabeza"
  },
  "motors": {"0": null, "1": null},
  "motor_names": {
    "0": "Motor 0 (Izquierdo / Left)",
    "1": "Motor 1 (Derecho / Right)"
  }
}
```

### `POST /api/servo`

Sets a servo angle immediately (bypasses smooth motion, while applying the same `0–180°` → `[min_angle, max_angle]` mapping and inversion from `SERVO_CONFIG`).

```bash
curl -X POST http://localhost:8000/api/servo \
  -H "Content-Type: application/json" \
  -d '{"servo": 0, "angle": 90}'
```

### `POST /api/motor`

Sets the throttle of a single motor (`0`/`"left"` or `1`/`"right"`). Use `null` to coast or `0.0` to brake.

```bash
curl -X POST http://localhost:8000/api/motor \
  -H "Content-Type: application/json" \
  -d '{"motor": "left", "throttle": 0.5}'
```

---

## Configuration

Hardware limits and channel assignments are defined at the top of `servo_controller.py`:

- `MOTOR_CHANNELS`: PCA9685 channels reserved for DC motors (`{3, 4, 5, 6}`).
- `motors`: `DCMotor` channel pairs (`(4, 3)` and `(6, 5)`). Swap a pair or set `inverted: True` in `MOTOR_CONFIG` to reverse motor direction.
- `SERVO_CONFIG` and `DEFAULT_CONFIG`: per-servo `min_angle`, `max_angle`, and `inverted` settings enforced by the WebSocket endpoint.

---

## Acknowledgments & AI Assistance

Large portions of the code and documentation in this repository were written with AI assistance.

## License

This project is licensed under the **MIT License** — see the [LICENSE](LICENSE) file for details. Hardware control is provided "as is", without warranty of any kind.
