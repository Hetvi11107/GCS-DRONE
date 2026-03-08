#!/usr/bin/env python3
"""
DRONEOPS - Raspberry Pi GCS Server
====================================
Runs on Raspberry Pi connected to flight controller via serial/USB.

Requirements:
    pip install websockets pymavlink opencv-python

Usage:
    python3 drone_server.py

Architecture:
    - WebSocket server on port 8765 (receives GCS commands)
    - MJPEG stream on port 8080 (via mjpg-streamer or Python fallback)
    - MAVLink bridge to flight controller (ArduPilot/PX4) via serial
"""

import asyncio
import json
import time
import math
import logging
import signal
import sys
import threading
from datetime import datetime

# ── Optional imports (install as needed) ──────────────────────────────────────
try:
    import websockets
    HAS_WS = True
except ImportError:
    print("[ERROR] websockets not found. Install: pip install websockets")
    sys.exit(1)

try:
    from pymavlink import mavutil
    HAS_MAV = True
except ImportError:
    print("[WARN] pymavlink not found. Running in SIMULATION mode.")
    HAS_MAV = False

try:
    import cv2
    HAS_CV = True
except ImportError:
    print("[WARN] opencv-python not found. Camera disabled.")
    HAS_CV = False

# ── Configuration ─────────────────────────────────────────────────────────────
CONFIG = {
    "ws_host": "0.0.0.0",
    "ws_port": 8765,

    # Flight controller serial port
    # Common values: /dev/ttyUSB0, /dev/ttyAMA0, /dev/serial0
    "mavlink_port": "/dev/ttyUSB0",
    "mavlink_baud": 57600,

    # Camera device index (0 = first camera)
    "camera_index": 0,
    "cam_width": 640,
    "cam_height": 480,
    "cam_fps": 30,

    # Safety limits
    "max_throttle": 1700,   # PWM value (1000-2000)
    "min_throttle": 1000,
    "hover_throttle": 1500,
    "rc_step": 50,           # PWM step per keypress

    # Telemetry send rate (Hz)
    "telem_rate": 10,
}

# ── Logging ───────────────────────────────────────────────────────────────────
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s [%(levelname)s] %(message)s',
    datefmt='%H:%M:%S'
)
log = logging.getLogger("DroneGCS")

# ── Global State ──────────────────────────────────────────────────────────────
class DroneState:
    def __init__(self):
        self.armed = False
        self.mode = "STABILIZE"
        self.altitude = 0.0
        self.speed = 0.0
        self.battery_pct = 100.0
        self.battery_v = 0.0
        self.heading = 0.0
        self.pitch = 0.0
        self.roll = 0.0
        self.lat = 0.0
        self.lon = 0.0
        self.gps_fix = "No Fix"
        self.satellites = 0
        self.signal = -85
        self.rc_channels = {
            1: 1500,  # Roll
            2: 1500,  # Pitch
            3: 1000,  # Throttle
            4: 1500,  # Yaw
        }
        self.emergency_stop = False
        self.flight_controller = None
        self.connected_clients = set()

state = DroneState()

# ── MAVLink Connection ────────────────────────────────────────────────────────
def connect_mavlink():
    """Connect to flight controller via MAVLink"""
    if not HAS_MAV:
        log.warning("MAVLink not available — simulation mode active")
        return None

    log.info(f"Connecting to flight controller on {CONFIG['mavlink_port']}...")
    try:
        master = mavutil.mavlink_connection(
            CONFIG['mavlink_port'],
            baud=CONFIG['mavlink_baud']
        )
        master.wait_heartbeat(timeout=10)
        log.info(f"Flight controller connected! "
                 f"(system {master.target_system}, component {master.target_component})")
        return master
    except Exception as e:
        log.error(f"MAVLink connection failed: {e}")
        log.warning("Running in SIMULATION mode")
        return None


def arm_drone(master):
    """Arm the drone"""
    if master is None:
        state.armed = True
        log.info("[SIM] Drone ARMED")
        return
    master.arducopter_arm()
    log.info("ARM command sent")


def disarm_drone(master):
    """Disarm the drone"""
    if master is None:
        state.armed = False
        log.info("[SIM] Drone DISARMED")
        return
    master.arducopter_disarm()
    log.info("DISARM command sent")


def set_mode(master, mode_name):
    """Set flight mode (ArduPilot)"""
    if master is None:
        state.mode = mode_name
        log.info(f"[SIM] Mode set to {mode_name}")
        return

    mode_map = {
        "STABILIZE": 0,
        "ALT_HOLD": 2,
        "LOITER": 5,
        "RTL": 6,
        "POSHOLD": 16,
        "LAND": 9,
    }
    mode_id = mode_map.get(mode_name)
    if mode_id is None:
        log.warning(f"Unknown mode: {mode_name}")
        return

    master.set_mode(mode_id)
    state.mode = mode_name
    log.info(f"Mode set to {mode_name}")


def send_rc_override(master):
    """Send RC channel override to flight controller"""
    ch = state.rc_channels
    if master is None:
        return  # Simulation: just update state

    master.mav.rc_channels_override_send(
        master.target_system,
        master.target_component,
        ch[1], ch[2], ch[3], ch[4],  # Roll, Pitch, Throttle, Yaw
        65535, 65535, 65535, 65535    # Unused channels
    )


def emergency_stop_drone(master):
    """Emergency stop — disarm immediately"""
    state.emergency_stop = True
    state.rc_channels = {1: 1500, 2: 1500, 3: 1000, 4: 1500}
    disarm_drone(master)
    log.warning("⚠ EMERGENCY STOP ACTIVATED")


# ── RC Channel Control ────────────────────────────────────────────────────────
def apply_command(cmd, master):
    """Translate GCS command to RC channel values"""
    step = CONFIG['rc_step']
    ch = state.rc_channels
    max_rc = CONFIG['max_throttle']
    min_rc = CONFIG['min_throttle']

    def clamp(val, lo=1000, hi=2000):
        return max(lo, min(hi, val))

    if cmd == "FORWARD":
        ch[2] = clamp(ch[2] + step)   # Pitch forward
    elif cmd == "BACKWARD":
        ch[2] = clamp(ch[2] - step)   # Pitch back
    elif cmd == "LEFT":
        ch[1] = clamp(ch[1] - step)   # Roll left
    elif cmd == "RIGHT":
        ch[1] = clamp(ch[1] + step)   # Roll right
    elif cmd == "YAW_LEFT":
        ch[4] = clamp(ch[4] - step)   # Yaw left
    elif cmd == "YAW_RIGHT":
        ch[4] = clamp(ch[4] + step)   # Yaw right
    elif cmd == "THROTTLE_UP":
        ch[3] = clamp(ch[3] + step, min_rc, max_rc)
    elif cmd == "THROTTLE_DOWN":
        ch[3] = clamp(ch[3] - step, min_rc, max_rc)
    elif cmd == "STOP_MOVE":
        ch[1] = 1500  # Roll center
        ch[2] = 1500  # Pitch center
        ch[4] = 1500  # Yaw center
    elif cmd == "TAKEOFF":
        set_mode(master, "ALT_HOLD")
        ch[3] = 1600  # Slight throttle up
        log.info("Takeoff sequence initiated")
    elif cmd == "LAND":
        set_mode(master, "LAND")
        log.info("Landing initiated")
    elif cmd == "ARM":
        arm_drone(master)
    elif cmd == "DISARM":
        disarm_drone(master)
    elif cmd == "EMERGENCY_STOP":
        emergency_stop_drone(master)
        return
    elif cmd == "SET_MODE":
        pass  # Handled separately with mode param

    send_rc_override(master)

# ── Telemetry Reader ──────────────────────────────────────────────────────────
def read_telemetry_loop(master):
    """Background thread: continuously reads MAVLink telemetry"""
    if master is None:
        simulate_telemetry()
        return

    log.info("Telemetry reader started")
    while True:
        try:
            msg = master.recv_match(blocking=True, timeout=1.0)
            if msg is None:
                continue

            msg_type = msg.get_type()

            if msg_type == "ATTITUDE":
                state.pitch = math.degrees(msg.pitch)
                state.roll = math.degrees(msg.roll)
                state.heading = math.degrees(msg.yaw) % 360

            elif msg_type == "VFR_HUD":
                state.altitude = msg.alt
                state.speed = msg.groundspeed
                state.heading = msg.heading

            elif msg_type == "SYS_STATUS":
                if msg.battery_remaining >= 0:
                    state.battery_pct = msg.battery_remaining
                if msg.voltage_battery > 0:
                    state.battery_v = msg.voltage_battery / 1000.0

            elif msg_type == "GPS_RAW_INT":
                state.lat = msg.lat / 1e7
                state.lon = msg.lon / 1e7
                state.satellites = msg.satellites_visible
                fix_types = {0: "No Fix", 1: "No Fix", 2: "2D Fix", 3: "3D Fix", 4: "3D DGPS", 5: "RTK Float", 6: "RTK Fixed"}
                state.gps_fix = fix_types.get(msg.fix_type, "Unknown")
                state.gps_display = f"{state.lat:.6f}, {state.lon:.6f} ({state.gps_fix})"

            elif msg_type == "HEARTBEAT":
                modes = {
                    0: "STABILIZE", 2: "ALT_HOLD", 3: "AUTO",
                    5: "LOITER", 6: "RTL", 9: "LAND", 16: "POSHOLD"
                }
                state.mode = modes.get(msg.custom_mode, f"MODE_{msg.custom_mode}")
                state.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

            elif msg_type == "RADIO_STATUS":
                state.signal = msg.rssi - 255 if msg.rssi > 127 else msg.rssi

        except Exception as e:
            log.error(f"Telemetry read error: {e}")
            time.sleep(0.1)


def simulate_telemetry():
    """Simulate telemetry when no flight controller is connected"""
    log.info("[SIM] Telemetry simulation running")
    t = 0
    while True:
        t += 0.1
        if state.armed:
            state.altitude = max(0, state.altitude + (state.rc_channels[3] - 1500) * 0.002)
            state.speed = abs(state.rc_channels[2] - 1500) * 0.01 + abs(state.rc_channels[1] - 1500) * 0.01
            state.heading = (state.heading + (state.rc_channels[4] - 1500) * 0.01) % 360
            state.pitch = (state.rc_channels[2] - 1500) * 0.02
            state.roll = (state.rc_channels[1] - 1500) * 0.02
            state.battery_pct = max(0, state.battery_pct - 0.001)
        else:
            state.altitude = 0
            state.speed = 0

        state.signal = -75 + math.sin(t) * 10
        state.gps_display = f"23.022505, 72.571362 (3D Fix)"
        time.sleep(0.1)


# ── WebSocket Server ──────────────────────────────────────────────────────────
async def ws_handler(websocket):
    """Handle a single WebSocket client (GCS browser)"""
    client_addr = websocket.remote_address
    log.info(f"GCS connected: {client_addr}")
    state.connected_clients.add(websocket)

    # Send initial status
    await websocket.send(json.dumps({
        "type": "status",
        "armed": state.armed,
        "mode": state.mode,
    }))

    try:
        async for raw in websocket:
            try:
                msg = json.loads(raw)
                await handle_ws_message(websocket, msg)
            except json.JSONDecodeError:
                log.warning(f"Invalid JSON from {client_addr}: {raw[:50]}")
    except websockets.exceptions.ConnectionClosed:
        log.info(f"GCS disconnected: {client_addr}")
    finally:
        state.connected_clients.discard(websocket)


async def handle_ws_message(websocket, msg):
    """Process incoming message from GCS"""
    msg_type = msg.get("type")

    if msg_type == "ping":
        await websocket.send(json.dumps({"type": "pong", "ts": time.time()}))
        return

    if msg_type == "command":
        cmd = msg.get("command", "")
        log.info(f"Command received: {cmd}")

        # Handle mode command
        if cmd == "SET_MODE":
            mode = msg.get("mode", "STABILIZE")
            set_mode(state.flight_controller, mode)
        else:
            apply_command(cmd, state.flight_controller)

        # Acknowledge
        await websocket.send(json.dumps({
            "type": "ack",
            "command": cmd,
            "ts": time.time()
        }))

        # Broadcast status if armed state changed
        if cmd in ("ARM", "DISARM", "EMERGENCY_STOP"):
            await broadcast_status()


async def broadcast_status():
    """Send drone status to all connected GCS clients"""
    if not state.connected_clients:
        return
    payload = json.dumps({
        "type": "status",
        "armed": state.armed,
        "mode": state.mode,
    })
    dead = set()
    for ws in state.connected_clients:
        try:
            await ws.send(payload)
        except Exception:
            dead.add(ws)
    state.connected_clients -= dead


async def telemetry_broadcast_loop():
    """Periodically send telemetry to all clients"""
    interval = 1.0 / CONFIG['telem_rate']
    while True:
        await asyncio.sleep(interval)
        if not state.connected_clients:
            continue

        gps_str = getattr(state, 'gps_display', state.gps_fix)
        payload = json.dumps({
            "type": "telemetry",
            "altitude": round(state.altitude, 2),
            "speed": round(state.speed, 2),
            "battery": round(state.battery_pct, 1),
            "heading": round(state.heading, 1),
            "pitch": round(state.pitch, 2),
            "roll": round(state.roll, 2),
            "gps": gps_str,
            "signal": round(state.signal, 0),
        })

        dead = set()
        for ws in state.connected_clients:
            try:
                await ws.send(payload)
            except Exception:
                dead.add(ws)
        state.connected_clients -= dead


# ── MJPEG Camera Server ───────────────────────────────────────────────────────
class MJPEGServer:
    """Simple MJPEG HTTP server for live video streaming"""

    def __init__(self, host="0.0.0.0", port=8080):
        self.host = host
        self.port = port
        self.cap = None
        self.frame = None
        self.lock = threading.Lock()
        self.running = False

    def start(self):
        if not HAS_CV:
            log.warning("Camera disabled — opencv not installed")
            return

        self.cap = cv2.VideoCapture(CONFIG['camera_index'])
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, CONFIG['cam_width'])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CONFIG['cam_height'])
        self.cap.set(cv2.CAP_PROP_FPS, CONFIG['cam_fps'])

        if not self.cap.isOpened():
            log.error("Could not open camera device")
            return

        self.running = True
        threading.Thread(target=self._capture_loop, daemon=True).start()
        threading.Thread(target=self._http_server, daemon=True).start()
        log.info(f"Camera stream started on http://0.0.0.0:{self.port}/?action=stream")

    def _capture_loop(self):
        while self.running:
            ret, frame = self.cap.read()
            if ret:
                # Add OSD overlay
                self._add_osd(frame)
                _, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
                with self.lock:
                    self.frame = jpeg.tobytes()
            time.sleep(1.0 / CONFIG['cam_fps'])

    def _add_osd(self, frame):
        """Add on-screen display info to video frame"""
        h, w = frame.shape[:2]
        ts = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        arm_str = "ARMED" if state.armed else "DISARMED"
        arm_color = (0, 255, 0) if state.armed else (0, 0, 255)

        font = cv2.FONT_HERSHEY_DUPLEX
        # Timestamp
        cv2.putText(frame, ts, (10, 24), font, 0.5, (0, 255, 200), 1)
        # Mode
        cv2.putText(frame, state.mode, (10, 50), font, 0.5, (0, 255, 200), 1)
        # Armed status
        cv2.putText(frame, arm_str, (w - 120, 24), font, 0.5, arm_color, 1)
        # Altitude
        cv2.putText(frame, f"ALT: {state.altitude:.1f}m", (10, h - 60), font, 0.5, (0, 255, 200), 1)
        cv2.putText(frame, f"SPD: {state.speed:.1f}m/s", (10, h - 36), font, 0.5, (0, 255, 200), 1)
        cv2.putText(frame, f"BAT: {state.battery_pct:.0f}%", (w - 130, h - 60), font, 0.5, (0, 255, 200), 1)
        cv2.putText(frame, f"HDG: {state.heading:.0f}°", (w - 130, h - 36), font, 0.5, (0, 255, 200), 1)

        # Crosshair
        cx, cy = w // 2, h // 2
        cv2.line(frame, (cx - 20, cy), (cx + 20, cy), (0, 255, 200), 1)
        cv2.line(frame, (cx, cy - 20), (cx, cy + 20), (0, 255, 200), 1)
        cv2.circle(frame, (cx, cy), 5, (0, 255, 200), 1)

    def _http_server(self):
        """Minimal HTTP server for MJPEG streaming"""
        import socket
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((self.host, self.port))
        server.listen(5)
        log.info(f"MJPEG HTTP server listening on port {self.port}")

        while self.running:
            try:
                conn, addr = server.accept()
                threading.Thread(target=self._serve_client, args=(conn,), daemon=True).start()
            except Exception:
                break

    def _serve_client(self, conn):
        """Serve MJPEG stream to a single HTTP client"""
        try:
            # Read HTTP request
            data = conn.recv(1024).decode('utf-8', errors='ignore')
            if 'action=stream' not in data and 'GET /' not in data:
                conn.close()
                return

            # Send MJPEG headers
            header = (
                "HTTP/1.1 200 OK\r\n"
                "Content-Type: multipart/x-mixed-replace; boundary=--frame\r\n"
                "Cache-Control: no-cache\r\n"
                "Access-Control-Allow-Origin: *\r\n"
                "\r\n"
            )
            conn.sendall(header.encode())

            while self.running:
                with self.lock:
                    frame = self.frame

                if frame is None:
                    time.sleep(0.05)
                    continue

                part = (
                    "--frame\r\n"
                    "Content-Type: image/jpeg\r\n"
                    f"Content-Length: {len(frame)}\r\n"
                    "\r\n"
                ).encode() + frame + b"\r\n"

                try:
                    conn.sendall(part)
                except BrokenPipeError:
                    break

                time.sleep(1.0 / CONFIG['cam_fps'])
        except Exception as e:
            pass
        finally:
            conn.close()


# ── Main ──────────────────────────────────────────────────────────────────────
async def main():
    log.info("=" * 50)
    log.info("  DRONEOPS GCS Server — Raspberry Pi")
    log.info("=" * 50)

    # Connect to flight controller
    state.flight_controller = connect_mavlink()

    # Start telemetry reader in background thread
    telem_thread = threading.Thread(
        target=read_telemetry_loop,
        args=(state.flight_controller,),
        daemon=True
    )
    telem_thread.start()

    # Start camera stream
    cam = MJPEGServer()
    cam.start()

    # Start WebSocket server
    log.info(f"WebSocket server starting on ws://0.0.0.0:{CONFIG['ws_port']}")

    async with websockets.serve(
        ws_handler,
        CONFIG['ws_host'],
        CONFIG['ws_port'],
        ping_interval=20,
        ping_timeout=10,
    ):
        log.info("✓ Server ready. Open GCS in browser and connect.")
        log.info(f"  WebSocket : ws://YOUR_PI_IP:{CONFIG['ws_port']}")
        log.info(f"  Camera    : http://YOUR_PI_IP:8080/?action=stream")

        # Run telemetry broadcast alongside server
        await asyncio.gather(
            telemetry_broadcast_loop(),
            asyncio.Future()  # Run forever
        )


def shutdown(sig, frame):
    log.info("Shutting down...")
    if state.flight_controller:
        disarm_drone(state.flight_controller)
    sys.exit(0)

signal.signal(signal.SIGINT, shutdown)
signal.signal(signal.SIGTERM, shutdown)

if __name__ == "__main__":
    asyncio.run(main())