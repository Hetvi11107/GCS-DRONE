# DRONEOPS GCS — Raspberry Pi Setup Guide

## System Overview

```
[GCS Browser] ←── WebSocket (port 8765) ──→ [Raspberry Pi Server]
                                                      │
                                          ┌───────────┴───────────┐
                                    [Camera MJPEG]         [MAVLink Serial]
                                    port 8080              /dev/ttyUSB0
                                          │                      │
                                    [Pi Camera /         [Flight Controller]
                                     USB Webcam]          ArduPilot / PX4
```

---

## Hardware Requirements

- Raspberry Pi 3B+ / 4 / Zero 2W
- Flight Controller: Pixhawk, Cube, Matek, etc. (ArduPilot/PX4)
- Camera: Pi Camera Module or USB webcam
- Serial connection: USB or UART from Pi to FC

---

## Wiring (UART, not USB)

```
Pi GPIO 14 (TXD)  ──────────────→  FC UART RX
Pi GPIO 15 (RXD)  ←──────────────  FC UART TX
Pi GND            ←──────────────  FC GND
```

> If using USB: plug FC into Pi USB port → use /dev/ttyUSB0

---

## Step 1 — OS Setup

```bash
# Update system
sudo apt update && sudo apt upgrade -y

# Enable serial port (disable serial console, enable serial hardware)
sudo raspi-config
# → Interface Options → Serial Port
# "Login shell over serial?" → NO
# "Serial port hardware enabled?" → YES

# Reboot
sudo reboot
```

---

## Step 2 — Install Dependencies

```bash
# Python deps
pip install websockets pymavlink opencv-python --break-system-packages

# Or with pip3:
pip3 install websockets pymavlink opencv-python
```

---

## Step 3 — Configure drone_server.py

Edit the `CONFIG` dict at the top of `drone_server.py`:

```python
CONFIG = {
    "mavlink_port": "/dev/ttyUSB0",   # Change to your serial port
    "mavlink_baud": 57600,             # Match FC telemetry baud rate
    "camera_index": 0,                 # 0 = first camera
    ...
}
```

### Finding your serial port:
```bash
ls /dev/tty*
# USB: /dev/ttyUSB0
# UART: /dev/ttyAMA0 or /dev/serial0
```

### Common baud rates:
- ArduPilot default telemetry: **57600**
- Some setups use: 115200

---

## Step 4 — Run the Server

```bash
python3 drone_server.py
```

You should see:
```
✓ Server ready. Open GCS in browser and connect.
  WebSocket : ws://YOUR_PI_IP:8765
  Camera    : http://YOUR_PI_IP:8080/?action=stream
```

### Find Pi IP address:
```bash
hostname -I
# e.g. 192.168.1.100
```

---

## Step 5 — Open GCS

1. Open `index.html` in any modern browser
2. Enter Pi IP address in the IP field
3. Click **CONNECT**
4. Video stream appears automatically
5. Use keyboard to control drone

---

## Keyboard Controls

| Key | Action |
|-----|--------|
| W | Pitch Forward |
| S | Pitch Backward |
| A | Roll Left |
| D | Roll Right |
| Q | Yaw Left |
| E | Yaw Right |
| ↑ | Throttle Up |
| ↓ | Throttle Down |
| T | Takeoff |
| L | Land |
| **SPACE** | **Emergency Stop** |

---

## Auto-start on Boot (systemd)

```bash
# Create service file
sudo nano /etc/systemd/system/drone-gcs.service
```

Paste:
```ini
[Unit]
Description=DroneOPS GCS Server
After=network.target

[Service]
ExecStart=/usr/bin/python3 /home/pi/drone_gcs/drone_server.py
WorkingDirectory=/home/pi/drone_gcs
Restart=always
User=pi

[Install]
WantedBy=multi-user.target
```

```bash
sudo systemctl enable drone-gcs
sudo systemctl start drone-gcs
sudo systemctl status drone-gcs
```

---

## ArduPilot Configuration

In Mission Planner / QGroundControl:
- Enable **MAVLink** on TELEM1 or TELEM2 at **57600 baud**
- Set `SERIAL1_BAUD = 57` (for 57600)
- Set `SERIAL1_PROTOCOL = 2` (MAVLink 2)

---

## Simulation Mode

If no flight controller is connected, the server runs in **simulation mode**:
- Telemetry is simulated
- RC commands are tracked internally
- Camera stream still works
- Perfect for testing GCS without hardware

---

## Troubleshooting

| Problem | Solution |
|---------|----------|
| Can't connect to WebSocket | Check Pi firewall: `sudo ufw allow 8765` |
| No video stream | Check camera: `vcgencmd get_camera` or `ls /dev/video*` |
| Serial permission denied | `sudo usermod -aG dialout pi && reboot` |
| MAVLink not connecting | Verify baud rate and port in CONFIG |
| `websockets` not found | `pip3 install websockets` |
