"""Momoo Mini robot settings. Edit HUB_URL, then run calibrate.py once."""

HUB_URL = "http://192.168.1.50:8765"      # printed by hub.py on your laptop

SERVO_PORT = "/dev/ttyUSB0"               # Waveshare Bus Servo Adapter (USB). Use /dev/serial0 for UART pins.
SERVO_BAUD = 1_000_000

# Joints come from robot_description.json (made by make_robot.py), so the robot always matches
# the design and the simulator: joint name -> (servo ID, direction +1/-1).
# Give each servo its ID with calibrate.py --set-id; `python3 calibrate.py --list` prints the table.
import json as _json
import math as _math
import os as _os

_DESC = _json.load(open(_os.path.join(_os.path.dirname(_os.path.abspath(__file__)), "robot_description.json")))
JOINTS = {j["name"]: (j["id"], j["dir"]) for j in _DESC["joints"]}
JOINT_RANGE = {j["name"]: tuple(j["range"]) for j in _DESC["joints"]}
OFFSETS_FILE = "offsets.json"             # written by calibrate.py (servo ticks at the standing pose)

_SV = _DESC["servo_info"]                  # SCS0009: 0..1023 over 300 degrees
TICKS_PER_RAD = (_SV["ticks"] - 1) / _math.radians(_SV["range_deg"])
# If calibrate.py --test shows a joint moving the wrong way, override it here, e.g.:
# JOINTS["L_knee"] = (JOINTS["L_knee"][0], -JOINTS["L_knee"][1])

# IMU (BNO085 on I2C). Mount it flat in the body, arrow (+X) pointing forward.
# If you mount it differently, set how its axes map to the robot's (X fwd, Y left, Z up).
IMU_AXES = ("x", "y", "z")
IMU_SIGNS = (+1, +1, +1)

# Display: 1.28" round GC9A01 on SPI0 (backlight on GPIO24; GPIO18 is used by I2S audio)
DISPLAY_SPI = dict(port=0, device=0, gpio_DC=25, gpio_RST=27)
DISPLAY_LIGHT = 24

# Audio (I2S mic INMP441 + amp MAX98357A via the googlevoicehat overlay)
MIC_RATE = 16000
LISTEN_THRESHOLD = 0.012                  # raise if it reacts to background noise
BORED_AFTER_S = 1200                      # act on its own after 20 min of quiet (each act costs an API call)
