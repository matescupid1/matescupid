"""Momoo Mini robot settings. Edit HUB_URL, then run calibrate.py once."""

HUB_URL = "http://192.168.1.50:8765"      # printed by hub.py on your laptop

SERVO_PORT = "/dev/ttyUSB0"               # Waveshare Bus Servo Adapter (USB). Use /dev/serial0 for UART pins.
SERVO_BAUD = 1_000_000

# joint: servo ID (set with calibrate.py --set-id), direction (+1/-1).
# Order and names must match the simulator.
JOINTS = {
    "neck_yaw":    (1, +1),
    "neck_pitch":  (2, +1),
    "R_hip_roll":  (3, +1),
    "R_hip_pitch": (4, +1),
    "R_knee":      (5, +1),
    "R_ankle":     (6, +1),
    "L_hip_roll":  (7, +1),
    "L_hip_pitch": (8, +1),
    "L_knee":      (9, +1),
    "L_ankle":     (10, +1),
}
OFFSETS_FILE = "offsets.json"             # written by calibrate.py (servo ticks at the standing pose)

# SCS0009: 0..1023 over 300 degrees
TICKS_PER_RAD = 1023 / (300 / 180 * 3.141592653589793)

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
