"""
Momoo Mini hardware: servos, IMU, round screen face, microphone and speaker.
Each part degrades gracefully: if something is not connected, the robot still runs
and prints what is missing.
"""
import io
import json
import math
import os
import queue
import subprocess
import threading
import time
import wave

import numpy as np

import config


# ---------------------------------------------------------------- servos
class Servos:
    def __init__(self):
        from scs_bus import SCSBus
        self.bus = SCSBus(config.SERVO_PORT, config.SERVO_BAUD)
        self.names = list(config.JOINTS)
        self.offsets = json.load(open(config.OFFSETS_FILE)) if os.path.exists(config.OFFSETS_FILE) else {}
        if not self.offsets:
            print("[servos] no offsets.json yet - run calibrate.py; assuming 511 = standing pose")
        self.last_q = None
        self.last_t = None
        self.qd = np.zeros(len(self.names))

    def _tick(self, name, rad):
        sid, d = config.JOINTS[name]
        return self.offsets.get(name, 511) + d * rad * config.TICKS_PER_RAD

    def command(self, targets, order):
        self.bus.sync_goal({config.JOINTS[n][0]: self._tick(n, targets[i]) for i, n in enumerate(order)})

    def read(self, order):
        q = np.zeros(len(order))
        for i, n in enumerate(order):
            sid, d = config.JOINTS[n]
            p = self.bus.read_pos(sid)
            if p is not None:
                q[i] = (p - self.offsets.get(n, 511)) / (d * config.TICKS_PER_RAD)
            elif self.last_q is not None:
                q[i] = self.last_q[i]
        now = time.time()
        if self.last_q is not None and now > self.last_t:
            self.qd = 0.5 * self.qd + 0.5 * (q - self.last_q) / (now - self.last_t)
        self.last_q, self.last_t = q, now
        return q, self.qd

    def relax(self):
        for n in self.names:
            self.bus.torque(config.JOINTS[n][0], False)


# ---------------------------------------------------------------- IMU
class IMU:
    """BNO085 on I2C. Returns gravity direction and angular rate in the robot body frame."""

    def __init__(self):
        import board
        import busio
        from adafruit_bno08x import BNO_REPORT_GAME_ROTATION_VECTOR, BNO_REPORT_GYROSCOPE
        from adafruit_bno08x.i2c import BNO08X_I2C
        self.dev = BNO08X_I2C(busio.I2C(board.SCL, board.SDA, frequency=400000))
        self.dev.enable_feature(BNO_REPORT_GAME_ROTATION_VECTOR)
        self.dev.enable_feature(BNO_REPORT_GYROSCOPE)
        idx = {"x": 0, "y": 1, "z": 2}
        self.map = [idx[a] for a in config.IMU_AXES]
        self.sign = np.array(config.IMU_SIGNS, dtype=float)

    def _remap(self, v):
        v = np.asarray(v, dtype=float)
        return v[self.map] * self.sign

    def read(self):
        x, y, z, w = self.dev.game_quaternion
        # rotation matrix body->world, then gravity (0,0,-1) expressed in the body frame
        R = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ])
        g = self._remap(R.T @ np.array([0.0, 0.0, -1.0]))
        w_body = self._remap(self.dev.gyro)
        return g, w_body


# ---------------------------------------------------------------- face
class Face:
    """Animated eyes on the 1.28" round GC9A01 screen (240x240)."""
    STYLES = {   # emotion: (eye height factor, pupil dx, mouth curve, colour)
        "happy": (0.55, 0, 1, (255, 120, 190)), "excited": (1.0, 0, 1, (255, 90, 170)),
        "curious": (0.9, 10, 0, (140, 200, 255)), "sleepy": (0.18, 0, 0, (180, 160, 200)),
        "sad": (0.6, 0, -1, (120, 150, 255)), "surprised": (1.15, 0, 0, (255, 230, 120)),
        "shy": (0.5, -12, 0, (255, 160, 200)), "proud": (0.5, 0, 1, (255, 200, 90)),
        "confused": (0.8, 8, -1, (200, 180, 255)), "neutral": (0.8, 0, 0, (255, 255, 255)),
    }

    def __init__(self):
        self.emotion = "neutral"
        self.talking = False
        self.dev = None
        try:
            from luma.core.interface.serial import spi
            from luma.lcd.device import gc9a01
            self.dev = gc9a01(spi(**config.DISPLAY_SPI), width=240, height=240, gpio_LIGHT=config.DISPLAY_LIGHT)
        except Exception as e:
            print(f"[face] screen not available ({e}); face disabled")
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        from PIL import Image, ImageDraw
        t0 = time.time()
        while self.dev:
            t = time.time() - t0
            eh, dx, mouth, col = self.STYLES.get(self.emotion, self.STYLES["neutral"])
            blink = 0.1 if (t % 4.0) < 0.12 else 1.0
            img = Image.new("RGB", (240, 240), (20, 8, 16))
            d = ImageDraw.Draw(img)
            h = 70 * eh * blink
            for cx in (80, 160):
                d.rounded_rectangle([cx - 24 + dx, 105 - h / 2, cx + 24 + dx, 105 + h / 2], radius=22, fill=col)
            mo = 6 + (6 * abs(math.sin(t * 14)) if self.talking else 0)
            if mouth > 0:
                d.arc([95, 140 - mo, 145, 170 + mo], 20, 160, fill=col, width=5)
            elif mouth < 0:
                d.arc([95, 160, 145, 190], 200, 340, fill=col, width=5)
            else:
                d.ellipse([112, 160 - mo / 2, 128, 166 + mo / 2], outline=col, width=4)
            self.dev.display(img)
            time.sleep(0.05)


# ---------------------------------------------------------------- audio
class Audio:
    """Listens for speech (simple loudness detector) and plays MP3 replies."""

    def __init__(self):
        self.q = queue.Queue()
        self.speaking = False
        self.ok = True
        try:
            import sounddevice  # noqa: F401
        except Exception as e:
            print(f"[audio] microphone not available ({e})")
            self.ok = False
            return
        threading.Thread(target=self._listen, daemon=True).start()

    def _listen(self):
        import sounddevice as sd
        rate, block = config.MIC_RATE, 480
        buf, voiced, silent = [], 0, 0
        with sd.InputStream(samplerate=rate, channels=1, dtype="float32", blocksize=block) as stream:
            while True:
                x, _ = stream.read(block)
                if self.speaking:
                    buf, voiced, silent = [], 0, 0
                    continue
                loud = float(np.sqrt(np.mean(x ** 2))) > config.LISTEN_THRESHOLD
                if loud or voiced:
                    buf.append(x.copy())
                    voiced += loud
                    silent = 0 if loud else silent + 1
                    if silent > 25 or len(buf) > rate * 12 // block:          # 0.75 s pause or 12 s max
                        if voiced > 8:
                            self.q.put(self._wav(np.concatenate(buf), rate))
                        buf, voiced, silent = [], 0, 0

    @staticmethod
    def _wav(x, rate):
        out = io.BytesIO()
        with wave.open(out, "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(rate)
            w.writeframes((np.clip(x[:, 0], -1, 1) * 32767).astype("<i2").tobytes())
        return out.getvalue()

    def play_mp3(self, mp3):
        if not mp3:
            return
        self.speaking = True
        try:
            subprocess.run(["mpg123", "-q", "-"], input=mp3, check=False)
        finally:
            time.sleep(0.2)
            self.speaking = False
