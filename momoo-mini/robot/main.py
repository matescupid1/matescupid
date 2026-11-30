"""
Momoo Mini - main program on the Raspberry Pi Zero 2 W.

  * 50 Hz balance/motion loop running the current learned skill
  * listens; sends speech to the Hub; speaks the reply, shows the emotion, does the action
  * gets bored and does something by itself after a while
  * downloads new skills the Hub learned in the simulator
  * if it falls: tells the Hub ("I fell"), tries the getup skill if learned

Run:  python3 main.py          (setup_pi.sh installs it as a service that starts at boot)
"""
import base64
import os
import threading
import time

import numpy as np
import requests

import config
from hardware import IMU, Audio, Face, Servos
from policy_runner import Skill

SKILL_DIR = "skills"
WALK_CMDS = {"walk_forward": (0.08, 0, 0), "walk_backward": (-0.04, 0, 0), "turn_left": (0, 0, 0.35),
             "turn_right": (0, 0, -0.35), "step_left": (0, 0.03, 0), "step_right": (0, -0.03, 0)}


class Robot:
    def __init__(self):
        self.face = Face()
        self.audio = Audio()
        self.servos = Servos()
        self.imu = IMU()
        self.skills = {}
        self.load_skills()
        self.current = self.skills.get("stand")
        self.cmd = (0.0, 0.0, 0.0)
        self.action_until = 0.0
        for sk in self.skills.values():
            missing = set(sk.joints) - set(config.JOINTS)
            if missing:
                print(f"[skills] {sk.name} was trained for joints this robot lacks: {sorted(missing)} - re-export it")
        self.last_heard = time.time()
        self.fallen = False
        if self.current is None:
            print("No 'stand' skill yet - learn it in the simulator first (python learn.py stand).")

    # ------------------------------------------------------------ skills
    def load_skills(self):
        os.makedirs(SKILL_DIR, exist_ok=True)
        for n in os.listdir(SKILL_DIR):
            f = os.path.join(SKILL_DIR, n)
            if os.path.exists(os.path.join(f, "policy.onnx")):
                try:
                    self.skills[n] = Skill(f)
                except Exception as e:
                    print(f"[skills] could not load {n}: {e}")
        print("[skills] known:", ", ".join(sorted(self.skills)) or "none")

    def sync_skills(self):
        try:
            remote = requests.get(f"{config.HUB_URL}/skills", timeout=5).json()
        except Exception:
            return
        for name, stamp in remote.items():
            folder = os.path.join(SKILL_DIR, name)
            mark = os.path.join(folder, ".stamp")
            if os.path.exists(mark) and open(mark).read() == str(stamp):
                continue
            os.makedirs(folder, exist_ok=True)
            for fn in ("policy.onnx", "policy.json"):
                r = requests.get(f"{config.HUB_URL}/skills/{name}/{fn}", timeout=30)
                open(os.path.join(folder, fn), "wb").write(r.content)
            open(mark, "w").write(str(stamp))
            self.skills[name] = Skill(folder)
            print(f"[skills] new skill from the Hub: {name}")

    def do(self, action):
        if action in WALK_CMDS and "walk" in self.skills:
            self.switch("walk")
            self.cmd = WALK_CMDS[action]
            self.action_until = time.time() + 4.0
        elif action in ("stop", "stand", "none", "", None):
            if action != "none":
                self.switch("stand")
        elif action in self.skills:
            self.switch(action)
            m = self.skills[action].motion
            self.action_until = time.time() + (2 * m["T"] if m else 4.0)

    def switch(self, name):
        if name in self.skills and self.current is not self.skills[name]:
            prev = self.current
            self.current = self.skills[name]
            self.current.reset()
            if prev is not None:
                self.current.last_action = prev.last_action.copy()
            if name != "walk":
                self.cmd = (0.0, 0.0, 0.0)

    # ------------------------------------------------------------ loops
    def control_loop(self):
        order = None
        while True:
            t0 = time.time()
            sk = self.current
            if sk is not None:
                order = sk.joints
                g, w = self.imu.read()
                q, qd = self.servos.read(order)
                upright = -g[2]
                if upright < 0.5 and not self.fallen:
                    self.fallen = True
                    threading.Thread(target=self.on_fall, daemon=True).start()
                target = sk.step(g, w, q, qd, self.cmd)
                self.servos.command(target, order)
                if self.action_until and time.time() > self.action_until and sk.name not in ("stand", "getup"):
                    self.action_until = 0.0
                    self.switch("stand")
                if sk.name == "getup" and upright > 0.9 and sk.t > 2.0:
                    self.fallen = False
                    self.switch("stand")
            time.sleep(max(0.0, 0.02 - (time.time() - t0)))

    def on_fall(self):
        self.face.emotion = "surprised"
        if "getup" in self.skills:
            self.switch("getup")
        else:
            self.servos.relax()
        self.event("I fell down")

    def respond(self, d):
        self.face.emotion = d.get("emotion", "neutral")
        if d.get("say"):
            print(f"[momoo] {d['say']}")
        self.do(d.get("action"))
        mp3 = base64.b64decode(d.get("audio_mp3") or "")
        if mp3:
            self.face.talking = True
            self.audio.play_mp3(mp3)
            self.face.talking = False

    def event(self, what):
        try:
            d = requests.post(f"{config.HUB_URL}/event", data={"what": what}, timeout=60).json()
            self.respond(d)
        except Exception as e:
            print(f"[hub] not reachable ({e.__class__.__name__})")

    def talk_loop(self):
        while True:
            try:
                wav = self.audio.q.get(timeout=5)
            except Exception:
                if time.time() - self.last_heard > config.BORED_AFTER_S:
                    self.last_heard = time.time()
                    self.event("It has been quiet for a while. You may play, explore, practise or rest.")
                continue
            self.last_heard = time.time()
            self.face.emotion = "curious"
            try:
                d = requests.post(f"{config.HUB_URL}/hear", files={"audio": ("speech.wav", wav, "audio/wav")}, timeout=60).json()
                self.respond(d)
            except Exception as e:
                print(f"[hub] not reachable ({e.__class__.__name__})")
                self.face.emotion = "confused"

    def sync_loop(self):
        while True:
            self.sync_skills()
            time.sleep(60)


if __name__ == "__main__":
    r = Robot()
    r.sync_skills()
    if r.current is None:
        r.current = r.skills.get("stand")
    threading.Thread(target=r.talk_loop, daemon=True).start()
    threading.Thread(target=r.sync_loop, daemon=True).start()
    r.event("You just woke up.")
    try:
        r.control_loop()
    except KeyboardInterrupt:
        r.servos.relax()
