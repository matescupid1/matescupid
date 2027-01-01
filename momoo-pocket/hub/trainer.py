"""
Skill trainer (runs on the Hub laptop, in the background).

When Momoo Pocket decides to learn a new move, the Hub writes it to sim/skills/<name>.json
and queues it here. The trainer then runs the MuJoCo learning (sim/learn.py), exports the
result for the robot (sim/export_robot.py) and marks it ready; the robot downloads it on
its next sync.
"""
import json
import os
import queue
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.normpath(os.path.join(HERE, "..", "sim"))
STEPS = int(os.environ.get("MOMOO_SKILL_STEPS", "600000"))


class Trainer:
    def __init__(self):
        self.q = queue.Queue()
        self.status = {}          # name -> "queued" | "learning" | "ready" | "failed"
        for name in self.known():
            self.status[name] = "ready"
        threading.Thread(target=self._run, daemon=True).start()

    def known(self):
        runs = os.path.join(SIM, "runs")
        if not os.path.isdir(runs):
            return []
        return sorted(n for n in os.listdir(runs) if os.path.exists(os.path.join(runs, n, "policy.bin")))

    def learning(self):
        return [n for n, s in self.status.items() if s in ("queued", "learning")]

    def request(self, name, spec):
        if name in self.status and self.status[name] != "failed":
            return False
        os.makedirs(os.path.join(SIM, "skills"), exist_ok=True)
        with open(os.path.join(SIM, "skills", f"{name}.json"), "w") as f:
            json.dump(spec, f, indent=2)
        self.status[name] = "queued"
        self.q.put(name)
        print(f"[trainer] queued new move '{name}': {spec['desc']}")
        return True

    def _run(self):
        while True:
            name = self.q.get()
            self.status[name] = "learning"
            t0 = time.time()
            ok = subprocess.run([sys.executable, "learn.py", name, "--steps", str(STEPS)], cwd=SIM).returncode == 0
            ok = ok and subprocess.run([sys.executable, "export_robot.py", name], cwd=SIM).returncode == 0
            ok = ok and os.path.exists(os.path.join(SIM, "runs", name, "policy.bin"))
            self.status[name] = "ready" if ok else "failed"
            print(f"[trainer] '{name}' {'learned' if ok else 'FAILED'} in {(time.time() - t0) / 60:.1f} min")
