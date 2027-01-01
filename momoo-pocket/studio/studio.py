"""
Momoo Studio - one window for everything: add animations (Mixamo FBX / BVH), train skills,
watch them learn live, test them, and export them for the robot.

    python studio.py            then open http://localhost:8771 (opens by itself)

Runs the same scripts you could run by hand in ../sim (import_motion.py, learn.py,
export_robot.py, evaluate.py, watch.py, preview.py).
"""
import collections
import json
import os
import platform
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
import urllib.request
import uuid
import webbrowser

from fastapi import FastAPI, File, Form, HTTPException, UploadFile
from fastapi.responses import FileResponse, HTMLResponse, StreamingResponse
from pydantic import BaseModel
import uvicorn

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.normpath(os.path.join(HERE, "..", "sim"))
sys.path.insert(0, SIM)
import skills as skill_lib                     # noqa: E402  (reads skills/*.json every call)
from import_motion import find_blender         # noqa: E402

PY = sys.executable
WINDOWS = platform.system() == "Windows"
PORT = int(os.environ.get("MOMOO_STUDIO_PORT", "8771"))
PREVIEW = os.path.join(SIM, "runs", "_preview.jpg")
PROGRESS = re.compile(r"([\d,]+) / ([\d,]+) steps\s+\|\s+(\d+) steps/s\s+\|\s+~\s*([-\d.]+) min left\s+\|\s+"
                      r"reward\s+([-\d.]+)\s+episode length\s+(\d+)")
BUILTIN = ("stand", "walk")

lock = threading.RLock()
activity = collections.deque(maxlen=200)       # what happened, newest last
train_queue = []                               # [{skill, steps, retrain}]
job = None                                     # the running training job
busy = {}                                      # skill -> "testing" / "exporting" / "importing"
procs = {"preview": None, "watch": []}
preview_info = {"skill": None, "mode": None}
results = {}                                   # skill -> last test result text


def log(msg):
    with lock:
        activity.append(f"{time.strftime('%H:%M:%S')}  {msg}")


def popen(args, **kw):
    """Start a script in ../sim with its own process group (so Stop also ends its workers)."""
    flags = dict(creationflags=subprocess.CREATE_NEW_PROCESS_GROUP) if WINDOWS else dict(start_new_session=True)
    env = dict(os.environ, PYTHONUNBUFFERED="1", PYTHONWARNINGS="ignore")
    return subprocess.Popen([PY, "-u", *args], cwd=SIM, env=env, **flags, **kw)


def kill(p):
    if p is None or p.poll() is not None:
        return
    try:
        if WINDOWS:
            subprocess.run(["taskkill", "/PID", str(p.pid), "/T", "/F"], capture_output=True)
        else:
            os.killpg(p.pid, signal.SIGTERM)
    except Exception:
        p.kill()


def run_quick(args, timeout=900):
    """Run a short script, return (ok, output)."""
    p = popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        out, _ = p.communicate(timeout=timeout)
    except subprocess.TimeoutExpired:
        kill(p)
        return False, "timed out"
    return p.returncode == 0, out


def clean(out):
    keep = [l for l in out.splitlines() if l.strip() and "Warning" not in l and "warn(" not in l]
    return "\n".join(keep[-40:])


# --------------------------------------------------------------------------- training worker
def trainer():
    global job
    while True:
        with lock:
            nxt = train_queue.pop(0) if train_queue and job is None else None
        if nxt is None:
            time.sleep(0.5)
            continue
        sk = nxt["skill"]
        args = ["learn.py", sk] + (["--steps", str(nxt["steps"])] if nxt["steps"] else []) + (
            ["--retrain"] if nxt["retrain"] else [])
        p = popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        with lock:
            job = dict(skill=sk, proc=p, started=time.time(), lines=collections.deque(maxlen=300),
                       progress=None, history=[], stopped=False)
        log(f"training '{sk}' started")
        for line in p.stdout:
            line = line.rstrip()
            if not line or "Warning" in line or "warn(" in line:
                continue
            with lock:
                job["lines"].append(line)
                mt = PROGRESS.search(line)
                if mt:
                    done, total = int(mt[1].replace(",", "")), int(mt[2].replace(",", ""))
                    job["progress"] = dict(done=done, total=total, rate=int(mt[3]), eta_min=float(mt[4]),
                                           reward=float(mt[5]), ep_len=int(mt[6]))
                    job["history"].append([done, float(mt[5]), int(mt[6])])
        p.wait()
        stopped = job["stopped"]
        if p.returncode == 0 and not stopped and os.path.exists(os.path.join(SIM, "runs", sk, "final.zip")):
            log(f"'{sk}' learned - exporting it for the robot")
            ok, out = run_quick(["export_robot.py", sk])
            log(f"'{sk}' ready for the robot" if ok else f"export of '{sk}' failed:\n{clean(out)}")
        elif stopped:
            log(f"training '{sk}' stopped - progress kept, press Train to continue")
        else:
            log(f"training '{sk}' ended with an error - see the training log")
        with lock:
            job["ended"] = time.time()
            job["proc"] = None
            last = job
            job = None
            last_jobs[sk] = {k: v for k, v in last.items() if k != "proc"}


last_jobs = {}


# --------------------------------------------------------------------------- helpers
def skill_status(name):
    d = os.path.join(SIM, "runs", name)
    st = "new"
    if os.path.exists(os.path.join(d, "latest.zip")):
        st = "in progress"
    if os.path.exists(os.path.join(d, "final.zip")):
        st = "learned"
    with lock:
        if job and job["skill"] == name:
            st = "training"
        elif any(q["skill"] == name for q in train_queue):
            st = "queued"
    return st


def skill_list():
    out = []
    for name, s in skill_lib.all_skills().items():
        kind = "built-in" if name in BUILTIN else ("animation" if os.path.exists(
            os.path.join(SIM, "skills", name + ".json")) else "motion")
        src = None
        if kind == "animation":
            try:
                src = json.load(open(os.path.join(SIM, "skills", name + ".json"))).get("source")
            except Exception:
                pass
        out.append(dict(name=name, desc=s.get("desc", ""), kind=kind, status=skill_status(name),
                        robot_ready=os.path.exists(os.path.join(SIM, "runs", name, "policy.bin")),
                        speed=(s.get("cmd") or [None])[0], source=src,
                        video=os.path.exists(os.path.join(SIM, f"{name}_eval.mp4")),
                        busy=busy.get(name), result=results.get(name)))
    return out


def safe_name(n):
    n = re.sub(r"[^a-z0-9_]+", "_", n.strip().lower()).strip("_")
    if not n:
        raise HTTPException(400, "give the skill a name (letters and numbers)")
    return n[:32]


def background(skill, what, fn):
    def go():
        with lock:
            busy[skill] = what
        try:
            fn()
        finally:
            with lock:
                busy.pop(skill, None)
    threading.Thread(target=go, daemon=True).start()


# --------------------------------------------------------------------------- web app
app = FastAPI(title="Momoo Studio")


@app.get("/", response_class=HTMLResponse)
def index():
    return open(os.path.join(HERE, "index.html"), encoding="utf-8").read()


@app.get("/api/state")
def state():
    with lock:
        j = None
        if job:
            j = {k: (list(v) if isinstance(v, collections.deque) else v) for k, v in job.items() if k != "proc"}
            j["running"] = True
        pv = dict(preview_info, status=None)
    try:
        pv["status"] = open(PREVIEW + ".txt").read() if pv["skill"] else None
    except OSError:
        pass
    return dict(skills=skill_list(), job=j, queue=list(train_queue), activity=list(activity)[-60:],
                last_jobs={k: dict(v, lines=list(v["lines"])[-60:]) for k, v in last_jobs.items()},
                preview=pv, blender=find_blender(quiet=True), cpus=os.cpu_count())


class TrainReq(BaseModel):
    skill: str
    steps: int | None = None
    retrain: bool = False


@app.post("/api/train")
def train(r: TrainReq):
    if r.skill not in skill_lib.all_skills():
        raise HTTPException(404, "unknown skill")
    with lock:
        if (job and job["skill"] == r.skill) or any(q["skill"] == r.skill for q in train_queue):
            raise HTTPException(409, f"'{r.skill}' is already training or queued")
        train_queue.append(dict(skill=r.skill, steps=r.steps, retrain=r.retrain))
        pos = len(train_queue) + (1 if job else 0)
    log(f"'{r.skill}' added to training" + (f" (#{pos} in line)" if pos > 1 else ""))
    return {"ok": True}


@app.post("/api/stop")
def stop():
    with lock:
        if not job:
            return {"ok": False}
        job["stopped"] = True
        p = job["proc"]
    kill(p)
    return {"ok": True}


@app.post("/api/unqueue/{skill}")
def unqueue(skill: str):
    with lock:
        train_queue[:] = [q for q in train_queue if q["skill"] != skill]
    return {"ok": True}


@app.post("/api/test/{skill}")
def test(skill: str):
    if skill in busy:
        raise HTTPException(409, "busy")

    def go():
        log(f"testing '{skill}' (10 tries with random pushes)...")
        ok, out = run_quick(["evaluate.py", skill], timeout=1800)
        line = [l for l in out.splitlines() if l.startswith(skill + ":")]
        results[skill] = line[-1].split(":", 1)[1].strip() if ok and line else "test failed: " + clean(out)[-300:]
        log(f"test '{skill}': {results[skill]}")
    background(skill, "testing", go)
    return {"ok": True}


@app.post("/api/export/{skill}")
def export(skill: str):
    def go():
        ok, out = run_quick(["export_robot.py", skill])
        log(f"'{skill}' exported for the robot (runs/{skill}/policy.bin)" if ok else f"export failed:\n{clean(out)}")
    background(skill, "exporting", go)
    return {"ok": True}


class SendReq(BaseModel):
    address: str = "momoo.local"


@app.post("/api/send/{skill}")
def send(skill: str, r: SendReq):
    """Put a learned skill on the robot over Wi-Fi."""
    path = os.path.join(SIM, "runs", os.path.basename(skill), "policy.bin")
    if skill not in skill_lib.all_skills() or not os.path.exists(path):
        raise HTTPException(400, "train it first - it is packed for the robot when training ends")
    host = re.sub(r"^https?://", "", r.address.strip()).strip("/")
    if not re.fullmatch(r"[A-Za-z0-9.-]+(:\d+)?", host):
        raise HTTPException(400, "type the robot's address, for example momoo.local or 192.168.4.1")
    mark = uuid.uuid4().hex
    body = (f'--{mark}\r\nContent-Disposition: form-data; name="f"; filename="{skill}.bin"\r\n'
            "Content-Type: application/octet-stream\r\n\r\n").encode() + open(path, "rb").read() + f"\r\n--{mark}--\r\n".encode()
    req = urllib.request.Request(f"http://{host}/skill", body, {"Content-Type": f"multipart/form-data; boundary={mark}"})
    try:
        with urllib.request.urlopen(req, timeout=20) as res:
            msg = res.read().decode()[:80]
    except Exception as e:
        log(f"could not send '{skill}' to {host}: {e}")
        raise HTTPException(502, f"could not reach Momoo at {host}. Is this computer on the same Wi-Fi?")
    log(f"Momoo {msg}")
    return {"ok": True}


@app.post("/api/import")
async def import_clip(file: UploadFile = File(...), name: str = Form(...), scale: float = Form(0.5),
                      speed: str = Form(""), once: bool = Form(False)):
    name = safe_name(name)
    if name in BUILTIN or name in skill_lib.MOTIONS:
        raise HTTPException(400, f"'{name}' is a built-in skill - pick another name")
    ext = os.path.splitext(file.filename or "")[1].lower()
    if ext not in (".fbx", ".bvh"):
        raise HTTPException(400, "upload an .fbx (Mixamo) or .bvh file")
    if ext == ".fbx" and not find_blender(quiet=True):
        raise HTTPException(400, "FBX files need Blender installed (free, blender.org) - or upload a .bvh")
    os.makedirs(os.path.join(SIM, "clips"), exist_ok=True)
    clip = os.path.join("clips", f"{name}{ext}")
    with open(os.path.join(SIM, clip), "wb") as f:
        shutil.copyfileobj(file.file, f)
    args = ["import_motion.py", clip, name, "--scale", str(scale), "--desc", f"{name} (from {file.filename})"]
    if speed.strip():
        args += ["--speed", str(float(speed))]
    if once:
        args += ["--once"]
    log(f"importing {file.filename} as '{name}'...")
    ok, out = await _to_thread(run_quick, args)
    log(f"'{name}' imported - press Train" if ok else f"import of {file.filename} failed")
    return {"ok": ok, "name": name, "output": clean(out)}


async def _to_thread(fn, *a):
    import asyncio
    return await asyncio.to_thread(fn, *a)


@app.delete("/api/skill/{skill}")
def delete(skill: str):
    path = os.path.join(SIM, "skills", skill + ".json")
    if not os.path.exists(path):
        raise HTTPException(400, "only skills made from animations can be deleted")
    with lock:
        if job and job["skill"] == skill:
            raise HTTPException(409, "stop its training first")
        train_queue[:] = [q for q in train_queue if q["skill"] != skill]
    if preview_info["skill"] == skill:
        set_preview(PreviewReq(skill=None))
    os.remove(path)
    shutil.rmtree(os.path.join(SIM, "runs", skill), ignore_errors=True)
    log(f"'{skill}' deleted (its clip stays in sim/clips)")
    return {"ok": True}


class PreviewReq(BaseModel):
    skill: str | None = None
    mode: str = "live"


@app.post("/api/preview")
def set_preview(r: PreviewReq):
    kill(procs["preview"])
    procs["preview"] = None
    for f in (PREVIEW, PREVIEW + ".txt"):
        try:
            os.remove(f)
        except OSError:
            pass
    preview_info.update(skill=r.skill, mode=r.mode)
    if r.skill:
        if r.mode == "reference" and r.skill in BUILTIN:
            raise HTTPException(400, "built-in skills have no target animation")
        os.makedirs(os.path.dirname(PREVIEW), exist_ok=True)
        procs["preview"] = popen(["preview.py", r.skill, r.mode, PREVIEW],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return {"ok": True}


@app.get("/api/stream")
def stream():
    def frames():
        last = None
        idle = 0
        while idle < 600:                              # stop after ~30 s without frames
            try:
                st = os.stat(PREVIEW)
                if st.st_mtime_ns != last:
                    last = st.st_mtime_ns
                    data = open(PREVIEW, "rb").read()
                    idle = 0
                    yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + data + b"\r\n"
            except OSError:
                idle += 1
            time.sleep(0.04)
    return StreamingResponse(frames(), media_type="multipart/x-mixed-replace; boundary=frame")


@app.post("/api/window/{skill}")
def window(skill: str):
    """Open the interactive 3D window (arrow keys, push with the mouse)."""
    flags = dict(creationflags=subprocess.CREATE_NEW_CONSOLE) if WINDOWS else {}
    procs["watch"].append(subprocess.Popen([PY, "watch.py", skill], cwd=SIM, **flags))
    log(f"3D window opened for '{skill}'")
    return {"ok": True}


@app.get("/media/{name}")
def media(name: str):
    path = os.path.join(SIM, os.path.basename(name))
    if not name.endswith(".mp4") or not os.path.exists(path):
        raise HTTPException(404)
    return FileResponse(path, media_type="video/mp4", headers={"Cache-Control": "no-store"})


def main():
    threading.Thread(target=trainer, daemon=True).start()
    log("Momoo Studio started")
    url = f"http://localhost:{PORT}"
    print(f"\n  Momoo Studio:  {url}\n  (keep this window open; close it to quit)\n")
    if "--no-browser" not in sys.argv:
        threading.Timer(1.5, lambda: webbrowser.open(url)).start()
    try:
        uvicorn.run(app, host="127.0.0.1", port=PORT, log_level="warning")
    finally:
        with lock:
            if job:
                job["stopped"] = True
                kill(job["proc"])
        kill(procs["preview"])


if __name__ == "__main__":
    main()
