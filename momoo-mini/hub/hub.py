"""
Momoo Mini Hub - runs on your laptop (Windows/Linux/macOS), same Wi-Fi as the robot.

    python hub.py                      (then open http://<laptop-ip>:8765 on your phone)
    python hub.py --chat               (talk to Momoo's brain by typing, no robot needed)

The robot sends what it hears; the Hub transcribes it, lets the toddler brain decide,
turns the answer into speech, and returns everything. It also trains new moves in the
simulator and serves learned skills to the robot.
"""
import argparse
import base64
import html
import os
import socket
import time

from brain import Brain, validate_move
from trainer import Trainer
import voice

brain = None
trainer = None
log = []


def known_skills():
    return trainer.known() if trainer else []


def think(heard="", language="", event=None):
    d = brain.decide(heard, language, known_skills(), trainer.learning(), voice.voice_candidates(language), event)
    mv = validate_move(d.get("learn_move"), known_skills() + trainer.learning())
    if mv:
        trainer.request(*mv)
    audio = b""
    if d.get("say"):
        try:
            audio = voice.speak(d["say"], d.get("voice", ""), d.get("rate", 0), d.get("pitch", 0), d.get("language", "en"))
        except Exception as e:
            print(f"[hub] speech failed: {e}")
    log.append({"t": time.strftime("%H:%M:%S"), "heard": event or heard, "lang": language, **{k: d.get(k) for k in ("say", "emotion", "action", "thought")}})
    del log[:-50]
    return d, audio


def make_app():
    from fastapi import FastAPI, File, Form, UploadFile
    from fastapi.responses import FileResponse, HTMLResponse, JSONResponse

    app = FastAPI(title="Momoo Mini Hub")

    @app.post("/hear")
    async def hear(audio: UploadFile = File(...)):
        text, lang = voice.transcribe(await audio.read())
        if not text:
            return JSONResponse({"say": "", "emotion": "neutral", "action": "none", "audio_mp3": ""})
        print(f"[hub] heard ({lang}): {text}")
        d, mp3 = think(text, lang)
        return JSONResponse({**d, "heard": text, "audio_mp3": base64.b64encode(mp3).decode()})

    @app.post("/event")
    async def event(what: str = Form(...)):
        d, mp3 = think(event=what)
        return JSONResponse({**d, "audio_mp3": base64.b64encode(mp3).decode()})

    @app.get("/skills")
    def skills():
        out = {}
        for n in known_skills():
            p = os.path.join(trainer_sim(), "runs", n, "policy.onnx")
            out[n] = int(os.path.getmtime(p))
        return out

    @app.get("/skills/{name}/{fname}")
    def skill_file(name: str, fname: str):
        if fname not in ("policy.onnx", "policy.json") or name not in known_skills():
            return JSONResponse({"error": "unknown"}, status_code=404)
        return FileResponse(os.path.join(trainer_sim(), "runs", name, fname))

    @app.get("/", response_class=HTMLResponse)
    def dashboard():
        m = brain.mem
        rows = "".join(f"<tr><td>{html.escape(e['t'])}</td><td>{html.escape(str(e['heard']))}</td>"
                       f"<td>{html.escape(str(e.get('say') or ''))}</td><td>{html.escape(str(e.get('emotion')))}</td>"
                       f"<td>{html.escape(str(e.get('action')))}</td></tr>" for e in reversed(log))
        traits = "".join(f"<li>{html.escape(k)}: <meter value='{v}'></meter> {v:.2f}</li>" for k, v in m["traits"].items())
        skills_html = "".join(f"<li>{html.escape(n)} - {html.escape(s)}</li>" for n, s in sorted(trainer.status.items()))
        mems = "".join(f"<li>{html.escape(x)}</li>" for x in reversed(m["memories"][-30:]))
        words = ", ".join(f"{html.escape(k)}: {len(v)}" for k, v in m["words"].items()) or "none yet"
        return f"""<!doctype html><meta name=viewport content="width=device-width,initial-scale=1">
<meta http-equiv=refresh content=10><title>Momoo Mini</title>
<style>body{{font-family:system-ui,sans-serif;margin:16px;max-width:900px;background:#fff6fa;color:#2a1f26}}
h1{{color:#c2407f}}section{{background:#fff;border-radius:10px;padding:12px 16px;margin:12px 0}}
table{{width:100%;border-collapse:collapse;font-size:14px}}td{{border-top:1px solid #f0dbe6;padding:4px}}</style>
<h1>Momoo Mini</h1><p>Age {brain.age_days():.1f} days · {m['turns']} conversations ·
voice {html.escape(m['voice'].get('name') or 'not chosen yet')} · words learned: {words}</p>
<section><h2>Personality</h2><ul>{traits}</ul></section>
<section><h2>Skills</h2><ul>{skills_html or '<li>none yet</li>'}</ul></section>
<section><h2>Latest conversation</h2><table>{rows}</table></section>
<section><h2>Memories</h2><ul>{mems or '<li>none yet</li>'}</ul></section>"""

    return app


def trainer_sim():
    import trainer as t
    return t.SIM


def main():
    global brain, trainer
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--chat", action="store_true", help="type to Momoo's brain (no robot, no microphone)")
    args = ap.parse_args()
    brain = Brain()
    trainer = Trainer()
    if args.chat:
        print("Talk to Momoo Mini (Ctrl+C to quit). Moves it wants to learn are trained in the background.")
        while True:
            heard = input("you> ").strip()
            if not heard:
                continue
            d, mp3 = think(heard, "")
            print(f"momoo [{d['emotion']}, {d['action']}, voice {d['voice']}]> {d['say']}")
            if mp3:
                with open("last_reply.mp3", "wb") as f:
                    f.write(mp3)
        return
    import uvicorn
    ip = socket.gethostbyname(socket.gethostname())
    print(f"Momoo Mini Hub on http://{ip}:{args.port}  (put this address in the robot's config.py)")
    uvicorn.run(make_app(), host="0.0.0.0", port=args.port, log_level="warning")


if __name__ == "__main__":
    main()
