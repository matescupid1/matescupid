"""
Momoo Pocket Hub - runs on your laptop (Windows/Linux/macOS), same Wi-Fi as the robot.

    python hub.py                      (then open http://<laptop-ip>:8766 on your phone)
    python hub.py --chat               (talk to Momoo's brain by typing, no robot needed)

Keep the page open on the laptop with "Sound on": Momoo Pocket has no speaker, so its voice comes
from there. The robot sends what it hears; the Hub transcribes it, lets the toddler brain decide, speaks
the answer and tells the robot which face and move go with it. It also trains new moves in the
simulator and serves learned skills to the robot.
"""
import argparse
import html
import io
import os
import socket
import time
import wave

from brain import Brain, validate_move
from trainer import Trainer
import voice

brain = None
trainer = None
log = []
spoken = {"n": 0, "mp3": b""}            # the page plays this


def known_skills():
    """Skills to do on request. Getting up after a fall is not one: the robot decides that itself."""
    return [n for n in trainer.known() if not n.startswith(("getup_", "roll_"))] if trainer else []


def think(heard="", language="", event=None):
    d = brain.decide(heard, language, known_skills(), trainer.learning(), voice.voice_candidates(language), event)
    mv = validate_move(d.get("learn_move"), trainer.known() + trainer.learning())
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
    from fastapi import FastAPI, HTTPException, Request
    from fastapi.concurrency import run_in_threadpool
    from fastapi.responses import FileResponse, HTMLResponse, PlainTextResponse, Response

    app = FastAPI(title="Momoo Pocket Hub")

    def hear_pcm(pcm):
        buf = io.BytesIO()
        with wave.open(buf, "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(16000)
            w.writeframes(pcm[:len(pcm) // 2 * 2])
        text, lang = voice.transcribe(buf.getvalue())
        if not text:
            return "emotion=neutral\naction=none\n"
        print(f"[hub] heard ({lang}): {text}")
        d, mp3 = think(text, lang)
        if mp3:
            spoken.update(n=spoken["n"] + 1, mp3=mp3)
        return f"emotion={d.get('emotion', 'neutral')}\naction={d.get('action') or 'none'}\n"

    @app.post("/pocket/hear", response_class=PlainTextResponse)
    async def hear(req: Request):
        """Raw 16-bit mono 16 kHz audio from the robot -> plain 'key=value' lines it can read easily."""
        pcm = await req.body()
        if len(pcm) < 8000 or len(pcm) > 2_000_000:
            raise HTTPException(400, "audio too short or too long")
        return await run_in_threadpool(hear_pcm, pcm)

    @app.get("/pocket/skills", response_class=PlainTextResponse)
    def skills():
        return "".join(f"{n} {int(os.path.getmtime(skill_path(n)))}\n" for n in known_skills())

    @app.get("/pocket/skills/{name}")
    def skill_file(name: str):
        if name not in known_skills():
            raise HTTPException(404)
        return FileResponse(skill_path(name), media_type="application/octet-stream")

    @app.get("/voice")
    def voice_now():
        return {"n": spoken["n"]}

    @app.get("/voice.mp3")
    def voice_mp3():
        return Response(spoken["mp3"], media_type="audio/mpeg", headers={"Cache-Control": "no-store"})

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
<title>Momoo Pocket</title>
<style>body{{font-family:system-ui,sans-serif;margin:16px;max-width:900px;background:#fff6fa;color:#2a1f26}}
h1{{color:#c2407f}}section{{background:#fff;border-radius:10px;padding:12px 16px;margin:12px 0}}
table{{width:100%;border-collapse:collapse;font-size:14px}}td{{border-top:1px solid #f0dbe6;padding:4px}}</style>
<h1>Momoo Pocket</h1><p><button id=snd style="font:inherit;padding:10px 16px;border-radius:10px;border:0;background:#b8326f;color:#fff">Turn Momoo's voice on</button></p>
<div id=live><p>Age {brain.age_days():.1f} days · {m['turns']} conversations ·
voice {html.escape(m['voice'].get('name') or 'not chosen yet')} · words learned: {words}</p>
<section><h2>Personality</h2><ul>{traits}</ul></section>
<section><h2>Skills</h2><ul>{skills_html or '<li>none yet</li>'}</ul></section>
<section><h2>Latest conversation</h2><table>{rows}</table></section>
<section><h2>Memories</h2><ul>{mems or '<li>none yet</li>'}</ul></section></div>
<script>let n=-1;const a=new Audio();document.getElementById('snd').onclick=async e=>{{n=(await(await fetch('/voice')).json()).n;e.target.textContent='Voice is on - keep this page open';
setInterval(async()=>{{const j=await(await fetch('/voice')).json();if(j.n>n){{n=j.n;a.src='/voice.mp3?'+n;a.play()}}}},700)}};
setInterval(async()=>{{const d=new DOMParser().parseFromString(await(await fetch('/')).text(),'text/html');document.getElementById('live').innerHTML=d.getElementById('live').innerHTML}},8000)</script>"""

    return app


def skill_path(name):
    import trainer as t
    return os.path.join(t.SIM, "runs", name, "policy.bin")


def main():
    global brain, trainer
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8766)
    ap.add_argument("--chat", action="store_true", help="type to Momoo's brain (no robot, no microphone)")
    args = ap.parse_args()
    brain = Brain()
    trainer = Trainer()
    if args.chat:
        print("Talk to Momoo Pocket (Ctrl+C to quit). Moves it wants to learn are trained in the background.")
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
    print(f"Momoo Pocket Hub on http://{ip}:{args.port}  (type this address in Momoo's phone page: Set-up, step 4)")
    uvicorn.run(make_app(), host="0.0.0.0", port=args.port, log_level="warning")


if __name__ == "__main__":
    main()
