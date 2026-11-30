# Momoo Mini

A ~24 cm, 3D-printed walking and talking desk robot that learns like a toddler.
10 Feetech SCS0009 micro servos, a Raspberry Pi Zero 2 W, a round screen face, and a
"Hub" program on your laptop that hears, speaks, remembers, develops a personality and
trains new moves in a physics simulator.

![Momoo Mini](renders/momoo_mini_design.png)

## How it fits together

```
 Robot (Pi Zero 2 W)                         Hub (your laptop, same Wi-Fi)
 ─────────────────────                       ──────────────────────────────
 50 Hz balance + motion  ◄── skills (ONNX) ── simulator training (MuJoCo + PPO)
 microphone ── speech ──────────────────────► hearing (faster-whisper, any language)
 round screen face ◄── emotion ─┐             toddler brain (Claude): memory, personality,
 speaker ◄─────────── voice ────┴──────────── voice choice, actions, new moves to learn
 IMU (balance sensor)                         voice (edge-tts) · phone dashboard :8765
```

## Folders

| Folder | What |
|---|---|
| `print/` | 13 STL files laid flat for printing (Bambu Lab A1) |
| `cad/` | Parametric CAD (CadQuery) - change sizes and regenerate |
| `sim/` | MuJoCo model + skill learning (`learn.py`, `play.py`, `record.py`, `export_onnx.py`) |
| `hub/` | Laptop program: hearing, voice, toddler brain, trainer, dashboard |
| `robot/` | Raspberry Pi program: servos, IMU, face, audio, skill runner, calibration |
| `renders/` | Pictures and a 3D model of the assembly |

## Quick start

1. **Print** everything in `print/` (see the print table in the guide).
2. **Train** on the laptop: double-click `START_TRAINING.bat` (stand, walk, motions, getup).
3. **Hub**: double-click `START_HUB.bat` (asks for a Claude API key once).
4. **Robot**: flash Raspberry Pi OS Lite 64-bit, copy `robot/` to the Pi, run `bash setup_pi.sh`,
   set `HUB_URL` in `config.py`, then `calibrate.py` (IDs, zero pose, test).
5. Switch on. Momoo Mini wakes up, says hello, and starts learning.

The full step-by-step guide, parts list and wiring are in the project guide page.

## Status

| Part | State |
|---|---|
| CAD | All parts fit-checked against the servo model (no overlaps) |
| Simulation | Model built from the real parts; stand learned; walking training included |
| Hub | Tested offline (brain request/JSON, memory, move queue, dashboard) |
| Robot code | Written to the parts' datasheets; **not yet tested on real hardware** |
