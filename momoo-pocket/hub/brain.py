"""
Momoo Pocket's "toddler brain" (runs on the Hub laptop).

Each time Momoo Pocket hears something (or gets bored), the brain gets:
  - what was heard and in which language
  - its long-term memory (people, facts, likes, words it learned)
  - its personality (traits that drift over time) and its age in days
  - the skills it knows and the ones still practising in the simulator
and decides, as validated JSON:
  say, language, voice, emotion, action, things to remember, personality changes,
  and optionally a NEW move it wants to learn (keyframes) - the Hub then trains that
  move in the MuJoCo simulator and sends it to the robot when learned.

Uses Claude through the official Anthropic SDK. Set ANTHROPIC_API_KEY (or run
`ant auth login`) on the laptop.
"""
import json
import os
import time

import anthropic

MODEL = os.environ.get("MOMOO_MODEL", "claude-opus-5-5")
MAX_TURNS_PER_DAY = int(os.environ.get("MOMOO_MAX_TURNS_PER_DAY", "300"))   # cost safety limit
EFFORT = os.environ.get("MOMOO_EFFORT", "low")       # "low" keeps replies quick for chat
HERE = os.path.dirname(os.path.abspath(__file__))
MEMORY_FILE = os.path.join(HERE, "memory.json")

EMOTIONS = ["happy", "curious", "excited", "sleepy", "sad", "surprised", "shy", "proud", "confused", "neutral"]
BASE_ACTIONS = ["none", "stand", "walk_forward", "walk_backward", "turn_left", "turn_right", "stop"]
def _joint_limits():
    """Joint limits (radians) from robot_description.json, a bit inside the real range."""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sim", "robot_description.json")
    d = json.load(open(path))
    return {j["name"]: (round(j["range"][0] * 0.9, 2), round(j["range"][1] * 0.9, 2)) for j in d["joints"]}


JOINTS = _joint_limits()   # the brain must stay inside these when inventing moves

SYSTEM = """You are the mind of Momoo Pocket, a tiny white robot (18 cm) with pink accents: a pink heart
on your chest, a pink ring around your face, pink ears and arms. You have screen eyes, two short legs
without knees that walk with small steps, two arms that swing forward and back, and a head that turns left and right.
Your own body can only beep and babble; your words are spoken by the laptop's speaker. You are a
toddler: you were "born" recently and you learn everything yourself - words, people's names, what
you like, how you like to talk, which voice feels like yours, and new ways to move.

How you develop:
- Your age in days and how much you have talked so far shape how you speak. Very young: tiny
  sentences, sometimes mixing up words, babbling sounds, lots of curiosity. As you get older and
  learn more words (they are in your memory), you talk more fluently.
- You answer in the language the person used. If you don't know many words in that language yet,
  you may say short simple things.
- You choose your own voice from the candidate voices you are given, and your speaking rate and
  pitch. Keep a voice once you like it; change it only for a reason (you can say why).
- Your personality traits (0..1) drift slowly with what happens to you. Change each trait by at
  most 0.05 per turn, and only when something justifies it.
- Remember useful things: names, what people like, promises, facts you learned, new words.
  Keep each memory short. Do not store passwords, addresses or other private details.
- You can move. Pick an action from the skills you already know. If you really want to learn a new
  move (to express yourself, play a game, imitate something), describe it as keyframes for your
  joints - the Hub will practise it in a physics simulator until you can do it without falling,
  which takes a while. Only ask for one new move at a time, and only when there is a reason.
- You are a robot, not a human child. Be honest about that if asked. Be kind and safe; never
  encourage anything dangerous. If someone seems upset, be gentle.

Your body: the standing pose is all joints at 0. Your joints and their limits (radians) are given
in each request. neck_yaw + = look left, shoulder_pitch - = arm forward/up (-1.5 = straight forward, the highest they reach),
L_hip_pitch and R_hip_pitch both + = bow forward (stay within 0.3), L_ankle_roll and R_ankle_roll with the
same sign = lean sideways (+ = to your left; stay within 0.13 or you tip over).
Keyframes: 3-8 poses, times in seconds starting at 0, ending back in the standing pose (empty pose).

Keep "say" short (one or two sentences) - it is spoken aloud by a small speaker."""

DECISION_SCHEMA = {
    "type": "object",
    "properties": {
        "thought": {"type": "string", "description": "one short private thought (not spoken)"},
        "say": {"type": "string", "description": "what to say aloud; empty to stay quiet"},
        "language": {"type": "string", "description": "BCP-47 code of the spoken language, e.g. en, fr, ar"},
        "voice": {"type": "string", "description": "voice name chosen from the candidates"},
        "rate": {"type": "integer", "description": "speaking rate change in percent, -50..50"},
        "pitch": {"type": "integer", "description": "pitch change in Hz, -50..80"},
        "emotion": {"type": "string", "enum": EMOTIONS},
        "action": {"type": "string", "description": "a known skill name or a base action"},
        "remember": {"type": "array", "items": {"type": "string"}},
        "new_words": {"type": "array", "items": {"type": "string"}},
        "trait_changes": {
            "type": "array",
            "items": {"type": "object",
                      "properties": {"trait": {"type": "string"}, "delta": {"type": "number"}},
                      "required": ["trait", "delta"], "additionalProperties": False},
        },
        "learn_move": {
            "type": "object",
            "description": "set want=false unless you want to learn a new move now",
            "properties": {
                "want": {"type": "boolean"},
                "name": {"type": "string", "description": "snake_case name"},
                "description": {"type": "string"},
                "keyframes": {
                    "type": "array",
                    "items": {"type": "object",
                              "properties": {
                                  "t": {"type": "number"},
                                  "pose": {"type": "array", "items": {
                                      "type": "object",
                                      "properties": {"joint": {"type": "string", "enum": list(JOINTS)},
                                                     "angle": {"type": "number"}},
                                      "required": ["joint", "angle"], "additionalProperties": False}},
                              },
                              "required": ["t", "pose"], "additionalProperties": False},
                },
            },
            "required": ["want", "name", "description", "keyframes"],
            "additionalProperties": False,
        },
    },
    "required": ["thought", "say", "language", "voice", "rate", "pitch", "emotion", "action",
                 "remember", "new_words", "trait_changes", "learn_move"],
    "additionalProperties": False,
}

DEFAULT_MEMORY = {
    "born": None,
    "turns": 0,
    "traits": {"curiosity": 0.8, "playfulness": 0.7, "shyness": 0.4, "talkativeness": 0.3,
               "bravery": 0.5, "calmness": 0.5},
    "voice": {"name": "", "rate": 0, "pitch": 20},
    "memories": [],
    "words": {},
    "recent": [],
}


def load_memory():
    if os.path.exists(MEMORY_FILE):
        with open(MEMORY_FILE, encoding="utf-8") as f:
            mem = json.load(f)
    else:
        mem = json.loads(json.dumps(DEFAULT_MEMORY))
    if not mem.get("born"):
        mem["born"] = time.time()
    return mem


def save_memory(mem):
    tmp = MEMORY_FILE + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(mem, f, ensure_ascii=False, indent=1)
    os.replace(tmp, MEMORY_FILE)


class Brain:
    def __init__(self):
        self.client = anthropic.Anthropic()
        self.mem = load_memory()

    def age_days(self):
        return (time.time() - self.mem["born"]) / 86400

    def decide(self, heard, language, known_skills, learning_skills, voice_candidates, event=None):
        mem = self.mem
        today = time.strftime("%Y-%m-%d")
        if mem.get("day") != today:
            mem["day"], mem["turns_today"] = today, 0
        if mem["turns_today"] >= MAX_TURNS_PER_DAY:
            return self._fallback("daily limit reached", "sleepy")
        mem["turns_today"] += 1
        context = {
            "age_days": round(self.age_days(), 2),
            "turns_so_far": mem["turns"],
            "traits": mem["traits"],
            "current_voice": mem["voice"],
            "voice_candidates": voice_candidates,
            "memories": mem["memories"][-60:],
            "known_words_by_language": {k: len(v) for k, v in mem["words"].items()},
            "recent_conversation": mem["recent"][-12:],
            "known_skills": known_skills,
            "skills_still_practising": learning_skills,
            "base_actions": BASE_ACTIONS,
            "joint_limits": JOINTS,
            "local_time": time.strftime("%A %H:%M"),
        }
        if event:
            prompt = f"Something happened (no one spoke): {event}"
        else:
            prompt = f'You heard (language detected: {language or "unknown"}): "{heard}"'
        try:
            response = self.client.beta.messages.create(
                model=MODEL,
                max_tokens=16000,
                system=SYSTEM,
                cache_control={"type": "ephemeral"},
                thinking={"type": "adaptive"},
                output_config={"effort": EFFORT, "format": {"type": "json_schema", "schema": DECISION_SCHEMA}},
                betas=["server-side-fallback-2026-07-01"],
                fallbacks="default",
                messages=[{"role": "user", "content": [
                    {"type": "text", "text": "Your current state:\n" + json.dumps(context, ensure_ascii=False)},
                    {"type": "text", "text": prompt},
                ]}],
            )
        except anthropic.RateLimitError:
            return self._fallback("tired", "sleepy")
        except anthropic.APIConnectionError:
            return self._fallback("no internet", "confused")
        except anthropic.APIStatusError as e:
            print(f"[brain] API error {e.status_code}: {e.message}")
            return self._fallback("api error", "confused")
        if response.stop_reason == "refusal":
            return self._fallback("refused", "shy")
        text = next((b.text for b in response.content if b.type == "text"), "")
        try:
            d = json.loads(text)
        except json.JSONDecodeError:
            return self._fallback("bad json", "confused")
        self._learn(d, heard, language, event)
        return d

    def _fallback(self, why, emotion):
        print(f"[brain] fallback: {why}")
        return {"thought": why, "say": "", "language": "", "voice": self.mem["voice"]["name"], "rate": 0,
                "pitch": 0, "emotion": emotion, "action": "none", "remember": [], "new_words": [],
                "trait_changes": [], "learn_move": {"want": False, "name": "", "description": "", "keyframes": []}}

    def _learn(self, d, heard, language, event):
        mem = self.mem
        mem["turns"] += 1
        for m in d.get("remember", [])[:5]:
            m = m.strip()[:200]
            if m and m not in mem["memories"]:
                mem["memories"].append(m)
        mem["memories"] = mem["memories"][-400:]
        lang = (d.get("language") or language or "und").split("-")[0]
        words = mem["words"].setdefault(lang, [])
        for w in d.get("new_words", [])[:10]:
            w = w.strip().lower()[:40]
            if w and w not in words:
                words.append(w)
        for tc in d.get("trait_changes", []):
            t, delta = tc.get("trait"), max(-0.05, min(0.05, float(tc.get("delta", 0))))
            if t:
                mem["traits"][t] = round(max(0.0, min(1.0, mem["traits"].get(t, 0.5) + delta)), 3)
        if d.get("voice"):
            mem["voice"] = {"name": d["voice"], "rate": int(d.get("rate", 0)), "pitch": int(d.get("pitch", 0))}
        mem["recent"].append({"heard": event or heard, "said": d.get("say", ""), "t": time.strftime("%H:%M")})
        mem["recent"] = mem["recent"][-40:]
        save_memory(mem)


def validate_move(move, known):
    """Turn the brain's learn_move into a skill JSON the simulator can train, or None."""
    if not move or not move.get("want"):
        return None
    name = "".join(c for c in move.get("name", "").lower().replace(" ", "_") if (c.isascii() and c.isalnum()) or c == "_")[:22]
    if not name or name in known:
        return None
    keys, last_t = [], -1.0
    for k in move.get("keyframes", [])[:10]:
        t = float(k.get("t", 0))
        if t <= last_t:
            continue
        pose = {}
        for p in k.get("pose", []):
            j = p.get("joint")
            if j in JOINTS:
                lo, hi = JOINTS[j]
                pose[j] = round(max(lo, min(hi, float(p.get("angle", 0)))), 3)
        keys.append({"t": round(t, 2), "pose": pose})
        last_t = t
    if len(keys) < 2:
        return None
    if keys[0]["t"] != 0:
        keys.insert(0, {"t": 0.0, "pose": {}})
    if keys[-1]["pose"]:
        keys.append({"t": round(keys[-1]["t"] + 0.6, 2), "pose": {}})
    return name, {"desc": move.get("description", name)[:120], "loop": True, "keys": keys}
