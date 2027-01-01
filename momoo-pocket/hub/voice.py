"""
Hearing and speaking for Momoo Pocket (runs on the Hub laptop).

Hearing: faster-whisper detects the language automatically and transcribes.
         Uses the NVIDIA GPU when available, otherwise the CPU.
Speaking: edge-tts (free, online, 300+ voices in 70+ languages, including child voices).
          Momoo Pocket picks its own voice, rate and pitch.
"""
import asyncio
import io
import os

WHISPER_MODEL = os.environ.get("MOMOO_WHISPER", "small")     # tiny / base / small / medium
_whisper = None

# Child-like or friendly voices per language; the brain chooses among them.
VOICES = {
    "en": ["en-US-AnaNeural", "en-GB-MaisieNeural", "en-US-JennyNeural", "en-US-GuyNeural"],
    "fr": ["fr-FR-EloiseNeural", "fr-FR-DeniseNeural", "fr-FR-HenriNeural"],
    "ar": ["ar-TN-ReemNeural", "ar-TN-HediNeural", "ar-SA-ZariyahNeural", "ar-EG-SalmaNeural"],
    "es": ["es-ES-ElviraNeural", "es-MX-DaliaNeural"],
    "de": ["de-DE-GiselaNeural", "de-DE-KatjaNeural"],
    "it": ["it-IT-IsabellaNeural"],
    "zh": ["zh-CN-XiaoyiNeural", "zh-CN-XiaoxiaoNeural"],
    "ja": ["ja-JP-NanamiNeural"],
    "tr": ["tr-TR-EmelNeural"],
}


def voice_candidates(lang):
    lang = (lang or "en").split("-")[0]
    return VOICES.get(lang, VOICES["en"])


def _load_whisper():
    global _whisper
    if _whisper is None:
        from faster_whisper import WhisperModel
        try:
            _whisper = WhisperModel(WHISPER_MODEL, device="cuda", compute_type="float16")
            print(f"[voice] whisper '{WHISPER_MODEL}' on NVIDIA GPU")
        except Exception as e:                      # no CUDA / cuDNN: fall back to CPU
            print(f"[voice] GPU not usable ({e.__class__.__name__}); whisper on CPU")
            _whisper = WhisperModel(WHISPER_MODEL, device="cpu", compute_type="int8")
    return _whisper


def transcribe(wav_bytes):
    """Returns (text, language_code)."""
    model = _load_whisper()
    segments, info = model.transcribe(io.BytesIO(wav_bytes), vad_filter=True, beam_size=1)
    text = " ".join(s.text.strip() for s in segments).strip()
    return text, info.language


def speak(text, voice, rate=0, pitch=0, lang="en"):
    """Returns MP3 bytes."""
    import edge_tts
    if voice not in sum(VOICES.values(), []):
        voice = voice_candidates(lang)[0]
    rate = max(-50, min(50, int(rate)))
    pitch = max(-50, min(80, int(pitch)))

    async def run():
        c = edge_tts.Communicate(text, voice, rate=f"{rate:+d}%", pitch=f"{pitch:+d}Hz")
        out = bytearray()
        async for chunk in c.stream():
            if chunk["type"] == "audio":
                out += chunk["data"]
        return bytes(out)

    return asyncio.run(run())
