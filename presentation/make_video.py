#!/usr/bin/env python3
"""Монтаж відео курсового проєкту (розділ 13 методички).

Порядок: слайди з озвученням (мета, варіант, архітектура, алгоритм, рішення, результати,
висновки) → слайд «Польоти в симуляції» → польоти T1–T4 повністю, лише з підписом, без озвучення.
Кожен слайд показується, поки звучить його озвучення.

    python3 presentation/make_video.py            # → results/kursova_video.mp4

Озвучення: власні записи з presentation/voice/ (01_cover.m4a, 03_variant.wav, ... — див.
presentation/запис_голосу.md). Якщо запису для фрази немає, береться синтезований голос
(macOS `say`, Lesya) з presentation/audio/. Тишу на початку й у кінці запису обрізаємо,
гучність вирівнюємо, тож записувати можна просто в «Диктофоні» чи QuickTime.
"""
import importlib.util
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
SLIDES = HERE / "slides"
AUDIO = HERE / "audio"
VOICE = HERE / "voice"
VOICE_EXT = (".m4a", ".wav", ".mp3", ".aiff", ".aif", ".caf", ".mov", ".mp4", ".ogg", ".opus")
BUILD = ROOT / "logs" / "montage"
OUT = ROOT / "results" / "kursova_video.mp4"
FONT = "/System/Library/Fonts/Supplemental/Arial Bold.ttf"
W, H, FPS = 1920, 1080, 25

FLIGHTS = {  # сценарій: (файл, підпис)
    "T1": (ROOT / "results/flight_T1.mp4", "T1 · запуск і перевірка системи"),
    "T2": (ROOT / "results/flight_T2.mp4", "T2 · маршрут R12 без перешкод"),
    "T3": (ROOT / "results/flight_T3.mp4", "T3 · перешкода до зльоту"),
    "T4": (ROOT / "results/flight_T4.mp4", "T4 · перешкода з'являється в польоті"),
}
DEMO = "11_demo"  # слайд-заставка перед польотами
ORDER = [f.stem for f in sorted(SLIDES.glob("*.png")) if f.stem != DEMO]
SEQUENCE = ORDER + [DEMO] + list(FLIGHTS)


def load_text():
    spec = importlib.util.spec_from_file_location("tts_text", HERE / "tts_text.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.SLIDES


def run(*args):
    subprocess.run(args, check=True)


def duration(path):
    out = subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration",
                          "-of", "csv=p=0", str(path)], capture_output=True, text=True, check=True)
    return float(out.stdout)


def own_voice(name):
    """Власний запис фрази, обрізаний від тиші й вирівняний за гучністю, або None."""
    found = [f for f in VOICE.glob(f"{name}.*") if f.suffix.lower() in VOICE_EXT]
    if not found:
        return None
    wav = BUILD / f"voice_{name}.wav"
    trim = "silenceremove=start_periods=1:start_threshold=-45dB:start_silence=0.15"
    run("ffmpeg", "-y", "-loglevel", "error", "-i", str(found[0]), "-vn",
        "-af", f"{trim},areverse,{trim},areverse,loudnorm=I=-18:TP=-2:LRA=11",
        "-ar", "48000", "-ac", "2", str(wav))
    return wav


def tts(name, text):
    own = own_voice(name)
    if own:
        return own
    wav = AUDIO / f"{name}.wav"
    if not wav.exists():
        AUDIO.mkdir(exist_ok=True)
        aiff = BUILD / f"{name}.aiff"
        run("say", "-v", "Lesya", "-r", "175", "-o", str(aiff), text)
        run("ffmpeg", "-y", "-loglevel", "error", "-i", str(aiff), "-ar", "48000", "-ac", "2", str(wav))
    return wav


ENC = ["-c:v", "libx264", "-preset", "medium", "-crf", "20", "-pix_fmt", "yuv420p", "-r", str(FPS),
       "-c:a", "aac", "-b:a", "160k", "-ar", "48000", "-ac", "2"]


def slide_segment(name, text, out):
    wav = tts(name, text)
    total = duration(wav) + 1.4  # 0,6 с тиші до і 0,8 с після
    run("ffmpeg", "-y", "-loglevel", "error", "-loop", "1", "-framerate", str(FPS),
        "-i", str(SLIDES / f"{name}.png"), "-i", str(wav),
        "-filter_complex", "[1:a]adelay=600|600,apad[a]", "-map", "0:v", "-map", "[a]",
        "-t", f"{total:.2f}", *ENC, str(out))


def flight_segment(name, out):
    video, caption = FLIGHTS[name]
    caption = caption.replace("'", "\u2019").replace(":", "\\:")
    vf = (f"scale={W}:{H}:flags=lanczos,fps={FPS},"
          f"drawtext=fontfile='{FONT}':text='{caption}':x=48:y=40:fontsize=44:fontcolor=white:"
          f"box=1:boxcolor=0x15233B@0.85:boxborderw=18")
    # тиха доріжка, щоб усі частини мали однакові потоки для склеювання
    run("ffmpeg", "-y", "-loglevel", "error", "-i", str(video),
        "-f", "lavfi", "-i", "anullsrc=r=48000:cl=stereo", "-vf", vf,
        "-map", "0:v", "-map", "1:a", "-t", f"{duration(video):.2f}", *ENC, str(out))


def main():
    slides_text = load_text()
    names = list(slides_text)
    own = [n for n in names if any(f.suffix.lower() in VOICE_EXT for f in VOICE.glob(f"{n}.*"))]
    print(f"Власний голос: {len(own)} з {len(names)} фраз" + (f" (бракує: {', '.join(n for n in names if n not in own)})" if 0 < len(own) < len(names) else ""))
    BUILD.mkdir(parents=True, exist_ok=True)
    parts = []
    for i, name in enumerate(SEQUENCE):
        out = BUILD / f"{i:02d}_{name}.mp4"
        if name in FLIGHTS:
            flight_segment(name, out)
        else:
            slide_segment(name, slides_text[name], out)
        print(f"{out.name}: {duration(out):.1f} с")
        parts.append(out)
    listing = BUILD / "parts.txt"
    listing.write_text("".join(f"file '{p}'\n" for p in parts))
    run("ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", str(listing),
        "-c", "copy", "-movflags", "+faststart", str(OUT))
    print(f"Відео: {OUT} ({duration(OUT) / 60:.1f} хв)")


if __name__ == "__main__":
    main()
