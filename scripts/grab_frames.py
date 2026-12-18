"""Знімає екран X-сервера контейнера (:1) у кадри JPEG для відео.

Запускається в контейнері: python3 grab_frames.py <каталог> [--fps 15] [--box x0 y0 x1 y1]
    [--start-file файл --start-text текст]  — почати, коли у файлі з'явиться текст
Зупинка — файл <каталог>/STOP. Наприкінці пише <каталог>/frames.ffconcat з реальною
тривалістю кожного кадру, тож відео має ту саму швидкість, що й симуляція у вікні.
"""
import argparse
import os
import time

from PIL import ImageGrab


def started(path, text):
    try:
        with open(path) as f:
            return text in f.read()
    except OSError:
        return False


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("out")
    parser.add_argument("--fps", type=float, default=15.0)
    parser.add_argument("--box", type=int, nargs=4, default=None)
    parser.add_argument("--display", default=":1")
    parser.add_argument("--start-file")
    parser.add_argument("--start-text")
    args = parser.parse_args()
    os.makedirs(args.out, exist_ok=True)
    stop_file = os.path.join(args.out, "STOP")
    if args.start_file:
        while not os.path.exists(stop_file) and not started(args.start_file, args.start_text):
            time.sleep(0.1)
    period = 1.0 / args.fps
    times = []
    next_time = time.monotonic()
    while not os.path.exists(stop_file):
        now = time.monotonic()
        image = ImageGrab.grab(bbox=tuple(args.box) if args.box else None, xdisplay=args.display)
        image.convert("RGB").save(os.path.join(args.out, f"f{len(times):05d}.jpg"), quality=90)
        times.append(now)
        next_time += period
        time.sleep(max(0.0, next_time - time.monotonic()))
    with open(os.path.join(args.out, "frames.ffconcat"), "w") as f:
        f.write("ffconcat version 1.0\n")
        for i, t in enumerate(times):
            duration = (times[i + 1] - t) if i + 1 < len(times) else period
            f.write(f"file f{i:05d}.jpg\nduration {duration:.4f}\n")
        if times:
            f.write(f"file f{len(times) - 1:05d}.jpg\n")
    print(f"{len(times)} кадрів, {len(times) / max(1e-6, times[-1] - times[0]):.1f} кадр/с")


if __name__ == "__main__":
    main()
