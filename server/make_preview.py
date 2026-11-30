#!/usr/bin/env python3
"""Makes small preview videos of one stored episode, for the server's review page.

    python3 server/make_preview.py <episode folder>

Writes <episode>/preview/<camera>.mp4 (640 pixels wide, H.264, plays in any browser).
The previews are for looking only: lost pictures show as smeared stretches, exactly where
the recording has them.  Needs the same packages as to_lerobot.py, and ffmpeg.
"""
import os
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from server import to_lerobot as tl  # noqa: E402


def make(ep_dir):
    _, videos, _ = tl.read_episode(ep_dir)
    out_dir = os.path.join(ep_dir, "preview")
    os.makedirs(out_dir, exist_ok=True)
    made = []
    for topic, v in sorted(videos.items()):
        k0 = tl.first_keyframe(v["data"])
        if k0 is None or v["format"] != "h265":
            continue
        with tempfile.NamedTemporaryFile(suffix=".h265") as raw:
            for chunk in v["data"][k0:]:
                raw.write(chunk)
            raw.flush()
            dst = os.path.join(out_dir, tl.camera_key(topic) + ".mp4")
            tmp = dst + ".part.mp4"
            r = subprocess.run(["ffmpeg", "-v", "error", "-y", "-f", "hevc", "-r", "30", "-i", raw.name, "-an",
                                "-vf", "scale=640:-2", "-c:v", "libx264", "-preset", "veryfast", "-crf", "28",
                                "-pix_fmt", "yuv420p", "-movflags", "+faststart", tmp], capture_output=True)
            if r.returncode == 0:
                os.replace(tmp, dst)
                made.append(dst)
            elif os.path.exists(tmp):
                os.remove(tmp)
    return made


if __name__ == "__main__":
    for p in make(sys.argv[1]):
        print(p)
