"""Draw a reproducible camera fixture. The compiler receives only its MP4 and calibration."""

from pathlib import Path
import cv2
import numpy as np
from .compile_video import calibration

EXAMPLES = Path(__file__).parent / "examples"
COLORS = {
    "air_duct": (184, 169, 20),
    "a_pillar_trim": (25, 133, 231),
    "sill_trim": (208, 97, 36),
}


def make_clip(path, part="air_duct", source=1, dest=2, incomplete=False):
    cfg = calibration(EXAMPLES / "fixture_camera.json")
    width, height, fps = 640, 368, 20

    def pixels(x, y):
        return round(x * width), round(y * height)

    def center(rect):
        return np.array([(rect[0] + rect[2]) / 2, (rect[1] + rect[3]) / 2])

    a, b = center(cfg["source"][source]), center(cfg["target"][dest])
    writer = cv2.VideoWriter(
        str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height)
    )
    if not writer.isOpened():
        raise RuntimeError("Video encoder unavailable")
    try:
        for i in range(76):
            img = np.full((height, width, 3), 239, np.uint8)
            for side in ("source", "target"):
                for j, (l, t, r, d) in enumerate(cfg[side]):
                    cv2.rectangle(img, pixels(l, t), pixels(r, d), (131, 130, 125), 2)
                    cv2.putText(
                        img,
                        str(j + 1),
                        pixels(l + 0.01, t + 0.043),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.42,
                        (100, 100, 100),
                        1,
                        cv2.LINE_AA,
                    )
            u = min(max((i - 16) / 42, 0), 1)
            if incomplete:
                u = min(u, 0.46)
            pos = a * (1 - u) + b * u
            x, y = pixels(*pos)
            cv2.rectangle(img, (x - 17, y - 9), (x + 17, y + 9), COLORS[part], -1)
            if 34 <= i <= 38:
                cv2.rectangle(
                    img, (x - 20, y - 13), (x + 20, y + 13), (145, 148, 149), -1
                )
            writer.write(img)
    finally:
        writer.release()
