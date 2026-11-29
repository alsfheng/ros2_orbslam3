"""Display the RGB frame reported by the RTAB-Map dataset player."""

import re
import sys
from pathlib import Path

import cv2


def main():
    frames = sorted(Path(sys.argv[1]).glob("*.png"))
    skip = int(sys.argv[2])
    window = "RTAB-Map RGB playback (Esc closes preview)"
    preview = True
    for line in sys.stdin:
        match = re.match(r"Iteration (\d+)/(\d+):", line)
        if not match:
            print(line, end="", flush=True)
            continue
        iteration, total = map(int, match.groups())
        if iteration == 1 or iteration % 30 == 0 or iteration == total:
            print(line, end="", flush=True)
        if not preview:
            continue
        index = (iteration - 1) * (skip + 1) + skip
        if index >= len(frames):
            continue
        image = cv2.imread(str(frames[index]))
        if image is None:
            continue
        try:
            cv2.imshow(window, image)
            if cv2.waitKey(1) == 27 or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                preview = False
                cv2.destroyAllWindows()
        except cv2.error as error:
            preview = False
            print(f"RGB preview unavailable: {error}", file=sys.stderr)


if __name__ == "__main__":
    main()
