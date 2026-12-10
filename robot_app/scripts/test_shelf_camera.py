from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

from PIL import Image

ROBOT_APP_DIR = Path(__file__).resolve().parents[1]
if str(ROBOT_APP_DIR) not in sys.path:
    sys.path.insert(0, str(ROBOT_APP_DIR))

from hardware.shelf_vision import analyze_shelf_frame, draw_debug_overlay


def main() -> int:
    parser = argparse.ArgumentParser(description="Test shelf book, tier, tilt, and QR detection on an image.")
    parser.add_argument("--image", required=True, help="Path to input shelf photo (.jpg/.png)")
    parser.add_argument("--out", help="Optional path to save debug overlay image")
    args = parser.parse_args()

    img = Image.open(args.image)
    result = analyze_shelf_frame(img)
    print(json.dumps({
        "tiers": result["tiers"],
        "summary": result["summary"],
        "books": result["books"],
    }, ensure_ascii=False, indent=2))

    if args.out:
        overlay = draw_debug_overlay(img, result)
        out_path = Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        overlay.save(out_path)
        print(f"Saved overlay to: {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
