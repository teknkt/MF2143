#!/usr/bin/env python3
"""Capture labelled RGB frames from the Coral Micro USB camera RPC example."""

import argparse
import base64
import csv
import json
import re
from datetime import datetime, timezone
from pathlib import Path
from urllib.request import Request, urlopen

from PIL import Image


WIDTH = 324
HEIGHT = 324
OUTPUT_DIR = Path(__file__).resolve().parent / "data"


def fetch_frame(host: str, rotation: int) -> Image.Image:
    methods = (
        (
            "get_image_from_camera",
            [
                {
                    "width": WIDTH,
                    "height": HEIGHT,
                    "format": "RGB",
                    "filter": "BILINEAR",
                    "rotation": rotation,
                    "auto_white_balance": True,
                }
            ],
        ),
        ("detect_from_camera", []),
    )
    rpc_response = None
    for method, params in methods:
        payload = {"id": 0, "jsonrpc": "2.0", "method": method, "params": params}
        request = Request(
            f"http://{host}:80/jsonrpc",
            data=json.dumps(payload).encode("utf-8"),
            headers={"Content-Type": "application/json"},
        )
        with urlopen(request, timeout=15) as response:
            response_data = response.read()
        try:
            candidate = json.loads(response_data)
        except json.JSONDecodeError:
            if method != "detect_from_camera":
                raise
            # The detector firmware emits Python-style None for no detections.
            response_text = response_data.decode("utf-8")
            valid_json = re.sub(
                r'("detection"\s*:\s*)None(?=\s*[},])',
                r"\1null",
                response_text,
            )
            if valid_json == response_text:
                raise
            candidate = json.loads(valid_json)

        if "error" in candidate:
            error = candidate["error"]
            if isinstance(error, dict) and error.get("code") == -32601:
                continue
            raise RuntimeError(f"Coral camera RPC error: {error}")
        rpc_response = candidate
        break

    if rpc_response is None:
        raise RuntimeError(
            "No supported camera RPC found; run camera_streaming_rpc_usb "
            "or the detect_objects firmware."
        )

    result = rpc_response.get("result")
    if not isinstance(result, dict):
        raise RuntimeError(f"Invalid Coral camera response: {rpc_response}")
    width, height = result.get("width"), result.get("height")
    if not isinstance(width, int) or not isinstance(height, int):
        raise RuntimeError(f"Invalid image dimensions: {width}x{height}")

    image_data = base64.b64decode(result["base64_data"], validate=True)
    expected_size = width * height * 3
    if len(image_data) != expected_size:
        raise RuntimeError(
            f"Expected {expected_size} RGB bytes, received {len(image_data)}"
        )
    return Image.frombytes("RGB", (width, height), image_data)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="10.10.10.1", help="Coral USB IP address")
    parser.add_argument(
        "--label",
        choices=("basket", "pressure_plate", "background"),
        required=True,
        help="Visible target, or background when no target is present",
    )
    parser.add_argument(
        "--split",
        choices=("train", "validation", "test"),
        default="train",
        help="Train uses the output root; validation/test use separate subfolders",
    )
    parser.add_argument("--count", type=int, default=20, help="Maximum captures")
    parser.add_argument(
        "--rotation",
        type=int,
        choices=(0, 90, 180, 270),
        default=270,
        help="Image rotation in degrees",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=OUTPUT_DIR,
        help="Directory for raw images and manifest",
    )
    args = parser.parse_args()
    if args.count < 1:
        parser.error("--count must be at least 1")

    split_dir = args.output if args.split == "train" else args.output / args.split
    image_dir = split_dir / args.label
    image_dir.mkdir(parents=True, exist_ok=True)
    manifest_path = split_dir / "manifest.csv"
    write_header = not manifest_path.exists()

    with manifest_path.open("a", newline="", encoding="utf-8") as manifest_file:
        writer = csv.DictWriter(
            manifest_file,
            fieldnames=("filename", "label", "captured_at_utc", "rotation"),
        )
        if write_header:
            writer.writeheader()

        for index in range(1, args.count + 1):
            answer = input(
                f"Set up {args.label} image {index}/{args.count}; "
                "press Enter to capture or q to stop: "
            ).strip().lower()
            if answer in {"q", "quit"}:
                break

            image = fetch_frame(args.host, args.rotation)
            timestamp = datetime.now(timezone.utc)
            filename = f"{timestamp.strftime('%Y%m%dT%H%M%S_%fZ')}.png"
            image.save(image_dir / filename, format="PNG")
            writer.writerow(
                {
                    "filename": f"{args.label}/{filename}",
                    "label": args.label,
                    "captured_at_utc": timestamp.isoformat(timespec="seconds"),
                    "rotation": args.rotation,
                }
            )
            manifest_file.flush()
            print(f"Saved {image_dir / filename}")


if __name__ == "__main__":
    main()
