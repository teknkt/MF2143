#!/usr/bin/env python3
"""Capture labelled RGB frames from the Coral Micro USB camera RPC example."""

import argparse
import base64
import csv
import json
from datetime import datetime, timezone
from pathlib import Path
from urllib.request import Request, urlopen

from PIL import Image


WIDTH = 324
HEIGHT = 324
OUTPUT_DIR = Path(__file__).resolve().parent / "data"


def fetch_frame(host: str, rotation: int) -> Image.Image:
    payload = {
        "id": 0,
        "jsonrpc": "2.0",
        "method": "get_image_from_camera",
        "params": [
            {
                "width": WIDTH,
                "height": HEIGHT,
                "format": "RGB",
                "filter": "BILINEAR",
                "rotation": rotation,
                "auto_white_balance": True,
            }
        ],
    }
    request = Request(
        f"http://{host}:80/jsonrpc",
        data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"},
    )
    with urlopen(request, timeout=15) as response:
        rpc_response = json.load(response)

    if "error" in rpc_response:
        raise RuntimeError(f"Coral camera RPC error: {rpc_response['error']}")

    result = rpc_response.get("result")
    if not isinstance(result, dict):
        raise RuntimeError(f"Invalid Coral camera response: {rpc_response}")
    if result.get("width") != WIDTH or result.get("height") != HEIGHT:
        raise RuntimeError(
            f"Unexpected image size: {result.get('width')}x{result.get('height')}"
        )

    image_data = base64.b64decode(result["base64_data"], validate=True)
    expected_size = WIDTH * HEIGHT * 3
    if len(image_data) != expected_size:
        raise RuntimeError(
            f"Expected {expected_size} RGB bytes, received {len(image_data)}"
        )
    return Image.frombytes("RGB", (WIDTH, HEIGHT), image_data)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="10.10.10.1", help="Coral USB IP address")
    parser.add_argument(
        "--label",
        choices=("basket", "background"),
        required=True,
        help="Whether basket 1 is visible in the captured image",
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

    image_dir = args.output / args.label
    image_dir.mkdir(parents=True, exist_ok=True)
    manifest_path = args.output / "manifest.csv"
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
