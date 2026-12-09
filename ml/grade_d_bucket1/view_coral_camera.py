#!/usr/bin/env python3
"""Preview the Coral camera and optionally save raw robot-mounted captures."""

import argparse
import base64
import csv
import hashlib
import json
import math
from datetime import datetime, timezone
from pathlib import Path
import queue
import re
import threading
import time
import tkinter as tk
from tkinter import messagebox
from urllib.request import ProxyHandler, Request, build_opener

from PIL import Image, ImageDraw


def save_capture(image, root, scene, split, session):
    """Save unmodified pixels; detector guesses are never ground truth."""
    if scene not in ("basket", "pressure_plate", "both", "background"):
        raise ValueError("Invalid scene label")
    if split not in ("train", "validation", "test"):
        raise ValueError("Invalid dataset split")
    now = datetime.now(timezone.utc)
    folder = root / split / scene
    folder.mkdir(parents=True, exist_ok=True)
    target = folder / (now.strftime("%Y%m%dT%H%M%S_%fZ") + ".png")
    image.save(target, format="PNG")
    manifest = root / "manifest.csv"
    row = {
        "filename": target.relative_to(root).as_posix(), "scene": scene,
        "split": split, "session_id": session, "captured_at_utc": now.isoformat(),
        "width": image.width, "height": image.height,
        "annotation_status": "unreviewed",
    }
    header = not manifest.exists()
    with manifest.open("a", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(output, fieldnames=list(row))
        if header:
            writer.writeheader()
        writer.writerow(row)
    return target


def estimate_position(detection):
    """Return image-space geometry, not a physical bearing or distance."""
    box = [float(detection[key]) for key in ("xmin", "ymin", "xmax", "ymax")]
    if not all(math.isfinite(value) for value in box):
        raise ValueError("Detector returned non-finite box coordinates")
    xmin, ymin, xmax, ymax = [max(0.0, min(1.0, value)) for value in box]
    if xmin >= xmax or ymin >= ymax:
        raise ValueError("Detector returned an empty or inverted box")
    cx, cy = (xmin + xmax) / 2, (ymin + ymax) / 2
    return {
        "box": (xmin, ymin, xmax, ymax),
        "cx": cx, "cy": cy,
        "dx": cx - 0.5, "dy": cy - 0.5,
        "width": xmax - xmin, "height": ymax - ymin,
        "horizontal": "LEFT" if cx < 0.4 else "RIGHT" if cx > 0.6 else "CENTRED",
        "vertical": "UPPER" if cy < 0.4 else "LOWER" if cy > 0.6 else "MIDDLE",
    }


def fetch(host, method):
    params = [] if method == "detect_from_camera" else [{
        "width": 324, "height": 324, "format": "RGB", "filter": "BILINEAR",
        "rotation": 270, "auto_white_balance": True,
    }]
    request = Request(
        f"http://{host}:80/jsonrpc",
        data=json.dumps({"id": 1, "jsonrpc": "2.0", "method": method, "params": params}).encode(),
        headers={"Content-Type": "application/json"},
    )
    with build_opener(ProxyHandler({})).open(request, timeout=5) as response:
        raw = response.read().decode()
    raw = re.sub(r'("detection"\s*:\s*)None(?=\s*[},])', r"\1null", raw)
    reply = json.loads(raw)
    if "error" in reply:
        error = reply["error"]
        if isinstance(error, dict) and error.get("code") == -32601:
            return None
        raise RuntimeError(f"Camera RPC error: {error}")
    result = reply["result"]
    image = Image.frombytes(
        "RGB", (result["width"], result["height"]),
        base64.b64decode(result["base64_data"], validate=True),
    )
    detections = result.get("detections")
    if not isinstance(detections, list):
        legacy = result.get("detection")
        detections = [legacy] if legacy else []
    return image, detections


def detection_name(detection):
    return detection.get("class_name") or {0: "basket1", 1: "pressure_plate"}.get(
        int(detection.get("id", -1)), "unknown")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="10.10.10.1")
    parser.add_argument("--size", type=int, default=648, help="Preview width in pixels")
    parser.add_argument("--capture-dir", type=Path,
                        default=Path(__file__).parent / "data" / "robot_mount")
    parser.add_argument("--scene", default="basket",
                        choices=("basket", "pressure_plate", "both", "background"))
    args = parser.parse_args()
    if not 100 <= args.size <= 1600:
        parser.error("--size must be between 100 and 1600")

    window = tk.Tk()
    window.title("Coral camera — bucket and pressure-plate detector")
    picture = tk.Label(window, background="black")
    picture.pack()
    status = tk.StringVar(value="Connecting to Coral camera…")
    tk.Label(window, textvariable=status, anchor="w", padx=10, pady=8).pack(fill="x")
    position = tk.StringVar(value="Position unavailable until an object candidate is detected")
    tk.Label(window, textvariable=position, anchor="w", justify="left",
             padx=10, pady=6).pack(fill="x")
    tk.Label(window, text="White cross: camera centre • green dot: candidate centre\n"
                         "Image position only — distance in cm needs calibration").pack()
    tk.Label(window, text="Live preview • images saved only when you click Save").pack(pady=(0, 8))
    capture = {"image": None, "time": 0.0, "last_saved": None}
    session = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    controls = tk.Frame(window)
    controls.pack(fill="x", padx=10)
    scene = tk.StringVar(value=args.scene)
    split = tk.StringVar(value="train")
    tk.Label(controls, text="Visible objects:").pack(side="left")
    tk.OptionMenu(controls, scene, "basket", "pressure_plate", "both", "background").pack(side="left")
    tk.OptionMenu(controls, split, "train", "validation", "test").pack(side="left")
    mounted = tk.BooleanVar(value=False)
    tk.Checkbutton(window, text="Camera is fixed in its final robot position",
                   variable=mounted).pack(anchor="w", padx=10)
    capture_status = tk.StringVar(value="Raw captures need reviewed bounding boxes before training.")
    tk.Label(window, textvariable=capture_status, anchor="w", justify="left",
             wraplength=args.size, padx=10, pady=5).pack(fill="x")

    def save_current():
        if not mounted.get():
            capture_status.set("Mount the camera first, then tick the checkbox.")
            return
        image = capture["image"]
        if image is None or time.monotonic() - capture["time"] > 3:
            capture_status.set("No fresh camera frame available — wait for the connection.")
            return
        fingerprint = hashlib.sha256(image.tobytes()).hexdigest()
        if fingerprint == capture["last_saved"]:
            capture_status.set("That frame was already saved. Change the scene and wait for an update.")
            return
        try:
            path = save_capture(image, args.capture_dir, scene.get(), split.get(), session)
        except (OSError, ValueError) as error:
            capture_status.set(f"Capture failed: {error}")
            return
        capture["last_saved"] = fingerprint
        capture_status.set(f"Saved raw {image.width}×{image.height} image: {path}")

    tk.Button(controls, text="Save raw image", command=save_current).pack(side="right")

    def save_empty_scene():
        image = capture["image"]
        if image is None or time.monotonic() - capture["time"] > 3:
            capture_status.set("Wait for a fresh camera frame before saving a negative.")
            return
        # Freeze the exact displayed frame before asking for its scene label.
        image = image.copy()
        if not messagebox.askyesno("Verify background label",
                "Does this image contain NO bucket and NO pressure plate anywhere?\n\n"
                "Confirm only for an empty scene. This saves a training hard negative; "
                "it does not retrain the model automatically."):
            return
        fingerprint = hashlib.sha256(image.tobytes()).hexdigest()
        if fingerprint == capture["last_saved"]:
            capture_status.set("That exact frame was already saved.")
            return
        try:
            path = save_capture(image, args.capture_dir, "background", "train", session)
        except (OSError, ValueError) as error:
            capture_status.set(f"Capture failed: {error}")
            return
        capture["last_saved"] = fingerprint
        capture_status.set(f"Saved background for dataset review: {path}")

    tk.Button(window, text="Save confirmed empty scene (hard negative)",
              command=save_empty_scene).pack(fill="x", padx=10, pady=4)
    frames = queue.Queue(maxsize=1)
    stopped = threading.Event()

    def publish(value):
        try:
            frames.get_nowait()
        except queue.Empty:
            pass
        frames.put_nowait(value)

    def receive():
        method = "detect_from_camera"
        announced = False
        while not stopped.is_set():
            started = time.monotonic()
            try:
                result = fetch(args.host, method)
                if result is None:
                    method = ("get_image_from_camera" if method == "detect_from_camera" else "detect_from_camera")
                    raise RuntimeError("Trying alternate Coral camera RPC…")
                publish((result, None, method))
                if not announced:
                    print(f"Live camera connected: {method}", flush=True)
                    announced = True
            except Exception as error:
                publish((None, str(error), method))
            stopped.wait(max(0.1, 1.0 - (time.monotonic() - started)))

    def update():
        try:
            result, error, method = frames.get_nowait()
        except queue.Empty:
            result, error, method = None, None, None
        if error:
            # Keep the last frame but clearly mark that it is stale.
            status.set("Preview paused — " + error)
            position.set("Position unavailable — displayed frame is stale")
            capture["image"] = None
        elif result:
            image, detections = result
            # Keep bucket steering geometry as the primary estimate when both
            # classes are present; otherwise show the highest-ranked candidate.
            detection = next((d for d in detections if detection_name(d) == "basket1"),
                             detections[0] if detections else None)
            capture["image"] = image.copy()
            capture["time"] = time.monotonic()
            source_width, source_height = image.size
            height = round(image.height * args.size / image.width)
            image = image.resize((args.size, height), Image.Resampling.NEAREST)
            draw = ImageDraw.Draw(image)
            midx, midy = (args.size - 1) / 2, (height - 1) / 2
            draw.line((midx, 0, midx, height - 1), fill="white", width=1)
            draw.line((midx - 10, midy, midx + 10, midy), fill="white", width=2)
            message = "No object detection above the model threshold"
            position.set("Position unavailable — no object candidate detected")
            for candidate in detections:
                try:
                    location = estimate_position(candidate)
                    xmin, ymin, xmax, ymax = location["box"]
                    colour = "lime" if detection_name(candidate) == "basket1" else "orange"
                    draw.rectangle((xmin*(args.size-1), ymin*(height-1),
                                    xmax*(args.size-1), ymax*(height-1)), outline=colour, width=3)
                    draw.text((xmin*(args.size-1), max(0,ymin*(height-1)-14)),
                              f"{detection_name(candidate)} {float(candidate['score']):.2f}", fill=colour)
                except (KeyError, TypeError, ValueError):
                    continue
            if method == "get_image_from_camera":
                message = "Camera streaming (no detector output)"
            elif detection:
                try:
                    location = estimate_position(detection)
                    xmin, ymin, xmax, ymax = location["box"]
                    x = location["cx"] * (args.size - 1)
                    y = location["cy"] * (height - 1)
                    draw.line((midx, midy, x, y), fill="yellow", width=2)
                    draw.ellipse((x - 5, y - 5, x + 5, y + 5), fill="lime")
                    position.set(
                        f"{detection_name(detection)}: {location['horizontal']} / {location['vertical']}\n"
                        f"Centre: ({location['cx'] * source_width:.0f}, "
                        f"{location['cy'] * source_height:.0f}) px in {source_width}×{source_height} image\n"
                        f"Offset: {location['dx'] * source_width:+.0f} px right, "
                        f"{location['dy'] * source_height:+.0f} px down from centre\n"
                        f"Box size: {location['width']:.0%} of image width × "
                        f"{location['height']:.0%} of image height"
                    )
                    message = "Candidates: " + "; ".join(
                        f"{detection_name(d)} {float(d['score']):.3f}" for d in detections)
                except (KeyError, TypeError, ValueError) as error:
                    message = f"Invalid detection: {error}"
            # Tk supports PPM directly; Pillow's optional ImageTk is not needed.
            ppm = f"P6\n{image.width} {image.height}\n255\n".encode() + image.tobytes()
            photo = tk.PhotoImage(data=ppm, format="PPM")
            picture.configure(image=photo)
            picture.image = photo
            status.set(message)
        if not stopped.is_set():
            window.after(100, update)

    def close():
        stopped.set()
        window.destroy()

    window.protocol("WM_DELETE_WINDOW", close)
    window.bind("<Escape>", lambda event: close())
    threading.Thread(target=receive, daemon=True).start()
    print("Camera viewer opened. Close the window or press Escape to stop.", flush=True)
    update()
    window.mainloop()


if __name__ == "__main__":
    main()
