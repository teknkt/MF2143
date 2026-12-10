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
from tkinter import messagebox, simpledialog
from urllib.request import ProxyHandler, Request, build_opener

from PIL import Image, ImageDraw


CAPTURE_SCENES = ("basket", "pressure_plate", "both", "exit_arrow", "background")


def save_capture(image, root, scene, split, session, *, mount_confirmed=None):
    """Save unmodified pixels; detector guesses are never ground truth."""
    if scene not in CAPTURE_SCENES:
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
    if mount_confirmed is not None:
        target.with_suffix('.capture.json').write_text(json.dumps({
            'camera_mount_confirmed': bool(mount_confirmed),
            'annotation_status': 'unreviewed',
            'note': 'Raw training capture, not a confirmed pickup-reach sample.',
        }, indent=2) + '\n')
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
                        choices=CAPTURE_SCENES)
    parser.add_argument("--split", default="train", choices=("train", "validation", "test"),
                        help="Initial capture split; also selectable in the window")
    parser.add_argument("--pickup-calibration-dir", type=Path,
                        help="Enable stationary, manually confirmed pickup-reach snapshots; no robot commands")
    parser.add_argument("--distance-calibration",type=Path,
                        help="Show approximate pickup gap from an existing calibration and enable measured-reference buttons; never moves the robot")
    parser.add_argument("--arm-target-cx", type=float, default=215 / 300,
                        help="Near-pickup bucket centre x in normalized camera coordinates (user-confirmed floor pose)")
    parser.add_argument("--arm-target-cy", type=float, default=235 / 300,
                        help="Near-pickup bucket centre y in normalized camera coordinates")
    args = parser.parse_args()
    if not 100 <= args.size <= 1600:
        parser.error("--size must be between 100 and 1600")
    if not (0 <= args.arm_target_cx <= 1 and 0 <= args.arm_target_cy <= 1):
        parser.error("--arm-target-cx/cy must be finite values between 0 and 1")

    window = tk.Tk()
    window.title("Coral camera — raw dataset capture and detector preview")
    picture = tk.Label(window, background="black")
    picture.pack()
    status = tk.StringVar(value="Connecting to Coral camera…")
    tk.Label(window, textvariable=status, anchor="w", padx=10, pady=8).pack(fill="x")
    position = tk.StringVar(value="Position unavailable until an object candidate is detected")
    tk.Label(window, textvariable=position, anchor="w", justify="left",
             padx=10, pady=6).pack(fill="x")
    gap_status=None
    if args.distance_calibration is not None:
        gap_status=tk.StringVar(value="Camera pickup-gap estimate: waiting for a frame")
        tk.Label(window,textvariable=gap_status,anchor="w",justify="left",
                 wraplength=args.size,padx=10,pady=5).pack(fill="x")
    tk.Label(window, text="Cyan cross: arm pickup target • green dot: bucket centre\n"
                         "Grey cross: camera centre • yellow: offset from pickup target\n"
                         "Near-pickup image reference only — not centimetres or turn degrees").pack()
    tk.Label(window, text="Live preview • images saved only when you click Save").pack(pady=(0, 8))
    capture = {"image": None, "time": 0.0, "last_saved": None,
               "detections": [], "calibrating": False, "last_reach_frame": None,
               "range_frames": []}
    session = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    controls = tk.Frame(window)
    controls.pack(fill="x", padx=10)
    scene = tk.StringVar(value=args.scene)
    split = tk.StringVar(value=args.split)
    tk.Label(controls, text="Visible objects:").pack(side="left")
    tk.OptionMenu(controls, scene, *CAPTURE_SCENES).pack(side="left")
    tk.OptionMenu(controls, split, "train", "validation", "test").pack(side="left")
    mounted = tk.BooleanVar(value=False)
    tk.Checkbutton(window, text="Camera is fixed in its final robot position",
                   variable=mounted).pack(anchor="w", padx=10)
    capture_status = tk.StringVar(value=(
        "Arrow capture only: the current model is not trained to detect the arrow. "
        "Save visible signs even if no box appears. Bounding-box review is still required."
        if args.scene == "exit_arrow" else
        "Raw captures need reviewed bounding boxes before training."))
    tk.Label(window, textvariable=capture_status, anchor="w", justify="left",
             wraplength=args.size, padx=10, pady=5).pack(fill="x")

    def save_current():
        image = capture["image"]
        if image is None or time.monotonic() - capture["time"] > 3:
            capture_status.set("No fresh camera frame available — wait for the connection.")
            return
        fingerprint = hashlib.sha256(image.tobytes()).hexdigest()
        if fingerprint == capture["last_saved"]:
            capture_status.set("That frame was already saved. Change the scene and wait for an update.")
            return
        try:
            path = save_capture(image, args.capture_dir, scene.get(), split.get(), session,
                                mount_confirmed=mounted.get())
        except (OSError, ValueError) as error:
            capture_status.set(f"Capture failed: {error}")
            return
        capture["last_saved"] = fingerprint
        capture_status.set(f"Saved raw {image.width}×{image.height} image: {path}")
        print("RAW_IMAGE_SAVED," + str(path), flush=True)

    tk.Button(controls, text="Save raw image", command=save_current).pack(side="right")

    def save_empty_scene():
        image = capture["image"]
        if image is None or time.monotonic() - capture["time"] > 3:
            capture_status.set("Wait for a fresh camera frame before saving a negative.")
            return
        # Freeze the exact displayed frame before asking for its scene label.
        image = image.copy()
        if not messagebox.askyesno("Verify background label",
                "Does this image contain NO bucket, NO pressure plate, and NO exit arrow anywhere?\n\n"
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
    if args.distance_calibration is not None:
        import sys
        sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
        from integration.pickup_range_calibration import save_range_reference, estimate_frame_gap

        def calibrate_range(zero):
            if not mounted.get():
                capture_status.set("Fix the camera in its final position and tick the mount checkbox first.")
                return
            now=time.monotonic()
            samples=list(capture["range_frames"])
            if (capture['image'] is None or now-capture['time']>3 or len(samples)<3
                    or now-samples[-3][0]>6):
                capture_status.set("Wait for three fresh consecutive bucket detections while everything is stationary.")
                return
            image=capture['image'].copy()
            capture['calibrating']=True
            try:
                gap=0 if zero else simpledialog.askfloat("Measured arm-to-bucket gap",
                    "With robot and bucket stationary, measure the FORWARD gap in cm "
                    "from the lowered arm's pickup point to the bucket pickup point.\n"
                    "Keep the bucket aligned with the arm's straight approach path.\n"
                    "Use the SAME fixed camera, bucket, and box convention as the zero-gap reference.",
                    parent=window,minvalue=1,maxvalue=60)
                if gap is None:return
                if not messagebox.askyesno("Confirm measured range reference",
                    ("Is the bucket ON THE FLOOR, with the arm engaging the handle at the actual pickup position?"
                     if zero else "Is the bucket ON THE FLOOR, aligned with the arm's approach path, at the measured gap?")+
                    "\n\nConfirm the box correctly encloses the same complete bucket/handle, "
                    "not a partly hidden or clipped target. Robot and bucket stayed stationary "
                    "for all three frames. Camera mount is unchanged between references.\n"
                    "This saves calibration only; no wheels or arm move.",parent=window):return
                ready=save_range_reference(image,samples,gap,args.distance_calibration)
                capture_status.set(("Distance calibration READY: " if ready else "Reference saved; record the other distance next: ")+
                                   str(args.distance_calibration))
                print('RANGE_CALIBRATION,ready={},file={}'.format(ready,args.distance_calibration),flush=True)
            except (OSError,ValueError,KeyError,TypeError) as error:
                capture_status.set('Range reference NOT saved: '+str(error))
            finally:
                capture['calibrating']=False
                capture['range_frames']=[]

        tk.Button(window,text="Distance: save zero-gap pickup pose",command=lambda:calibrate_range(True)).pack(fill="x",padx=10,pady=2)
        tk.Button(window,text="Distance: save measured gap reference",command=lambda:calibrate_range(False)).pack(fill="x",padx=10,pady=2)
    if args.pickup_calibration_dir is not None:
        # Allow direct script execution from any directory. The helper is
        # host-only and has no hardware-control imports or side effects.
        import sys
        sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
        from integration.pickup_calibration import reach_candidate, save_reach_sample

        def save_pickup_reach():
            if not mounted.get():
                capture_status.set("Fix the camera in its final mount and tick the checkbox first.")
                messagebox.showwarning("Reach sample NOT saved",
                    "Tick Camera is fixed in its final robot position before saving. "
                    "No file was written.")
                return
            image = capture["image"]
            if image is None or time.monotonic() - capture["time"] > 3:
                capture_status.set("Wait for a fresh detector frame.")
                return
            try:
                detection = reach_candidate(capture["detections"])
            except ValueError as error:
                capture_status.set(str(error))
                return
            image = image.copy()
            fingerprint = hashlib.sha256(image.tobytes()).hexdigest()
            if fingerprint == capture["last_reach_frame"]:
                capture_status.set("That reach frame is already saved; wait for another fresh frame.")
                return
            # Keep the exact displayed frame frozen throughout confirmation.
            capture["calibrating"] = True
            try:
                confirmed = messagebox.askyesno("Verify pickup-start pose — preview frozen",
                    "Keep the robot stopped. Does the bucket box (score {:.3f}) correctly enclose the REAL bucket, ".format(detection['score']) +
                    "and is the bucket ON THE FLOOR at a physically reachable pickup-start pose?\n\n"
                    "Do NOT confirm a bucket already resting on the arm or held in the air. "
                    "Confirm only with the camera fixed in its final position. "
                    "This saves camera evidence; it does NOT move the arm/wheels or enable automatic pickup.")
                if confirmed:
                    path, geometry = save_reach_sample(image, detection,
                        args.pickup_calibration_dir, confirmed=True)
                    capture["last_reach_frame"] = fingerprint
                    capture_status.set("Reach: cx={cx:.3f}, cy={cy:.3f}, h={height:.3f}, w={width:.3f}, aspect={aspect:.2f}\n"
                                       "Saved {}; automatic pickup remains disabled.".format(path, **geometry))
                    print("PICKUP_REACH_SAMPLE," + json.dumps(geometry) + ",file=" + str(path), flush=True)
            except (OSError, ValueError) as error:
                capture_status.set("Reach capture failed: " + str(error))
            finally:
                capture["calibrating"] = False

        tk.Label(window, text="Pickup reach check: robot STOPPED • no arm or wheel commands").pack()
        tk.Button(window, text="Save confirmed reachable bucket pose",
                  command=save_pickup_reach).pack(fill="x", padx=10, pady=4)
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
        if capture["calibrating"]:
            window.after(100, update)
            return
        try:
            result, error, method = frames.get_nowait()
        except queue.Empty:
            result, error, method = None, None, None
        if error:
            # Keep the last frame but clearly mark that it is stale.
            status.set("Preview paused — " + error)
            position.set("Position unavailable — displayed frame is stale")
            if gap_status is not None:gap_status.set("Camera pickup gap unavailable — displayed frame is stale")
            capture["image"] = None
            capture["detections"] = []
            capture["range_frames"] = []
        elif result:
            image, detections = result
            # Keep bucket steering geometry as the primary estimate when both
            # classes are present; otherwise show the highest-ranked candidate.
            detection = next((d for d in detections if detection_name(d) == "basket1"),
                             detections[0] if detections else None)
            capture["image"] = image.copy()
            capture["detections"] = detections
            capture["time"] = time.monotonic()
            buckets=[d for d in detections if detection_name(d)=='basket1']
            if len(buckets)==1:
                try:
                    estimate_position(buckets[0])
                    capture['range_frames']=(capture['range_frames']+[(capture['time'],dict(buckets[0]),image.size)])[-3:]
                except (KeyError,TypeError,ValueError):capture['range_frames']=[]
            else:capture['range_frames']=[]
            source_width, source_height = image.size
            if gap_status is not None:
                try:
                    calibration=json.loads(args.distance_calibration.read_text())
                    estimate=estimate_frame_gap(detections,calibration,image.size)
                    qualification="" if estimate['on_reference_path'] else " • off reference path: coarse only"
                    gap_status.set("Approximate gap to pickup pose: {:.1f} cm{}\n"
                                   "Same bucket/mount required; occlusion can distort this. Not camera-to-object depth.".format(
                                       estimate['gap_cm'],qualification))
                except (OSError,ValueError,KeyError,TypeError) as failure:
                    gap_status.set("Camera pickup gap unavailable: "+str(failure))
            height = round(image.height * args.size / image.width)
            image = image.resize((args.size, height), Image.Resampling.NEAREST)
            draw = ImageDraw.Draw(image)
            midx, midy = (args.size - 1) / 2, (height - 1) / 2
            draw.line((midx - 8, midy, midx + 8, midy), fill="grey", width=1)
            draw.line((midx, midy - 8, midx, midy + 8), fill="grey", width=1)
            arm_x = args.arm_target_cx * (args.size - 1)
            arm_y = args.arm_target_cy * (height - 1)
            draw.line((arm_x, 0, arm_x, height - 1), fill="cyan", width=1)
            draw.line((arm_x - 12, arm_y, arm_x + 12, arm_y), fill="cyan", width=3)
            draw.text((max(0, arm_x - 80), max(0, arm_y - 20)), "ARM PICKUP TARGET", fill="cyan")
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
                    is_bucket = detection_name(detection) == "basket1"
                    reference_x = args.arm_target_cx if is_bucket else .5
                    reference_y = args.arm_target_cy if is_bucket else .5
                    dx = location['cx'] - reference_x
                    dy = location['cy'] - reference_y
                    horizontal = "ALIGNED" if abs(dx) <= .025 else "LEFT" if dx < 0 else "RIGHT"
                    vertical = "LEVEL" if abs(dy) <= .025 else "ABOVE" if dy < 0 else "BELOW"
                    reference = "arm pickup target (near view)" if is_bucket else "camera centre"
                    draw.line((reference_x * (args.size - 1), reference_y * (height - 1), x, y), fill="yellow", width=2)
                    draw.ellipse((x - 5, y - 5, x + 5, y + 5), fill="lime")
                    position.set(
                        f"{detection_name(detection)}: {horizontal} / {vertical} relative to {reference}\n"
                        f"Centre: ({location['cx'] * source_width:.0f}, "
                        f"{location['cy'] * source_height:.0f}) px in {source_width}×{source_height} image\n"
                        f"Offset from {reference}: {dx * source_width:+.0f} px right, "
                        f"{dy * source_height:+.0f} px down\n"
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
