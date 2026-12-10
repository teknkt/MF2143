#!/usr/bin/env python3
"""Combine live vision and optional KWS events without sending robot commands."""

import argparse
import json
import queue
import threading
import time
from urllib.request import ProxyHandler, Request, build_opener

from integration.mission import Mission
from xrp_usb_command_bridge import PREDICTION_PATTERN


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="10.10.10.1", help="Coral detector USB IP")
    parser.add_argument("--kws-port", help="Optional serial output from a running KWS app")
    args = parser.parse_args()
    events = queue.Queue(maxsize=32)
    stop = threading.Event()
    mission = Mission()

    def publish(event):
        try:
            events.put_nowait(event)
        except queue.Full:
            pass  # This is logging-only; no motion or actuator connections exist.

    def vision():
        sequence = 0
        opener = build_opener(ProxyHandler({}))
        while not stop.is_set():
            began = time.monotonic()
            try:
                request = Request("http://{}:80/jsonrpc".format(args.host),
                    data=json.dumps({"id": 1, "jsonrpc": "2.0", "method": "detect_from_camera", "params": []}).encode(),
                    headers={"Content-Type": "application/json"})
                with opener.open(request, timeout=3) as response:
                    reply = json.loads(response.read())
                if "error" in reply:
                    raise ValueError(reply["error"])
                result = reply["result"]
                detections = result.get("detections")
                if not isinstance(detections, list):
                    detections = [result["detection"]] if result.get("detection") else []
                sequence += 1
                publish({"kind": "vision", "detections": detections,
                         "sequence": sequence, "captured_at": began})
            except Exception as error:
                publish({"kind": "error", "source": "vision", "message": str(error)})
            stop.wait(max(0.1, 1 - (time.monotonic() - began)))

    def voice():
        import serial
        try:
            with serial.Serial(args.kws_port, 115200, timeout=0.25) as console:
                buffer = bytearray()
                while not stop.is_set():
                    data = console.read(4096)
                    buffer.extend(data)
                    while b"\n" in buffer:
                        line, remainder = buffer.split(b"\n", 1)
                        buffer = bytearray(remainder)
                        match = PREDICTION_PATTERN.search(line.decode(errors="replace"))
                        if match:
                            publish({"kind": "voice", "label": match.group(1).lower(),
                                     "score": float(match.group(2)), "captured_at": time.monotonic()})
                    if len(buffer) > 4096:
                        buffer = buffer[-1024:]
        except Exception as error:
            publish({"kind": "error", "source": "KWS", "message": str(error)})

    def keyboard():
        while not stop.is_set():
            try:
                command = input().strip().upper()
            except EOFError:
                return
            publish({"kind": "keyboard", "command": command})
            if command == "QUIT":
                return

    print("DRY RUN ONLY: no XRP connection, motor writes, or servo calls.")
    print("Type START, STOP, RESUME, LEFT, RIGHT, GO, DOWN, or QUIT.")
    print("Typed words test routing only; they are NOT evidence of working speech recognition.")
    print("KWS source: " + (args.kws_port or "not connected; vision-only dry run"))
    threading.Thread(target=vision, daemon=True).start()
    threading.Thread(target=keyboard, daemon=True).start()
    if args.kws_port:
        threading.Thread(target=voice, daemon=True).start()

    def show(action):
        if action:
            print(json.dumps({"dry_run": True, "state": mission.state, "proposal": action}), flush=True)

    try:
        while not stop.is_set():
            now = time.monotonic()
            try:
                event = events.get(timeout=0.1)
            except queue.Empty:
                show(mission.tick(now))
                continue
            now = time.monotonic()
            if event["kind"] == "keyboard":
                command = event["command"]
                if command == "QUIT":
                    break
                if command in ("START", "RESUME"):
                    show(mission.start_following())
                elif command == "STOP":
                    show(mission.stop("Operator stop"))
                else:
                    show(mission.keyword(command.lower(), 1.0, now))
            elif event["kind"] == "vision":
                show(mission.vision(event["detections"], event["sequence"], event["captured_at"], now))
            elif event["kind"] == "voice":
                if now - event["captured_at"] <= 2.5 or event["label"] == "down":
                    show(mission.keyword(event["label"], event["score"], now))
            else:
                print(json.dumps(event), flush=True)
                show(mission.stop("Input source failed"))
            show(mission.tick(now))
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        show(mission.stop("Dry run ended"))


if __name__ == "__main__":
    main()
