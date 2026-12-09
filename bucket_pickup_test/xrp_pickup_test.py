"""One-shot, heartbeat-supervised pickup test. Run on XRP; not as main.py."""
import sys
import time
import uselect
from XRPLib.defaults import drivetrain, servo_one
from pickup_motion import PickupFault, run_pickup

HEARTBEAT_TIMEOUT_MS = 2000
poller = uselect.poll()
poller.register(sys.stdin, uselect.POLLIN)
rx = ""
last_heartbeat = None
abort_requested = False
start_requested = False


def service_input():
    global rx, last_heartbeat, abort_requested, start_requested
    while poller.poll(0):
        c = sys.stdin.read(1)
        if not c:
            break
        if c in "\r\n":
            line, rx = rx, ""
            if line == "PICKUP_HEARTBEAT":
                last_heartbeat = time.ticks_ms()
                print("PICKUP_ALIVE")
            elif line == "PICKUP_ABORT":
                abort_requested = True
            elif line == "PICKUP_START":
                start_requested = True
        elif len(rx) < 80:
            rx += c
        else:
            rx = ""


def check_link():
    service_input()
    if abort_requested:
        raise PickupFault("operator abort")
    if last_heartbeat is None or time.ticks_diff(time.ticks_ms(), last_heartbeat) >= HEARTBEAT_TIMEOUT_MS:
        raise PickupFault("heartbeat lost")


drivetrain.set_speed(0, 0)
drivetrain.set_effort(0, 0)
print("PICKUP_READY,one_shot")
try:
    while not start_requested:
        service_input()
        if abort_requested:
            raise PickupFault("operator abort")
        time.sleep_ms(20)
    check_link()
    run_pickup(drivetrain, servo_one, check_link)
except Exception as exc:
    print("PICKUP_FAULT,{}".format(exc))
finally:
    drivetrain.set_effort(0, 0)
    print("PICKUP_STOPPED")
