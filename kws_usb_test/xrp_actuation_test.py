"""Continuous voice action test with bounded motion and repeated-word lockout."""
import sys
import time
import uselect
from XRPLib.defaults import drivetrain, servo_one

# Adjust only after checking the actual arm and its safe mechanical limits.
# Absolute targets are provisional, not verified physical end stops.
SERVO_START_ANGLE = 150
SERVO_DOWN_ANGLE = 200
SERVO_UP_ANGLE = 150
SERVO_WAIT_MS = 1000
MOTOR_EFFORT = 0.18
MOTION_MS = 3000
COOLDOWN_MS = 5000
RELEASE_QUIET_MS = 2500
LINK_TIMEOUT_MS = 3000

poller = uselect.poll()
poller.register(sys.stdin, uselect.POLLIN)
buffer = ""
busy_until = None
cooldown_until = None
servo_raise_at = None
servo_lower_at = None
last_word_seen = None
latched = False
last_ping = None

drivetrain.set_speed(0, 0)
drivetrain.set_effort(0, 0)
print("XRP_TEST_READY: motors stopped; servo not commanded")
try:
    while True:
        now = time.ticks_ms()
        if busy_until is not None and (last_ping is None or time.ticks_diff(now, last_ping) >= LINK_TIMEOUT_MS):
            drivetrain.set_effort(0, 0)
            busy_until = None
            servo_raise_at = None
            servo_lower_at = None
            print("XRP_TEST_COMPLETE,link_lost_motors_stopped")
        if servo_lower_at is not None and time.ticks_diff(now, servo_lower_at) >= 0:
            servo_one.set_angle(SERVO_DOWN_ANGLE)
            servo_lower_at = None
            print("XRP_TEST_SERVO,angle_{}".format(SERVO_DOWN_ANGLE))
        if servo_raise_at is not None and time.ticks_diff(now, servo_raise_at) >= 0:
            servo_one.set_angle(SERVO_UP_ANGLE)
            servo_raise_at = None
            print("XRP_TEST_SERVO,angle_{}".format(SERVO_UP_ANGLE))
        if busy_until is not None and time.ticks_diff(now, busy_until) >= 0:
            drivetrain.set_effort(0, 0)
            busy_until = None
            print("XRP_TEST_COMPLETE")
        if latched and last_word_seen is not None and time.ticks_diff(now, last_word_seen) >= RELEASE_QUIET_MS:
            latched = False
        if not poller.poll(20):
            continue
        char = sys.stdin.read(1)
        if not char:
            continue
        if char not in "\r\n":
            buffer = buffer + char if len(buffer) < 100 else ""
            continue
        line, buffer = buffer.strip(), ""
        if line == "KWS_TEST_PING":
            last_ping = now
            print("XRP_TEST_PONG")
        elif line.startswith("KWS_TEST_CMD,"):
            fields = line.split(",")
            if len(fields) != 3 or not fields[1].isdigit() or fields[2] not in ("left", "right", "go", "down"):
                continue
            seq, word = fields[1], fields[2]
            last_word_seen = now
            if (latched or busy_until is not None or last_ping is None
                    or time.ticks_diff(now, last_ping) >= LINK_TIMEOUT_MS
                    or (cooldown_until is not None and time.ticks_diff(now, cooldown_until) < 0)):
                print("XRP_TEST_REJECTED,{},{}".format(seq, word))
                continue
            latched = True
            cooldown_until = time.ticks_add(now, COOLDOWN_MS)
            print("XRP_TEST_ACK,{},{}".format(seq, word))
            if word == "down":
                # First movement may be large: actual startup angle is unknown.
                servo_one.set_angle(SERVO_START_ANGLE)
                print("XRP_TEST_SERVO,angle_{}".format(SERVO_START_ANGLE))
                servo_lower_at = time.ticks_add(now, SERVO_WAIT_MS)
                servo_raise_at = time.ticks_add(now, SERVO_WAIT_MS * 2)
                busy_until = time.ticks_add(now, SERVO_WAIT_MS * 3)
            else:
                if word == "go":
                    drivetrain.set_effort(MOTOR_EFFORT, MOTOR_EFFORT)
                elif word == "left":
                    drivetrain.set_effort(-MOTOR_EFFORT, MOTOR_EFFORT)
                else:
                    drivetrain.set_effort(MOTOR_EFFORT, -MOTOR_EFFORT)
                busy_until = time.ticks_add(now, MOTION_MS)
finally:
    drivetrain.set_effort(0, 0)
    print("Motors stopped")
