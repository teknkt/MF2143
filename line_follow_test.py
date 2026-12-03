"""Short, supervised line-following experiment for XRP MicroPython.

Assumes black readings are high and both sensors see black when centred.
Calibrate on the actual course.
"""

from XRPLib.defaults import drivetrain, reflectance
import time

BLACK_MIN = 0.80
WHITE_MAX = 0.40
FORWARD = 0.30
SLOW_WHEEL = 0.10
SEARCH_SECONDS = 10

print("Starting in 3 seconds. Place the robot on the line.")
time.sleep(3)
search_start = None

try:
    while True:
        left = reflectance.get_left()
        right = reflectance.get_right()
        left_black = left > BLACK_MIN
        right_black = right > BLACK_MIN
        left_white = left < WHITE_MAX
        right_white = right < WHITE_MAX

        if left_black and right_black:
            search_start = None
            drivetrain.set_effort(FORWARD, FORWARD)
        elif left_black and not right_black:
            search_start = None
            drivetrain.set_effort(SLOW_WHEEL, FORWARD)
        elif right_black and not left_black:
            search_start = None
            drivetrain.set_effort(FORWARD, SLOW_WHEEL)
        elif left_white and right_white:
            print("Both sensors white: stopping")
            break
        else:
            print("Intermediate sensor reading:", left, right)
            if search_start is None:
                search_start = time.ticks_ms()
            if time.ticks_diff(time.ticks_ms(), search_start) >= SEARCH_SECONDS * 1000:
                print("Search timed out: stopping")
                break
            # Higher reading indicates the darker side; rotate towards it.
            if left > right:
                drivetrain.set_effort(-SLOW_WHEEL, SLOW_WHEEL)
            else:
                drivetrain.set_effort(SLOW_WHEEL, -SLOW_WHEEL)

        time.sleep_ms(20)
finally:
    drivetrain.set_effort(0, 0)
    print("Motors stopped")
