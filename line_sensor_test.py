"""Read XRP line sensors without moving the robot (MicroPython)."""

from XRPLib.defaults import reflectance
import time

print("Line sensor test: readings every 0.5 seconds for 30 seconds")
print("Move the sensors over the light surface and black tape.")

for _ in range(60):
    left = reflectance.get_left()
    right = reflectance.get_right()
    print("Left: {:.2f}  Right: {:.2f}".format(left, right))
    time.sleep(0.5)

print("Test finished")
