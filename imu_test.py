"""Read IMU yaw for 20 seconds; no motor commands."""
from XRPLib.defaults import imu
import time

print("Hold still while the IMU initializes, then rotate the robot by hand.")
start = time.ticks_ms()
while time.ticks_diff(time.ticks_ms(), start) < 20000:
    print("Yaw: {:.2f} degrees".format(imu.get_yaw()))
    time.sleep(0.5)
print("IMU test finished")
