"""XRP Grade C controller. Start stopped; see README before hardware use."""
import sys
import time
import uselect
from XRPLib.defaults import drivetrain, reflectance, imu, servo_one
from communication import LineReceiver
from line_following import LineFollower
from mission import Mission
from voice_control import VoiceActions


def main():
    receiver = LineReceiver(sys.stdin, uselect)
    line = LineFollower(drivetrain, reflectance, imu, time)
    voice = VoiceActions(drivetrain, servo_one, time)
    mission = Mission(drivetrain, line, voice, time, print)
    print('GRADE_C_READY,STOPPED')
    print('Send KWS_TEST_PING and FOLLOW_LINE to begin line following.')
    try:
        while True:
            for message in receiver.read_lines():
                mission.handle(message)
            mission.update()
            time.sleep_ms(20)
    finally:
        mission.stop()
        print('GRADE_C_STOPPED')


if __name__ == '__main__':
    main()
