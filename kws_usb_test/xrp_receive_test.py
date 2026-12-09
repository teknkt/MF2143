"""Motor-free USB serial test. Run on XRP; does not save or change main.py."""
import sys
import time
import uselect

poller = uselect.poll()
poller.register(sys.stdin, uselect.POLLIN)
allowed = ("left", "right", "go", "down")
buffer = ""
print("XRP_TEST_READY")
while True:
    if poller.poll(20):
        char = sys.stdin.read(1)
        if not char:
            continue
        if char in "\r\n":
            line = buffer.strip()
            buffer = ""
            if line == "KWS_TEST_PING":
                print("XRP_TEST_PONG")
            elif line.startswith("KWS_TEST_CMD,"):
                fields = line.split(",")
                if len(fields) == 3 and fields[1].isdigit() and fields[2] in allowed:
                    print("XRP_TEST_ACK,{},{}".format(fields[1], fields[2]))
        elif len(buffer) < 100:
            buffer += char
        else:
            buffer = ""
    else:
        time.sleep_ms(5)
