"""Bounded USB REPL recovery using control bytes, never filesystem writes.

A timer callback can consume the single KeyboardInterrupt sent by mpremote.
Space interrupt attempts apart, confirm raw REPL, then soft-reset there so
the saved main.py is not executed. No application Python code is transmitted.
"""

import time


RAW_PROMPT = b'raw REPL; CTRL-B to exit\r\n>'


def wait_for(port, marker, seconds, clock=time.monotonic):
    deadline = clock() + seconds
    data = b''
    while clock() < deadline:
        data = (data + port.read(min(max(port.in_waiting, 1), 4096)))[-8192:]
        if marker in data:
            return data
    return None


def recover_transport(port, wait=wait_for, sleep=time.sleep):
    port.reset_input_buffer()
    for _ in range(20):
        port.write(b'\r\x03')  # Spaced Ctrl-C, not one long pending interrupt.
        port.flush()
        sleep(.12)
        port.write(b'\r\x01')  # Ctrl-A: request raw REPL.
        port.flush()
        if wait(port, RAW_PROMPT, .25) is not None:
            break
    else:
        raise RuntimeError('XRP did not reach raw REPL; no reset or program upload was attempted')
    # Ctrl-D is safe here ONLY because raw REPL was positively acknowledged.
    # Unlike a physical reset/friendly Ctrl-D, this does not launch main.py.
    port.write(b'\x04')
    port.flush()
    reboot = wait(port, RAW_PROMPT, 4)
    if reboot is None or b'soft reboot' not in reboot:
        raise RuntimeError('Raw soft-reset acknowledgement missing; stop and inspect before retrying')
    port.write(b'\r\x02')  # Return to idle friendly REPL for normal mpremote.
    port.flush()
    if wait(port, b'>>> ', 2) is None:
        raise RuntimeError('Friendly REPL not acknowledged after reset')


def recover(port):
    import serial
    print('Interrupting old XRP program; raw-REPL soft reset only. Keep motor power off.', flush=True)
    with serial.Serial(port, baudrate=115200, timeout=.05, write_timeout=1, exclusive=True) as connection:
        recover_transport(connection)
    print('REPL_RECOVERED: old program stopped, RAM reset; saved main.py unchanged. Do not press RESET before the preview.', flush=True)
