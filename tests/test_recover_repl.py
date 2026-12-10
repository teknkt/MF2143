import unittest

from integration.recover_repl import RAW_PROMPT, recover_transport


class Port:
    def __init__(self): self.writes = []
    def reset_input_buffer(self): pass
    def write(self, data): self.writes.append(data)
    def flush(self): pass


class RecoveryTests(unittest.TestCase):
    def test_consumed_interrupt_retries_then_resets_only_in_confirmed_raw_repl(self):
        port = Port()
        replies = iter([None, RAW_PROMPT, b'MPY: soft reboot\r\n' + RAW_PROMPT, b'>>> '])
        recover_transport(port, wait=lambda *args: next(replies), sleep=lambda _: None)
        self.assertEqual(port.writes, [b'\r\x03', b'\r\x01', b'\r\x03', b'\r\x01', b'\x04', b'\r\x02'])

    def test_no_reset_is_sent_without_raw_repl_acknowledgement(self):
        port = Port()
        with self.assertRaises(RuntimeError):
            recover_transport(port, wait=lambda *args: None, sleep=lambda _: None)
        self.assertEqual(len(port.writes), 40)
        self.assertNotIn(b'\x04', port.writes)

    def test_missing_reboot_acknowledgement_stops_without_another_reset(self):
        port = Port()
        replies = iter([RAW_PROMPT, None])
        with self.assertRaises(RuntimeError):
            recover_transport(port, wait=lambda *args: next(replies), sleep=lambda _: None)
        self.assertEqual(port.writes.count(b'\x04'), 1)
        self.assertNotIn(b'\r\x02', port.writes)
