"""Own the drivetrain and arbitrate line following versus voice actions."""

LINK_TIMEOUT_MS = 3000


class Mission:
    def __init__(self, drive, line, voice, clock, report, pickup=None):
        self.drive, self.line, self.voice = drive, line, voice
        self.clock, self.report = clock, report
        self.pickup = pickup
        self.state = 'STOPPED'
        self.armed = False
        self.last_ping = None
        self.last_sequence = None
        self.stop()

    def stop(self):
        self.line.stop()
        self.voice.stop()
        if self.pickup is not None:
            self.pickup.stop()
        self.drive.set_speed(0, 0)
        self.drive.set_effort(0, 0)
        self.state = 'STOPPED'
        self.armed = False

    def link_ok(self, now):
        return self.last_ping is not None and 0 <= self.clock.ticks_diff(now, self.last_ping) < LINK_TIMEOUT_MS

    def handle(self, message):
        now = self.clock.ticks_ms()
        if message == 'KWS_TEST_PING':
            self.last_ping = now
            self.report('KWS_TEST_PONG')
        elif message == 'STOP':
            self.stop()
            self.report('GRADE_C_STOPPED,requested')
        elif message == 'ARM':
            if self.state == 'STOPPED' and self.link_ok(now):
                self.armed = True
                self.report('GRADE_C_ARMED')
            else:
                self.report('GRADE_C_REJECTED,ARM')
        elif message == 'PICKUP':
            if self.state != 'STOPPED' or not self.link_ok(now) or self.pickup is None:
                self.report('GRADE_C_REJECTED,PICKUP')
                return
            self.armed = True
            self.pickup.start(now)
            self.state = 'PICKUP'
            self.report('GRADE_C_STATE,PICKUP')
        elif message == 'FOLLOW_LINE':
            if self.state != 'STOPPED' or not self.link_ok(now):
                self.report('GRADE_C_REJECTED,FOLLOW_LINE')
                return
            self.line.start(now)
            self.armed = True
            self.state = 'FOLLOW_LINE'
            self.report('GRADE_C_STATE,FOLLOW_LINE')
        elif message.startswith('KWS_TEST_CMD,'):
            fields = message.split(',')
            if len(fields) != 3 or not fields[1].isdigit() or fields[2] not in ('go', 'left', 'right', 'down'):
                return
            seq, word = fields[1], fields[2]
            if (not self.armed or not self.link_ok(now) or self.state in ('VOICE', 'PICKUP') or seq == self.last_sequence or
                    not self.voice.can_accept(now)):
                self.voice.last_word_seen = now
                self.report('KWS_TEST_REJECTED,{},{}'.format(seq, word))
                return
            self.line.stop()
            if self.voice.start(word, now):
                self.last_sequence = seq
                self.state = 'VOICE'
                self.report('KWS_TEST_ACK,{},{}'.format(seq, word))

    def update(self):
        now = self.clock.ticks_ms()
        if self.armed and not self.link_ok(now):
            self.stop()
            self.report('GRADE_C_FAULT,link_lost')
            return
        if self.state == 'FOLLOW_LINE':
            error = self.line.update(now)
            if error:
                self.stop()
                self.report('GRADE_C_FAULT,{}'.format(error))
        elif self.state == 'VOICE':
            if self.voice.update(now):
                self.state = 'STOPPED'
                self.report('KWS_TEST_COMPLETE')
                self.report('GRADE_C_STATE,STOPPED')
        elif self.state == 'PICKUP':
            if self.pickup.update(now):
                self.stop()
                self.report('PICKUP_COMPLETE,unverified')
                self.report('GRADE_C_STATE,STOPPED')
        else:
            # Release the repeated-keyword latch while stopped.
            self.voice.update(now)
