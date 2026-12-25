"""Pure counters and checks shared by the DISABLE-only ROS load probe and tests."""
from collections import deque
from math import ceil

LABELS = (
    'schema', 'session_generation', 'last_exit_reason', 'last_spin_rc',
    'last_ping_rc', 'consecutive_ping_failures', 'consecutive_spin_failures',
    'spin_failure_count', 'ping_failure_count', 'publish_failure_count',
    'usb_rx_overflow_count', 'usb_write_timeout_count', 'joint_state_publish_count',
    'max_joint_state_publish_gap_ms', 'usb_tx_overflow_count', 'usb_tx_high_water_mark',
    'clock_state', 'clock_age_ms', 'clock_successes', 'clock_failures',
    'clock_duration_ms', 'max_clock_duration_ms', 'clock_generation', 'clock_correction_ms')
MASK = 0xffffffff
# MotorControlStatus.PROTOCOL_VERSION describes the original layout. The
# firmware publishes the masked-command capability in the runtime field.
CONTROL_PROTOCOL = 4


def check_diagnostics(data, before=None, previous=None):
    if len(data) != len(LABELS) or data[0] != 2:
        raise RuntimeError('expected exactly 24 diagnostics v2 words')
    if data[2] or data[5] or data[6] or data[16] != 1 or data[17] >= 15000:
        raise RuntimeError(f'unhealthy session or clock: {dict(zip(LABELS, data))}')
    if before is not None:
        for i in (1, 7, 8, 9, 10, 11, 14, 19, 22):
            if data[i] != before[i]:
                raise RuntimeError(f'{LABELS[i]} changed {before[i]} -> {data[i]}')
    if previous is not None:
        for i in (12, 18):
            delta = (data[i] - previous[i]) & MASK
            if delta >= 2**31 or (i == 12 and not delta):
                raise RuntimeError(f'stale or reset {LABELS[i]}')


class Gap:
    def __init__(self, now):
        self.last = now
        self.count = 0
        self.peak = 0.

    def record(self, now):
        self.peak = max(self.peak, now - self.last)
        self.last = now
        self.count += 1

    def check(self, now, limit, name):
        gap = max(self.peak, now - self.last)
        if gap > limit:
            raise RuntimeError(f'{name} gap {gap * 1000:.1f} ms')
        return gap


class Acknowledgements:
    """HardwareStatus is a snapshot. Missing intermediate sequences are unobserved."""
    def __init__(self, accepted, now):
        self.accepted = self.sent = accepted
        self.times = deque()
        self.latency_us = []
        self.sent_count = 0
        self.progress = Gap(now)

    def issue(self, now):
        self.sent = ((self.sent + 1) & MASK) or 1
        self.times.append((self.sent, now))
        self.sent_count += 1
        return self.sent

    def observe(self, sequence, now):
        if sequence == self.accepted:
            return
        while self.times:
            candidate, sent_at = self.times.popleft()
            if candidate == sequence:
                self.accepted = sequence
                self.latency_us.append(round((now - sent_at) * 1e6))
                self.progress.record(now)
                return
        raise RuntimeError(f'unexpected or regressed sequence {sequence}')

    def check(self, now, period, final=False):
        self.progress.check(now, max(.1, period * 2.5), 'acknowledgement')
        if final and (not self.sent_count or self.accepted != self.sent or
                      len(self.latency_us) < .5 * self.sent_count):
            raise RuntimeError('last DISABLE unconfirmed or fewer than half the sequences observed')

    def report(self):
        samples = sorted(self.latency_us)
        stats = {f'p{p}': samples[ceil(len(samples) * p / 100) - 1] for p in (50, 95, 99)}
        return dict(sent=self.sent_count, observed=len(samples), unobserved=self.sent_count - len(samples),
                    last=self.accepted, first_status_us=dict(stats, max=samples[-1]))
