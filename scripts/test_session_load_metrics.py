#!/usr/bin/env python3
import unittest
from pathlib import Path

from session_load_metrics import Acknowledgements, CONTROL_PROTOCOL, Gap, MASK, check_diagnostics


class LoadMetricsTest(unittest.TestCase):
    def test_runtime_protocol_matches_firmware(self):
        source = (Path(__file__).resolve().parents[1] / 'Core/Src/freertos.c').read_text()
        self.assertIn(f'motor_control_message.protocol_version = {CONTROL_PROTOCOL};', source)

    def test_ack_sequence_rollover_and_snapshot_skip(self):
        acks = Acknowledgements(MASK - 1, 0)
        self.assertEqual(acks.issue(.004), MASK)
        self.assertEqual(acks.issue(.008), 1)
        acks.observe(1, .012)
        acks.observe(1, .016)
        acks.check(.016, .004, final=True)
        self.assertEqual(acks.report()['unobserved'], 1)
        self.assertEqual(acks.report()['first_status_us']['p99'], 4000)
        with self.assertRaises(RuntimeError):
            acks.observe(MASK, .020)

    def test_missing_progress_and_partial_tail(self):
        acks = Acknowledgements(10, 0)
        acks.issue(.01)
        acks.observe(10, .095)
        with self.assertRaises(RuntimeError):
            acks.check(.101, .01)
        with self.assertRaises(RuntimeError):
            acks.check(.05, .01, final=True)
        acks.observe(11, .11)
        with self.assertRaises(RuntimeError):
            acks.check(.111, .01)
        gap = Gap(0)
        gap.record(.01)
        with self.assertRaises(RuntimeError):
            gap.check(.111, .1, 'feedback')

    def test_diagnostics_must_progress_and_reject_transient_errors(self):
        before = [2, 1] + [0] * 22
        before[16] = 1
        before[12] = MASK
        check_diagnostics(before)
        after = before.copy()
        after[12] = 245
        check_diagnostics(after, before, before)
        for bad in (after[:16], before):
            with self.assertRaises(RuntimeError):
                check_diagnostics(bad, before, before)
        for index in (0, 1, 2, 5, 6, 7, 8, 9, 10, 11, 14, 16, 17, 19, 22):
            bad = after.copy()
            bad[index] += 15000
            with self.assertRaises(RuntimeError):
                check_diagnostics(bad, before, before)

    def test_thirty_minute_sequence_space(self):
        acks = Acknowledgements(MASK - 300, 0.)
        for i in range(450000):
            now = i / 250.
            seq = acks.issue(now)
            acks.observe(seq, now + .003)
        acks.check(1800., .004, final=True)
        self.assertEqual(acks.report()['observed'], 450000)
        self.assertEqual(acks.report()['first_status_us']['max'], 3000)


if __name__ == '__main__':
    unittest.main()
