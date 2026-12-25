#!/usr/bin/env python3
from pathlib import Path
import re
import subprocess
import tempfile

from decode_motor_timing import decode, EVENTS


def main():
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / 'timing'
        subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-IUser',
                        'scripts/test_motor_timing.c', '-o', str(exe)], check=True)
        raw = subprocess.check_output([str(exe)])
        report, events = decode(raw)
        assert report['metrics']['first_batch']['p99'] == 1
        assert report['metrics']['stop_wait']['ambiguous'] == 1
        assert report['metrics']['usb_wake']['p50'] == 50
        assert report['metrics']['usb_wake']['p99'] == 100
        assert len(events) == 8192 and events[0][0] == report['overwritten'] + 1
        assert [e[3] for e in events[-3:]] == ['batch_fail', 'stop_request', 'stop_drain']
        assert report['counters']['batch_fail'] == 1 and report['counters']['batch_ok'] == 1
        names = re.findall(r'MT_([A-Z_]+)', Path('User/motor_timing.h').read_text().split('MT_EVENT_COUNT')[0])
        assert EVENTS == [name.lower() for name in names]
        for invalid in (raw[:5], raw[:-1], bytes(len(raw)), raw[:-28] + bytes(28)):
            try:
                decode(invalid)
            except ValueError:
                continue
            raise AssertionError('corrupt trace accepted')
    print('PASS timing rollover, overwrite, incomplete batch, decoder and ambiguity')


if __name__ == '__main__':
    main()
