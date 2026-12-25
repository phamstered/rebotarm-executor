#!/usr/bin/env python3
"""Read the little-endian motor_timing_trace dump. No hardware access."""
import argparse
import csv
import json
from pathlib import Path
import struct

EVENTS = """usb_rx usb_read usb_drop usb_tx_queue usb_tx_done callback accept reject
identity owner select overwrite repeat axis_queue batch_ok batch_fail can_queue
can_rx can_pop can_drop feedback snapshot publish ping sync service session control
skip stop_drain rx_lost stop_request stream""".split()
METRICS = """usb_wake can_rx_queue dispatch first_batch step irq_mask publish_work
ping_work sync_work service_work stop_wait decode_to_snapshot period rx_work spin_work""".split()


def histogram(bins, limits, maximum, ambiguous):
    count = sum(bins)

    def quantile(p):
        rank = (count * p + 99) // 100
        for n, bound in zip(bins, [*limits, maximum]):
            rank -= n
            if rank <= 0:
                return min(bound, maximum) if count else None

    return dict(count=count, ambiguous=ambiguous, p50=quantile(50),
                p95=quantile(95), p99=quantile(99), max=maximum if count else None)


def decode(data):
    if len(data) < 32:
        raise ValueError('truncated header')
    magic, hz, capacity, ne, nm, written, replaced, nb = struct.unpack_from('<8I', data)
    if (magic != 0x31544D52 or hz < 1000000 or hz % 1000000 or
            (ne, nm, nb, capacity) != (len(EVENTS), len(METRICS), 32, 8192)):
        raise ValueError('unknown capture layout or disabled cycle counter')
    if len(data) != 4 * (8 + ne + nb - 1 + nm * (nb + 2) + capacity * 7):
        raise ValueError('incomplete or oversized capture')
    counts = dict(zip(EVENTS, struct.unpack_from(f'<{ne}I', data, 32)))
    if sum(counts.values()) != written or replaced != max(0, written - capacity):
        raise ValueError('inconsistent counters, live dump or serial rollover')
    offset = 32 + ne * 4
    limits = list(struct.unpack_from(f'<{nb-1}I', data, offset))
    if sorted(set(limits)) != limits or not limits[0]:
        raise ValueError('invalid histogram bounds')
    offset += 4 * (nb - 1)
    metrics = {}
    for name in METRICS:
        *bins, peak, ambiguous = struct.unpack_from(f'<{nb+2}I', data, offset)
        metrics[name] = histogram(bins, limits, peak * 1e6 / hz, ambiguous)
        offset += 4 * (nb + 2)
    events = []
    for index in range(replaced, written):
        values = struct.unpack_from('<7I', data, offset + 28 * (index % capacity))
        serial, tick, cycles, kind, sequence, a, b = values
        if serial != index + 1 or kind >= ne:
            raise ValueError(f'uncommitted or corrupt trace at serial {index + 1}')
        events.append((serial, tick, cycles, EVENTS[kind], sequence, a, b))
    return dict(hz=hz, written=written, overwritten=replaced, counters=counts,
                unit='us', metrics=metrics), events


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dump', type=Path)
    parser.add_argument('--csv', type=Path, help='export retained raw events')
    parser.add_argument('--baseline', type=Path, help='compare same-clock P99, no cross-clock sums')
    args = parser.parse_args()
    report, events = decode(args.dump.read_bytes())
    if args.csv:
        with args.csv.open('w', newline='') as output:
            writer = csv.writer(output)
            writer.writerow(['serial', 'tick_ms', 'cycles', 'event', 'sequence', 'a', 'b'])
            writer.writerows(events)
    if args.baseline:
        baseline, _ = decode(args.baseline.read_bytes())
        if baseline['hz'] != report['hz']:
            parser.error('different CPU clock rates')
        report['baseline_counters'] = baseline['counters']
        for key, metric in report['metrics'].items():
            previous = baseline['metrics'][key]
            metric['baseline'] = previous
            if (previous['p99'] and metric['count'] and not previous['ambiguous']
                    and not metric['ambiguous']):
                metric['p99_change_pct'] = round(100 * (metric['p99'] / previous['p99'] - 1), 2)
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
