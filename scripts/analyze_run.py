#!/usr/bin/env python3
"""
analyze_run.py - read a platoon run recorded with record_run.sh, without ROS.

Usage:
    python3 analyze_run.py runs/straight_01            (folder from record_run.sh)
    python3 analyze_run.py runs/straight_01/bag/bag_0.mcap
    python3 analyze_run.py <run> --step 0.5            (timeline every 0.5 s, default)
    python3 analyze_run.py <run> --debug follower1     (print mpc_debug for one car)
    python3 analyze_run.py <run> --from 55 --to 80     (only this time window)

What it does:
  1. Writes one CSV per topic into <run>/csv/ (time in seconds from the start of
     the recording + the values, with a header row). These can be loaded in MATLAB
     with readtable('<run>/csv/follower1_mpc_debug.csv').
  2. Prints a summary per topic (count, min, max, last value).
  3. Prints a timeline with the speed, encoder ticks, throttle and front gap of
     all three cars side by side.

Only the Python standard library is used. The bag must be stored as MCAP
without compression (the default for ros2 bag record on Jazzy).
"""
import argparse
import bisect
import csv
import os
import struct
import sys
from collections import defaultdict

# Column names of /followerX/mpc_debug, in the order mpc2.py publishes them.
MPC_DEBUG_COLS = ['gap', 'gap_ref', 'vrel', 'v', 'vf', 'u', 'slack', 'dhat',
                  'solve_ms', 'gap_rear', 'brake']


# ---------------------------------------------------------------- MCAP reading
def _string(buf, o):
    n = struct.unpack_from('<I', buf, o)[0]
    return buf[o + 4:o + 4 + n].decode(), o + 4 + n


def read_mcap(path):
    """Return {topic: [(time_ns, raw_cdr_bytes), ...]}."""
    data = open(path, 'rb').read()
    if data[:8] != b'\x89MCAP0\r\n':
        sys.exit(f'{path} is not an MCAP file')
    channels, msgs = {}, defaultdict(list)

    def parse(buf):
        o = 0
        while o + 9 <= len(buf):
            op = buf[o]
            n = struct.unpack_from('<Q', buf, o + 1)[0]
            rec = buf[o + 9:o + 9 + n]
            o += 9 + n
            if op == 0x04:                                   # Channel
                cid = struct.unpack_from('<H', rec, 0)[0]
                topic, _ = _string(rec, 4)
                channels[cid] = topic
            elif op == 0x05:                                 # Message
                cid, _seq, log_time, _pub = struct.unpack_from('<HIQQ', rec, 0)
                msgs[cid].append((log_time, rec[22:]))
            elif op == 0x06:                                 # Chunk
                p = 28
                comp, p = _string(rec, p)
                size = struct.unpack_from('<Q', rec, p)[0]
                inner = rec[p + 8:p + 8 + size]
                if comp == '':
                    parse(inner)
                elif comp == 'zstd':
                    import zstandard
                    parse(zstandard.ZstdDecompressor().decompress(inner, max_output_size=1 << 30))
                else:
                    sys.exit(f'Compression {comp} is not supported')
            elif op == 0x02:                                 # Footer
                break

    parse(data[8:])
    return {channels[c]: m for c, m in msgs.items() if c in channels}


# ---------------------------------------------------------------- CDR decoding
def _align(o, a):
    return o + (-o) % a


def decode(topic, raw):
    """Decode the few message types used in the platoon. Returns a list of numbers."""
    b = raw[4:]                                              # skip CDR header
    if topic.endswith('mpc_debug'):                          # Float32MultiArray
        ndim = struct.unpack_from('<I', b, 0)[0]
        o = 4
        for _ in range(ndim):                                # skip layout dims
            _, o = _string(b, o)
            o = _align(o, 4) + 8
        o += 4                                               # data_offset
        n = struct.unpack_from('<I', b, o)[0]
        return list(struct.unpack_from(f'<{n}f', b, o + 4))
    if topic.endswith('sonar_dist'):                         # sensor_msgs/Range
        o = 8                                                # stamp
        _, o = _string(b, o)                                 # frame_id
        o = _align(o + 1, 4)                                 # radiation_type
        return [struct.unpack_from('<4f', b, o)[3]]          # fov, min, max, range
    if topic.endswith('encoder_ticks'):                      # Int32
        return [struct.unpack_from('<i', b, 0)[0]]
    return [struct.unpack_from('<f', b, 0)[0]]               # Float32


def load(path):
    """Return ({topic: [[t, values...], ...]}, t0_ns)."""
    raw = read_mcap(path)
    t0 = min(m[0][0] for m in raw.values() if m)
    out = {}
    for topic, ms in raw.items():
        rows = []
        for t, d in ms:
            try:
                rows.append([(t - t0) / 1e9] + decode(topic, d))
            except struct.error:
                pass
        out[topic] = rows
    return out, t0


# ---------------------------------------------------------------- output
def header(topic, nvals):
    if topic.endswith('mpc_debug'):
        cols = MPC_DEBUG_COLS[:nvals] + [f'x{i}' for i in range(len(MPC_DEBUG_COLS), nvals)]
    else:
        cols = [topic.rstrip('/').split('/')[-1]]
    return ['t'] + cols


def write_csvs(data, folder):
    os.makedirs(folder, exist_ok=True)
    for topic, rows in data.items():
        if not rows:
            continue
        name = topic.strip('/').replace('/', '_') + '.csv'
        with open(os.path.join(folder, name), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(header(topic, len(rows[0]) - 1))
            for r in rows:
                w.writerow([f'{r[0]:.4f}'] + [f'{x:.5g}' for x in r[1:]])
    print(f'CSV files written to {folder}')


def value_at(rows, t):
    """Last value at or before time t (zero-order hold)."""
    if not rows:
        return float('nan')
    ts = [r[0] for r in rows]
    i = bisect.bisect_right(ts, t) - 1
    return rows[max(i, 0)][1]


def summary(data):
    print(f'\n{"topic":34s} {"count":>6s} {"min":>8s} {"max":>8s} {"last":>8s}')
    for topic in sorted(data):
        rows = data[topic]
        if not rows:
            print(f'{topic:34s} {0:6d}')
            continue
        v = [r[1] for r in rows]
        print(f'{topic:34s} {len(rows):6d} {min(v):8.3f} {max(v):8.3f} {v[-1]:8.3f}')


def timeline(data, step, t_from, t_to):
    cars = ['leader', 'follower1', 'follower2']
    cols = [('encoder_speed_mps', 'v', '{:5.2f}'), ('encoder_ticks', 'tick', '{:4.0f}'),
            ('motor_throttle', 'thr', '{:4.2f}'), ('sonar_dist', 'gap', '{:5.2f}')]
    print('\nTimeline (v = speed m/s, tick = encoder ticks, thr = throttle, gap = front sensor m)')
    print('    t |' + '|'.join(f' {c:^22s} ' for c in cars))
    print('      |' + '|'.join(' ' + ' '.join(f'{n:>5s}' if n in ('v', 'gap') else f'{n:>4s}'
                                              for _, n, _ in cols) + ' ' for _ in cars))
    t_end = max(r[-1][0] for r in data.values() if r)
    t = t_from
    while t <= min(t_to, t_end):
        parts = []
        for car in cars:
            vals = []
            for suffix, _, fmt in cols:
                rows = data.get(f'/{car}/{suffix}')
                vals.append(fmt.format(value_at(rows, t)) if rows else fmt.replace('f', 's').replace('.2', '').replace('.0', '').format('-'))
            parts.append(' ' + ' '.join(vals) + ' ')
        print(f'{t:6.1f}|' + '|'.join(parts))
        t += step


def debug_table(data, car, t_from, t_to):
    rows = data.get(f'/{car}/mpc_debug', [])
    print(f'\n/{car}/mpc_debug')
    print('     t ' + ' '.join(f'{c:>8s}' for c in MPC_DEBUG_COLS))
    for r in rows:
        if t_from <= r[0] <= t_to:
            print(f'{r[0]:6.2f} ' + ' '.join(f'{x:8.3f}' for x in r[1:]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run', help='run folder from record_run.sh, or an .mcap file')
    ap.add_argument('--step', type=float, default=0.5, help='timeline step in seconds')
    ap.add_argument('--from', dest='t_from', type=float, default=0.0)
    ap.add_argument('--to', dest='t_to', type=float, default=1e9)
    ap.add_argument('--debug', choices=['follower1', 'follower2'], help='print mpc_debug for this car')
    ap.add_argument('--no-csv', action='store_true', help='do not write CSV files')
    a = ap.parse_args()

    if a.run.endswith('.mcap'):
        mcap, run_dir = a.run, os.path.dirname(os.path.abspath(a.run))
    else:
        run_dir = a.run
        bag = os.path.join(run_dir, 'bag')
        found = [f for f in sorted(os.listdir(bag)) if f.endswith('.mcap')] if os.path.isdir(bag) else []
        if not found:
            sys.exit(f'No .mcap file found in {bag}')
        mcap = os.path.join(bag, found[0])

    data, _ = load(mcap)
    if not a.no_csv:
        write_csvs(data, os.path.join(run_dir, 'csv'))
    summary(data)
    timeline(data, a.step, a.t_from, a.t_to)
    if a.debug:
        debug_table(data, a.debug, a.t_from, a.t_to)


if __name__ == '__main__':
    main()
