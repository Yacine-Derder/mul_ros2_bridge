#!/usr/bin/env python3
"""Verify a finalized unrotated USB log, optionally against the ROS bag and firmware."""
import argparse
from collections import Counter
import json
from pathlib import Path
import re

from mul_lps_bridge.parser import parse
from mul_lps_bridge.transport import Framer


def read_raw(path):
    manifest = json.loads(path.with_name(path.name+'.final.json').read_text())
    session, generation = manifest['capture_session'], 0
    lines, size, chunks = [], 0, 0
    if manifest['raw_log_errors']:
        raise ValueError('raw writer reported an error')
    with path.open() as stream:
        for chunks, line in enumerate(stream, 1):
            row = json.loads(line)
            if (not line.endswith('\n') or row['capture_session'] != session
                    or row['chunk_sequence'] != chunks or row['byte_offset'] != size):
                raise ValueError(f'missing or reordered USB chunk at line {chunks}')
            if row['generation'] != generation:
                if row['generation'] != generation+1:
                    raise ValueError(f'missing serial generation at line {chunks}')
                generation = row['generation']
                framer = Framer()
            data = bytes.fromhex(row['data_hex'])
            if not data:
                raise ValueError(f'empty USB chunk at line {chunks}')
            size += len(data)
            for wire in framer.feed(data):
                try:
                    measurement = parse(wire)
                except ValueError:
                    continue  # Invalid MR1 is still preserved byte-for-byte in the log.
                if measurement is not None:
                    lines.append((session,generation,len(lines)+1,row['received_ns'],measurement.raw_record))
    if (not chunks or chunks != manifest['raw_log_chunks'] or chunks != manifest['chunks_received']
            or size != manifest['raw_log_payload_bytes'] or size != manifest['bytes_received']
            or len(lines) != manifest['measurements']):
        raise ValueError('raw totals disagree with the final bridge counts')
    return manifest, lines


def compare_bag(path, host_id, session, records, window):
    from mul_interfaces.msg import RangeMeasurement
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    topic = f'/uwb/alr_{host_id}/ranges'
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(path),storage_id='mcap'),ConverterOptions('',''))
    reader.set_filter(StorageFilter(topics=[topic]))
    bag = Counter()
    while reader.has_next():
        _, data, _ = reader.read_next()
        msg = deserialize_message(data,RangeMeasurement)
        ns = msg.received_at.sec*10**9+msg.received_at.nanosec
        if msg.capture_session == session and window[0] <= ns < window[1]:
            bag[(session,msg.connection_generation,msg.sequence,ns,msg.raw_record)] += 1
    raw = Counter(r for r in records if window[0] <= r[3] < window[1])
    if not raw or raw != bag:
        raise ValueError(f'ROS mismatch for {topic}: raw {raw.total()}, bag {bag.total()}, '
                         f'missing {sum((raw-bag).values())}, extra {sum((bag-raw).values())}')
    return raw.total()


def compare_diagnostics(paths, count):
    snapshots = [{k:int(v) for k,v in re.findall(r'^LOG (\w+)=(\d+)$',path.read_text(),re.M)}
                 for path in paths]
    before,after = snapshots
    if any(snapshot[k] for snapshot in snapshots for k in ('mr1_used','diag_used')):
        raise ValueError('firmware queue was not drained at both checkpoints')
    delta = {k:(after[k]-before[k]) % 2**32 for k in
             ('mr1_offered','mr1_queued','mr1_emitted','mr1_dropped','mr1_format','mr1_retry')}
    if not delta['mr1_offered'] == delta['mr1_queued'] == delta['mr1_emitted'] == count:
        raise ValueError(f'firmware bracket did not reconcile: {delta}, host MR1={count}')
    if delta['mr1_dropped'] or delta['mr1_format']:
        raise ValueError(f'firmware reported loss: {delta}')
    return delta


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('raw',type=Path)
    parser.add_argument('--bag',type=Path)
    parser.add_argument('--window-ns',type=int,nargs=2,metavar=('START','END'))
    parser.add_argument('--diagnostics',type=Path,nargs=2,metavar=('BEFORE','AFTER'))
    args = parser.parse_args()
    if args.window_ns and not (args.bag and 0 < args.window_ns[0] < args.window_ns[1]):
        parser.error('--window-ns requires --bag and 0 < START < END')
    try:
        stats, records = read_raw(args.raw)
        print(f'ALR{stats["host_id"]}: verified {stats["raw_log_chunks"]} USB reads, '
              f'{stats["raw_log_payload_bytes"]} bytes, {len(records)} parsed MR1')
        if args.bag:
            matched = compare_bag(args.bag,stats['host_id'],stats['capture_session'],records,
                                  args.window_ns or (0,2**63))
            print(f'Identical raw and ROS MR1: {matched}')
        if args.diagnostics:
            if stats['generation'] != 1:
                raise ValueError('firmware bracket requires one serial connection')
            print(f'Firmware counters reconciled: {compare_diagnostics(args.diagnostics,len(records))}')
    except (OSError, TypeError, KeyError, ValueError) as exc:
        parser.exit(1,f'{exc}\n')


if __name__ == '__main__':
    main()
