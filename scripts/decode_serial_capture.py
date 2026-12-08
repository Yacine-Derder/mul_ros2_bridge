#!/usr/bin/env python3
"""Convert raw_log JSONL into one timestamped USB text file per connection."""
import argparse
from itertools import groupby
import json
from pathlib import Path
import re

NON_TEXT = re.compile(rb'[^\t -~]')


def chunks(paths):
    for path in paths:
        with path.open() as stream:
            for number, line in enumerate(stream, 1):
                try:
                    if not line.endswith('\n'):
                        raise ValueError('unterminated JSONL record')
                    row = json.loads(line)
                    session = row['capture_session']
                    generation = row['generation']
                    received = row['received_ns']
                    data = bytes.fromhex(row['data_hex'])
                    if (not isinstance(session, str) or not session or
                            type(generation) is not int or generation < 1 or
                            type(received) is not int or received < 1 or not data):
                        raise ValueError('invalid chunk metadata or empty chunk')
                except (KeyError, TypeError, ValueError) as exc:
                    raise ValueError(f'{path}:{number}: {exc}') from exc
                yield (session, generation), received, data


def write_connection(stream, events, window):
    pending = b''
    first_ns = last_ns = line_start_ns = None
    total = written = 0
    for _, received_ns, data in events:
        if first_ns is None:
            first_ns = received_ns
        if last_ns is not None and received_ns < last_ns:
            raise ValueError('receive clock moved backwards or inputs are out of order')
        last_ns = received_ns
        total += len(data)
        parts = data.split(b'\n')
        if not pending:
            line_start_ns = received_ns
        parts[0] = pending + parts[0]
        for line in parts[:-1]:
            if window is None or window[0] <= received_ns < window[1]:
                text = NON_TEXT.sub(lambda m: f'\\x{m[0][0]:02x}'.encode(), line.removesuffix(b'\r'))
                stream.write(f'received_ns={received_ns} first_chunk_ns={line_start_ns} '.encode() + text + b'\n')
                written += 1
            line_start_ns = received_ns
        pending = parts[-1]
    return dict(first_received_ns=first_ns, last_received_ns=last_ns,
                bytes_received=total, lines_written=written, trailing_partial_bytes=len(pending))


def convert(paths, out, window=None):
    out.mkdir()
    connections = []
    seen = set()
    for key, events in groupby(chunks(paths), key=lambda row: row[0]):
        if key in seen:
            raise ValueError(f'noncontiguous connection {key}; pass files in capture order')
        seen.add(key)
        filename = f'connection-{len(connections) + 1:03d}.usb.txt'
        with (out / filename).open('xb') as stream:
            stats = write_connection(stream, events, window)
        session, generation = key
        connections.append(dict(file=filename, capture_session=session, generation=generation, **stats))
    (out / 'connections.json').write_text(json.dumps(connections, indent=2) + '\n')
    if not connections:
        raise ValueError('empty capture')
    if window is not None:
        overlapping = [conn for conn in connections
                       if conn['first_received_ns'] < window[1] and conn['last_received_ns'] >= window[0]]
        if (len(overlapping) != 1 or overlapping[0]['first_received_ns'] > window[0] or
                overlapping[0]['last_received_ns'] < window[1] or not overlapping[0]['lines_written']):
            raise ValueError('capture window lacks complete lines and continuous connection coverage')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', required=True, type=Path, help='new directory for text and manifest')
    parser.add_argument('--window-ns', type=int, nargs=2, metavar=('START', 'END'),
                        help='half-open wall receive window in Unix ns; require one connection to cover it')
    parser.add_argument('logs', type=Path, nargs='+', help='input files in oldest-to-newest order')
    args = parser.parse_args()
    if args.window_ns is not None and not 0 < args.window_ns[0] < args.window_ns[1]:
        parser.error('--window-ns requires 0 < START < END')
    try:
        convert(args.logs, args.output_dir, args.window_ns)
    except (OSError, ValueError) as exc:
        parser.exit(1, f'{parser.prog}: {exc}\n')


if __name__ == '__main__':
    main()
