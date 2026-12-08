import json
import pytest
from test_tooling import load

convert = load('decode_serial_capture').convert


def raw(path, *chunks):
    with path.open('w') as file:
        for session, generation, ns, data in chunks:
            print(json.dumps(dict(capture_session=session, generation=generation,
                                  received_ns=ns, data_hex=data.hex())), file=file)
    return path


def test_fragments_survive_rotation_but_never_cross_serial_connections(tmp_path):
    archive = raw(tmp_path/'capture.1', ('session', 1, 100, b'SL'))
    active = raw(tmp_path/'capture', ('session', 1, 200, b'1 test\r\npartial'),
                 ('session', 2, 300, b'tail\n\xff\n'),
                 ('new-session', 1, 400, b'MR1 other\n'))
    out = tmp_path/'text'
    convert([archive, active], out)
    assert (out/'connection-001.usb.txt').read_bytes() == b'received_ns=200 first_chunk_ns=100 SL1 test\n'
    assert (out/'connection-002.usb.txt').read_bytes() == (
        b'received_ns=300 first_chunk_ns=300 tail\nreceived_ns=300 first_chunk_ns=300 \\xff\n')
    assert (out/'connection-003.usb.txt').read_bytes().endswith(b'MR1 other\n')
    rows = json.loads((out/'connections.json').read_text())
    assert [(r['capture_session'], r['generation'], r['trailing_partial_bytes']) for r in rows] == [
        ('session', 1, 7), ('session', 2, 0), ('new-session', 1, 0)]


def test_window_is_half_open_and_requires_continuous_coverage(tmp_path):
    path = raw(tmp_path/'raw', ('s', 1, 100, b'old\n'), ('s', 1, 200, b'keep\n'),
               ('s', 1, 300, b'cut\n'))
    out = tmp_path/'text'
    convert([path], out, (200, 300))
    assert (out/'connection-001.usb.txt').read_bytes().endswith(b' keep\n')
    assert b'cut' not in (out/'connection-001.usb.txt').read_bytes()
    with pytest.raises(ValueError, match='continuous connection coverage'):
        convert([path], tmp_path/'late', (200, 301))
    raw(path, ('s', 1, 100, b'old\n'), ('s', 2, 200, b'new\n'))
    with pytest.raises(ValueError, match='continuous connection coverage'):
        convert([path], tmp_path/'reconnect', (100, 200))
    raw(path, ('s', 1, 100, b'old\n'), ('s', 1, 300, b'tail\n'), ('s', 2, 220, b'new\n'))
    with pytest.raises(ValueError, match='continuous connection coverage'):
        convert([path], tmp_path/'overlap', (150, 250))


def test_truncated_capture_fails(tmp_path):
    path = tmp_path/'broken'
    path.write_text('{"data_hex":"00"}')
    with pytest.raises(ValueError, match=r'broken:1: unterminated JSONL record'):
        convert([path], tmp_path/'text')
