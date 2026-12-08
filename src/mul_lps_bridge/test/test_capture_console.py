"""Exercise the real serial reader, local console and raw audit using a PTY."""
import concurrent.futures
import os
import pty
import select
import tempfile
import pytest

from mul_lps_bridge.control import Console, LOG_FIELDS, exchange
from mul_lps_bridge.transport import SerialWorker
from test_parser import GOOD
from test_tooling import load
from test_transport import until


def test_loopback_command_and_lossless_capture(tmp_path):
    raw = tmp_path/'wire.jsonl'
    master,slave = pty.openpty()
    worker = SerialWorker(132,os.ttyname(slave),raw_log=str(raw))
    status = [b'BOOT mode=5 addr=0x84 alr_role=0',b'OVERRIDE phy=0 diag=0 ads=0',
              b'ACTIVE slot_ms=5',b'RF requested=0 running=0 restart=0']
    diag = [f'RADIO event={i} count=1'.encode() for i in range(5)]
    diag.extend(f'LOG {name}=0'.encode() for name in LOG_FIELDS)
    commands = [(':status',status),(':on',[b'RF ON requested']),
                (':cfg set verbosity debug',[b'ACTIVE verbosity; OFF to persist']),
                (':off',[b'RF OFF requested; selected mode retained']),(':diag',diag)]
    expected = bytearray()
    parsed = []

    def send(payload):
        expected.extend(payload)
        assert os.write(master,payload)==len(payload)

    with tempfile.TemporaryDirectory(prefix='alr-') as sockdir:
        address = sockdir+'/console'
        control = Console(address,worker.command)
        try:
            with pytest.raises(ValueError,match='disconnected'):
                exchange(address,':status')
            worker.start()
            until(lambda: worker.snapshot()['connected'])
            with pytest.raises(ValueError,match='allowlist'):
                exchange(address,':diag reset')
            assert not select.select([master],[],[],0)[0]
            with concurrent.futures.ThreadPoolExecutor() as executor:
                for command,reply in commands:
                    job = executor.submit(exchange,address,command)
                    assert select.select([master],[],[],2)[0]
                    assert os.read(master,128)==(command+'\r\n').encode()
                    send(reply[0]+b'\r')
                    raw_mr1 = GOOD.replace('c=644',f'c={len(parsed)+1}')
                    parsed.append(raw_mr1)
                    send(b'\n'+raw_mr1.encode()+b'\r\n\x00USB\xff noise\n')
                    send(b''.join(line+b'\r\n' for line in reply[1:]))
                    assert job.result(timeout=2)==[line.decode() for line in reply]
            # Exceed the old 5 MB JSONL cap through this same open USB handle.
            filler = (b'SL1 test filler '+b'-'*85+b'\r\n')*20
            for _ in range(2500):
                send(filler)
            until(lambda: worker.snapshot()['bytes_received']==len(expected),seconds=8)
        finally:
            worker.stop()
            control.close()
            os.close(master)
            os.close(slave)
    chunks = load('decode_serial_capture').chunks
    assert raw.stat().st_size > 5_000_000 and not list(tmp_path.glob('wire.jsonl.[0-9]*'))
    assert b''.join(data for _,_,data in chunks([raw]))==expected
    verifier = load('verify_raw_capture')
    stats, records = verifier.read_raw(raw)
    assert stats['measurements']==len(parsed)
    observed = [worker.queue.get_nowait() for _ in parsed]
    assert [(m.raw_record,ns,gen,seq) for m,ns,gen,seq in observed]==[
        (r[4],r[3],r[1],r[2]) for r in records]
    assert [r[4] for r in records]==parsed
    original = raw.read_bytes().splitlines(keepends=True)
    raw.write_bytes(b''.join(original[1:]))
    with pytest.raises(ValueError,match='missing or reordered USB chunk'):
        verifier.read_raw(raw)
    raw.write_bytes(b''.join(original[:-1]))
    with pytest.raises(ValueError,match='raw totals disagree'):
        verifier.read_raw(raw)


def test_reconcile_bag_and_firmware_counters(tmp_path):
    import gc
    from rclpy.serialization import serialize_message
    from rosbag2_py import ConverterOptions, SequentialWriter, StorageOptions, TopicMetadata
    from mul_lps_bridge.node import to_message
    from mul_lps_bridge.parser import parse

    verify = load('verify_raw_capture')
    bag = tmp_path/'bag'
    topic = '/uwb/alr_132/ranges'
    writer = SequentialWriter()
    writer.open(StorageOptions(uri=str(bag),storage_id='mcap'),ConverterOptions('',''))
    writer.create_topic(TopicMetadata(id=0,name=topic,type='mul_interfaces/msg/RangeMeasurement',
                                      serialization_format='cdr'))
    ns = 1_796_741_525_000_000_000
    measurement = parse(GOOD.encode())
    msg = to_message(measurement,ns,132,'capture',1,1)
    writer.write(topic,serialize_message(msg),ns+100)
    del writer
    gc.collect()
    record = ('capture',1,1,ns,GOOD)
    assert verify.compare_bag(bag,132,'capture',[record],(ns,ns+1))==1
    with pytest.raises(ValueError,match='missing 1, extra 1'):
        verify.compare_bag(bag,132,'capture',[record[:2]+(2,)+record[3:]],(ns,ns+1))
    before,after = (tmp_path/phase for phase in ('before','after'))
    before.write_text(''.join(f'LOG {name}=0\n' for name in LOG_FIELDS))
    after.write_text(''.join(f'LOG {name}={int(name in ("mr1_offered","mr1_queued","mr1_emitted"))}\n'
                             for name in LOG_FIELDS))
    assert verify.compare_diagnostics((before,after),1)['mr1_emitted']==1
    with pytest.raises(ValueError,match='firmware bracket did not reconcile'):
        verify.compare_diagnostics((before,after),0)


def test_command_is_not_replayed_after_serial_disconnect(tmp_path):
    first_master,first_slave = pty.openpty()
    second_master,second_slave = pty.openpty()
    link = tmp_path/'serial'
    link.symlink_to(os.ttyname(first_slave))
    worker = SerialWorker(132,str(link),reconnect_min=.02,reconnect_max=.05)
    try:
        worker.start()
        until(lambda: worker.snapshot()['generation']==1)
        with concurrent.futures.ThreadPoolExecutor() as executor:
            reply = executor.submit(worker.command,':off')
            assert select.select([first_master],[],[],2)[0]
            assert os.read(first_master,128)==b':off\r\n'
            link.unlink()
            link.symlink_to(os.ttyname(second_slave))
            os.close(first_master)
            first_master = None
            with pytest.raises(ValueError,match='serial connection ended'):
                reply.result(timeout=2)
        until(lambda: worker.snapshot()['generation']==2)
        assert not select.select([second_master],[],[],.25)[0]
    finally:
        worker.stop()
        if first_master is not None:
            os.close(first_master)
        for fd in (first_slave,second_master,second_slave):
            os.close(fd)
