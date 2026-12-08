"""Bounded serial worker with optional local firmware commands."""
from dataclasses import dataclass, asdict
from pathlib import Path
import glob
import json
import logging
import os
from logging.handlers import RotatingFileHandler
import queue
import threading
import time
import uuid
import serial
from .control import Command, PAGES, TIMEOUT
from .parser import parse


class RawLogHandler(RotatingFileHandler):
    def handleError(self, record):
        # Logging normally swallows disk errors and floods stderr per chunk.
        # Surface failure to the reader, which disables the optional sink only.
        raise OSError('raw log write/rotation failed')


class Framer:
    def __init__(self, limit=512):
        if limit < 128:
            raise ValueError('line limit must be >=128')
        self.limit = limit
        self.buffer = bytearray()
        self.discarding = False
        self.oversized = 0

    def feed(self, data):
        lines = []
        for byte in data:
            if byte == 10:
                if not self.discarding:
                    lines.append(bytes(self.buffer).rstrip(b'\r'))
                self.buffer.clear()
                self.discarding = False
            elif not self.discarding:
                if len(self.buffer) >= self.limit:
                    self.buffer.clear()
                    self.discarding = True
                    self.oversized += 1
                else:
                    self.buffer.append(byte)
        return lines


def select_device(configured=''):
    if configured:
        return configured
    candidates = sorted(glob.glob('/dev/serial/by-id/*Bitcraze*'))
    # Multiple aliases of the same device are still one device.
    unique = {str(Path(p).resolve()): p for p in candidates}
    if len(unique) != 1:
        raise OSError(f'expected exactly one Bitcraze by-id device, found {len(unique)}; set serial_device')
    return next(iter(unique.values()))


def open_serial(device, baud, timeout):
    port = serial.Serial(port=None, baudrate=baud, timeout=timeout,
                         write_timeout=timeout, exclusive=True)
    # Bitcraze USB CDC gates telemetry on DTR; apply on every open/reconnect.
    # RTS is unused; keep it disabled. No serial commands are transmitted.
    port.dtr = True
    port.rts = False
    port.port = device
    port.open()
    return port


@dataclass
class Stats:
    connected: bool = False
    device: str = ''
    generation: int = 0
    error: str = ''
    bytes_received: int = 0
    lines_received: int = 0
    measurements: int = 0
    malformed: int = 0
    unrelated: int = 0
    oversized: int = 0
    queue_dropped: int = 0
    disconnects: int = 0
    reporter_mismatches: int = 0
    chunks_received: int = 0
    raw_log_chunks: int = 0
    raw_log_payload_bytes: int = 0
    raw_log_errors: int = 0
    raw_log_error: str = ''
    last_byte: float = 0.0
    last_measurement: float = 0.0


class SerialWorker:
    def __init__(self, host_id, device='', baud=115200, queue_size=1024,
                 line_limit=512, reconnect_min=0.5, reconnect_max=10.0,
                 raw_log='', raw_log_bytes=0, raw_log_backups=3,
                 factory=open_serial, selector=select_device, capture_session=None):
        if not 0 <= host_id <= 254 or baud <= 0 or queue_size < 1 or reconnect_min <= 0 or reconnect_max < reconnect_min:
            raise ValueError('invalid worker configuration')
        if (raw_log_bytes != 0 and raw_log_bytes < 1024) or raw_log_backups < 1:
            raise ValueError('raw_log_bytes must be 0 or >=1024, and raw_log_backups must be >=1')
        self.host_id, self.device, self.baud = host_id, device, baud
        self.capture_session = capture_session or str(uuid.uuid4())
        self.queue = queue.Queue(maxsize=queue_size)
        self.line_limit = line_limit
        Framer(line_limit)  # validate before thread starts
        self.reconnect_min, self.reconnect_max = reconnect_min, reconnect_max
        self.factory, self.selector = factory, selector
        self.stats, self.lock = Stats(), threading.Lock()
        self.stop_event = threading.Event()
        self.thread = None
        self.raw_logger = None
        self.final_path = None
        self.commands = queue.Queue(maxsize=1)
        if raw_log:
            path = Path(raw_log).expanduser()
            path.parent.mkdir(parents=True, exist_ok=True)
            self.raw_logger = logging.Logger('mul_raw')
            # A finite capture uses a new file and keeps every chunk until shutdown.
            mode = 'x' if raw_log_bytes == 0 else 'a'
            if raw_log_bytes == 0:
                self.final_path = path.with_name(path.name+'.final.json')
                if self.final_path.exists():
                    raise FileExistsError(self.final_path)
            handler = RawLogHandler(path, mode=mode, maxBytes=raw_log_bytes, backupCount=raw_log_backups)
            handler.setFormatter(logging.Formatter('%(message)s'))
            self.raw_logger.addHandler(handler)

    def snapshot(self):
        with self.lock:
            return asdict(self.stats)

    def start(self):
        if self.thread is not None:
            raise RuntimeError('worker already started')
        self.thread = threading.Thread(target=self._run, name='mul_serial', daemon=True)
        self.thread.start()

    def stop(self):
        if self.stop_event.is_set():
            return
        self.stop_event.set()
        if self.thread:
            self.thread.join(timeout=3)
            if self.thread.is_alive():
                raise RuntimeError('serial worker did not stop')
        if self.raw_logger:
            for h in self.raw_logger.handlers:
                try:
                    h.flush()
                    if self.final_path:
                        # One sync at finalization avoids blocking the serial reader per chunk.
                        os.fsync(h.stream.fileno())
                except OSError as exc:
                    self._raw_error(exc)
                finally:
                    try:
                        h.close()
                    except OSError as exc:
                        self._raw_error(exc)
        if self.final_path:
            with self.final_path.open('x') as stream:
                json.dump(dict(capture_session=self.capture_session, host_id=self.host_id,
                               **self.snapshot()),stream,indent=2)
                stream.write('\n')

    def command(self, text):
        if text not in PAGES:
            raise ValueError('command is outside the firmware console allowlist')
        with self.lock:
            if not self.stats.connected or self.stop_event.is_set():
                raise ValueError('serial is disconnected')
            request = Command(text,self.stats.generation)
            try:
                self.commands.put_nowait(request)
            except queue.Full as exc:
                raise ValueError('serial command already waiting') from exc
        if not request.done.wait(TIMEOUT+.5):
            raise ValueError('firmware response timed out; verify state before retrying')
        if request.error:
            raise ValueError(request.error)
        return request.lines

    def _next_command(self, port, generation):
        try:
            request = self.commands.get_nowait()
        except queue.Empty:
            return None
        if request.generation != generation or time.monotonic() >= request.deadline:
            request.fail('command expired or serial connection changed before write')
            return None
        try:
            data = (request.text+'\r\n').encode('ascii')
            if port.write(data) != len(data):
                request.fail('short serial write; verify firmware state')
                return None
        except (OSError, serial.SerialException) as exc:
            request.fail(f'serial command write failed: {exc}')
            raise
        return request

    def _raw_error(self, exc):
        with self.lock:
            self.stats.raw_log_errors += 1
            self.stats.raw_log_error = str(exc)

    def _run(self):
        delay = self.reconnect_min
        while not self.stop_event.is_set():
            port = pending = None
            framer = Framer(self.line_limit)  # never combine lines across reconnects
            try:
                device = self.selector(self.device)
                port = self.factory(device, self.baud, 0.1)
                with self.lock:
                    self.stats.connected = True
                    self.stats.device = device
                    self.stats.generation += 1
                    self.stats.error = ''
                    self.stats.last_byte = self.stats.last_measurement = 0.0
                    generation = self.stats.generation
                while not self.stop_event.is_set():
                    if pending and (pending.done.is_set() or time.monotonic() >= pending.deadline):
                        if not pending.done.is_set():
                            pending.fail('firmware response timed out; verify state before retrying')
                        pending = None
                    if pending is None:
                        pending = self._next_command(port,generation)
                    data = port.read(4096)
                    if not data:
                        continue
                    delay = self.reconnect_min
                    received_ns, mono = time.time_ns(), time.monotonic()
                    if self.raw_logger:
                        # Index every read before parsing, including binary and partial lines.
                        try:
                            self.raw_logger.info(json.dumps(dict(capture_session=self.capture_session, received_ns=received_ns, generation=generation,
                                chunk_sequence=self.stats.chunks_received+1, byte_offset=self.stats.bytes_received,
                                data_hex=data.hex())))
                            with self.lock:
                                self.stats.raw_log_chunks += 1
                                self.stats.raw_log_payload_bytes += len(data)
                        except OSError as exc:
                            self._raw_error(exc)
                            for handler in self.raw_logger.handlers:
                                try:
                                    handler.close()
                                except OSError:
                                    pass
                            self.raw_logger = None  # continue serial publication
                    lines = framer.feed(data)
                    with self.lock:
                        self.stats.bytes_received += len(data)
                        self.stats.chunks_received += 1
                        self.stats.last_byte = mono
                        self.stats.lines_received += len(lines)
                        self.stats.oversized += framer.oversized
                        framer.oversized = 0
                    for line in lines:
                        if pending and not pending.done.is_set():
                            pending.receive(line)
                        try:
                            measurement = parse(line)
                        except ValueError:
                            with self.lock:
                                self.stats.malformed += 1
                            continue
                        with self.lock:
                            if measurement is None:
                                self.stats.unrelated += 1
                                continue
                            self.stats.measurements += 1
                            sequence = self.stats.measurements
                            self.stats.last_measurement = mono
                            self.stats.reporter_mismatches += measurement.reporter != self.host_id
                        try:
                            self.queue.put_nowait((measurement, received_ns, generation, sequence))
                        except queue.Full:
                            with self.lock:
                                self.stats.queue_dropped += 1
            except (OSError, serial.SerialException, ValueError) as exc:
                with self.lock:
                    self.stats.error = f'{type(exc).__name__}: {exc}'
            finally:
                if pending and not pending.done.is_set():
                    pending.fail('serial connection ended during command; verify firmware state')
                if port is not None:
                    try:
                        port.close()
                    except (OSError, serial.SerialException):
                        pass
                with self.lock:
                    if self.stats.connected:
                        self.stats.disconnects += 1
                    self.stats.connected = False
                    try:
                        self.commands.get_nowait().fail('serial connection ended before command write')
                    except queue.Empty:
                        pass
            if self.stop_event.wait(delay):
                break
            delay = min(self.reconnect_max, delay * 2)
