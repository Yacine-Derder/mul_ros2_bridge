"""Optional local firmware console using the bridge's single serial owner."""
import argparse
from dataclasses import dataclass, field
import os
from pathlib import Path
import socket
import socketserver
import threading
import time

LOG_FIELDS = (
    'tx_ok tx_fail slot_miss kalman postpone backlog overrun prep_fail twr_ok twr_fail '
    'dropped filtered mr1_offered mr1_queued mr1_emitted mr1_dropped mr1_used mr1_peak '
    'mr1_format mr1_retry sl1_offered sl1_queued sl1_emitted sl1_dropped diag_used diag_peak '
    'sl1_format sl1_retry other_format other_retry'
).split()
PAGES = {
    ':status': ('BOOT mode=', 'OVERRIDE phy=', 'ACTIVE slot_ms=', 'RF requested='),
    ':cfg show': ('SAVED addr=', 'reference=', 'SAVED slot_ms=', 'mode=', 'verbosity='),
    ':diag': tuple(f'RADIO event={i} count=' for i in range(5)) +
             tuple(f'LOG {key}=' for key in LOG_FIELDS),
    ':on': ('RF ON requested',),
    ':off': ('RF OFF requested; selected mode retained',),
}
PAGES.update({f':cfg set verbosity {level}': (('SAVED verbosity', 'ACTIVE verbosity; OFF to persist'),)
              for level in ('quiet', 'normal', 'debug')})
TIMEOUT = 5.0


@dataclass
class Command:
    text: str
    generation: int
    deadline: float = field(default_factory=lambda: time.monotonic()+TIMEOUT)
    done: threading.Event = field(default_factory=threading.Event)
    lines: list = field(default_factory=list)
    error: str = ''

    def receive(self, line):
        text = line.decode('ascii', errors='replace')
        prefix = PAGES[self.text][len(self.lines)]
        if text.startswith(('ERR ', 'RF OFF requested; EEPROM unconfirmed')):
            self.fail(text)
        elif text.startswith(prefix):
            self.lines.append(text)
            if len(self.lines) == len(PAGES[self.text]):
                self.done.set()

    def fail(self, message):
        self.error = message
        self.done.set()


class Handler(socketserver.StreamRequestHandler):
    timeout = 2

    def handle(self):
        try:
            wire = self.rfile.readline(128)
            if not wire.endswith(b'\n'):
                raise ValueError('expected one short newline-terminated command')
            text = wire[:-1].decode('ascii')
            reply = self.server.submit(text)
        except (OSError, ValueError) as exc:
            reply = ['ERROR: ' + str(exc)]
        try:
            self.wfile.write(('\n'.join(reply)+'\n').encode())
        except OSError:
            pass


class Console:
    def __init__(self, filename, submit):
        self.path = Path(filename).expanduser().absolute()
        parent = self.path.parent.stat()
        if parent.st_uid != os.getuid() or parent.st_mode & 0o077:
            raise ValueError('control socket parent must be owned by the bridge user and private (0700)')
        # Bind fails if the pathname already exists. Never remove an existing socket.
        self.server = socketserver.UnixStreamServer(str(self.path), Handler, bind_and_activate=False)
        try:
            self.server.server_bind()
        except OSError:
            self.server.server_close()
            raise
        try:
            self.path.chmod(0o600)
            self.server.server_activate()
        except OSError:
            self.close()
            raise
        self.server.submit = submit
        self.thread = threading.Thread(target=self.server.serve_forever, kwargs={'poll_interval': .1})
        self.thread.start()

    def close(self):
        if hasattr(self, 'thread'):
            self.server.shutdown()
            self.thread.join()
        self.server.server_close()
        self.path.unlink()


def exchange(path, command):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(TIMEOUT+3)
        client.connect(os.path.expanduser(path))
        client.sendall(command.encode('ascii')+b'\n')
        with client.makefile('r', encoding='ascii') as reply:
            lines = reply.read().splitlines()
    if not lines or lines[0].startswith('ERROR: '):
        raise ValueError(lines[0] if lines else 'empty bridge response')
    return lines


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('socket')
    parser.add_argument('command', choices=PAGES, help='quote the entire firmware command')
    args = parser.parse_args()
    try:
        print('\n'.join(exchange(args.socket, args.command)))
    except (OSError, ValueError) as exc:
        parser.exit(1, str(exc)+'\n')
