#!/usr/bin/env python3
"""Record a passive P1 ROS bag without opening serial, commanding RF or changing services."""
import argparse
import json
from pathlib import Path
import re
import signal
import subprocess
import time
from datetime import datetime, timezone

import yaml

ALR_TOPICS = {f'/uwb/alr_{node}/{kind}' for node in (132,133,134,135)
              for kind in ('ranges','connection')}
RLR_VECTORS = {f'/uwb/rlr_{node}/tdoa_vector' for node in (141,142)}
TOPICS = r'^/uwb/(alr_(132|133|134|135)/(ranges|connection|diagnostics)|rlr_(141|142)/(tdoa_vector|timing_quality|connection|acquisition))$'


def required_topics(available):
    missing = ALR_TOPICS-available
    if missing or not RLR_VECTORS&available:
        raise ValueError(f'missing {sorted(missing)}; need at least one RLR TDoA vector for the schedule denominator')
    return ALR_TOPICS | (RLR_VECTORS&available)


def preflight():
    topics = subprocess.run(['ros2','topic','list','--no-daemon'],check=True,text=True,
                            capture_output=True,timeout=20).stdout
    return required_topics(set(topics.splitlines()))


def wait_subscribed(process, path, needed, timeout):
    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise ValueError(f'bag recorder exited early: {path}')
        ready = set(re.findall(r"Subscribed to topic '([^']+)'",path.read_text(errors='replace')))
        if needed <= ready:
            return
        time.sleep(.2)
    raise ValueError(f'bag subscription timeout. Missing {sorted(needed-ready)}. See {path}')


def capture(out,duration,warmup,needed):
    out.mkdir(parents=True)
    log = out/'bag.log'
    command = ['ros2','bag','record','-s','mcap','-o',str(out/'bag'),'-e',TOPICS]
    meta = dict(command=command,duration_requested_s=duration,warmup_s=warmup,
                required_topics=sorted(needed),completed=False)
    (out/'capture-p1.json').write_text(json.dumps(meta,indent=2)+'\n')
    with log.open('w') as stream:
        process = subprocess.Popen(command,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            wait_subscribed(process,log,needed,30)
            time.sleep(warmup)
            start = time.time_ns()
            (out/'window-start-ns').write_text(f'{start}\n')
            print(f'Recording {duration:g} s to {out}',flush=True)
            try:
                process.wait(timeout=duration)
            except subprocess.TimeoutExpired:
                pass
            else:
                raise ValueError('recorder exited during measurement')
            end = time.time_ns()
            if end-start < duration*1e9:
                raise ValueError('wall clock advanced less than the requested duration')
            if process.poll() is not None:
                raise ValueError('recorder exited during measurement')
            (out/'window-end-ns').write_text(f'{end}\n')
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
                    raise ValueError('bag recorder failed to finalize on SIGINT')
    if process.returncode != 0 or not (out/'bag'/'metadata.yaml').is_file():
        raise ValueError(f'bag finalization failed. See {log}')
    info = yaml.safe_load((out/'bag'/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    counts = {row['topic_metadata']['name']:row['message_count'] for row in info['topics_with_message_count']}
    empty = {topic for topic in needed if not counts.get(topic)}
    if empty:
        raise ValueError(f'no messages recorded for {sorted(empty)}. See {log}')
    meta.update(completed=True,start_ns=start,end_ns=end,recorded_counts=counts)
    (out/'capture-p1.json').write_text(json.dumps(meta,indent=2)+'\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check',action='store_true',help='check ROS topic names and exit')
    parser.add_argument('--output',type=Path,help='new capture directory')
    parser.add_argument('--seconds',type=float,default=120)
    parser.add_argument('--warmup',type=float,default=5)
    args = parser.parse_args()
    if not (0 < args.seconds < float('inf') and 0 <= args.warmup < float('inf')):
        parser.error('--seconds must be positive and --warmup nonnegative and finite')
    try:
        needed = preflight()
        if args.check:
            print('Discovered required topics:\n'+'\n'.join(sorted(needed)))
            return
        now = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
        root = args.output or Path.home()/'Documents'/'uwb-captures'/f'uwb-p1-{now}'
        capture(root.resolve(),args.seconds,args.warmup,needed)
        print(f'Finalized {root}')
    except (OSError,ValueError,subprocess.SubprocessError,KeyboardInterrupt) as exc:
        parser.exit(1,f'P1 capture stopped: {exc}\n')


if __name__=='__main__':
    main()
