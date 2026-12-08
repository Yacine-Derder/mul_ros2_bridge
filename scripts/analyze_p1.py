#!/usr/bin/env python3
"""Read-only reliability analysis for the documented CD303F83 six-robot plan."""
import argparse
from collections import Counter, defaultdict
import csv
import gzip
from importlib.util import spec_from_file_location, module_from_spec
from itertools import combinations, groupby
import json
import math
from pathlib import Path
from statistics import median, quantiles, stdev

from decode_serial_capture import chunks
from mul_lps_bridge.parser import parse
from mul_lps_bridge.transport import Framer
from verify_raw_capture import read_raw

ALRS = (132, 133, 134, 135)
SLOTS = (132, 134, 133, 135)
PAIRS = tuple(combinations(ALRS, 2))
ROTATION = PAIRS + tuple((a, r) for a in ALRS for r in (141, 142))
FINGERPRINT = 0xCD303F83
PERIOD_NS = 100_000_000
SECOND = 1_000_000_000
OUTCOMES = ('success', 'timeout', 'failure', 'skipped', 'unknown')
STAGES = dict(zip(range(16, 21), ('POLL', 'RESPONSE', 'FINAL', 'REPORT', 'RESULT')))


def window(root):
    combined = root/'window-ns'
    if combined.is_file():
        start, end = map(int, combined.read_text().split())
    else:
        start, end = (int((root/f'window-{which}-ns').read_text()) for which in ('start', 'end'))
    if not 0 < start < end:
        raise ValueError('invalid capture window')
    return start, end


def trace_decoder(path):
    spec = spec_from_file_location('firmware_trace', path)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def locate_raw(root, node):
    name = f'ALR-{node}.serial.jsonl'
    for directory in (f'alr-{node}-final', 'alr-serial', f'alr-{node}', '.'):
        active = root/directory/name
        if active.is_file():
            backups = [p for p in active.parent.glob(name+'.*') if p.suffix[1:].isdigit()]
            return sorted(backups, key=lambda p: int(p.suffix[1:]), reverse=True)+[active]
    return []


def measurement(raw, node, ns, session, generation, seq=None):
    m = parse(raw)
    return dict(node=node, reporter=m.reporter, ns=ns, session=session, generation=generation,
                sequence=seq, cycle=m.cycle, pair=(m.initiator, m.responder), epoch=m.epoch,
                plan=m.plan_fingerprint, ok=m.status == 0, reason=m.reason,
                range_mm=m.distance_mm, raw_mm=m.raw_distance_mm, wire=m.raw_record)


def raw_records(paths, node, decoder, start, end):
    mr, sl, partial, malformed = [], [], 0, 0
    sequence = Counter()
    bytes_total = 0
    trace_parts = []
    first = last = None

    def read_context(context_rows, context, framer):
        nonlocal first, last, bytes_total, malformed
        session, generation = context
        for _, ns, payload in context_rows:
            first = ns if first is None else min(first, ns)
            last = ns if last is None else max(last, ns)
            bytes_total += len(payload)
            for line in framer.feed(payload):
                if line.startswith(b'MR1 '):
                    try:
                        r = measurement(line, node, ns, session, generation)
                    except ValueError:
                        malformed += 1
                        continue
                    sequence[session] += 1
                    if start-SECOND <= ns < end+SECOND:
                        mr.append(dict(r, sequence=sequence[session]))
                elif decoder and line.startswith(b'SL1 '):
                    trace_parts.append((ns, line.decode('ascii', errors='replace')))
                    match = decoder.LINE.fullmatch(trace_parts[-1][1])
                    if match is None or int(match[6]) == 0:
                        trace_parts[:] = trace_parts[-1:] if match else []
                    if match and int(match[6]) == 3:
                        if start-SECOND <= ns < end+SECOND:
                            sl.extend(dict(r, node=node, ns=ns, session=session, generation=generation,
                                           pair=(r['initiator'], r['responder']))
                                      for r in decoder.records([line for _, line in trace_parts]))
                        trace_parts.clear()

    contexts = []
    for context, rows in groupby(chunks(paths), key=lambda row: row[0]):
        if context in contexts:
            raise ValueError(f'noncontiguous USB connection in {paths}')
        contexts.append(context)
        trace_parts.clear()
        framer = Framer()
        read_context(rows, context, framer)
        partial += len(framer.buffer)
    verified = None
    if len(paths) == 1 and paths[0].with_name(paths[0].name+'.final.json').is_file():
        manifest, rows = read_raw(paths[0])
        verified = len(rows) == sum(sequence.values()) and manifest['bytes_received'] == bytes_total
        if not verified:
            raise ValueError(f'inconsistent manifest {paths[0]}')
    return mr, sl, dict(node=node, paths=[str(p) for p in paths], first_ns=first, last_ns=last,
                        generations=len(contexts), bytes_total=bytes_total, parsed_total=sum(sequence.values()),
                        malformed_mr1=malformed, final_partial_bytes=partial, manifest_verified=verified)


def ns_of(stamp):
    return stamp.sec*SECOND+stamp.nanosec


def read_bag(path, start, end):
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    from rosidl_runtime_py.utilities import get_message

    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(path), storage_id='mcap'), ConverterOptions('', ''))
    wanted = ({f'/uwb/alr_{a}/{topic}' for a in ALRS for topic in ('ranges', 'connection')} |
              {f'/uwb/rlr_{r}/{topic}' for r in (141, 142) for topic in ('tdoa_vector', 'acquisition')})
    types = {x.name:get_message(x.type) for x in reader.get_all_topics_and_types() if x.name in wanted}
    result = dict(mr=[], vectors=[], clocks=[], connection=[], topics=sorted(types))
    if not types:
        return result
    reader.set_filter(StorageFilter(topics=sorted(types)))
    while reader.has_next():
        topic, data, bag_ns = reader.read_next()
        if not start-2*SECOND <= bag_ns < end+2*SECOND:
            continue
        msg = deserialize_message(data, types[topic])
        _, _, label, kind = topic.split('/')
        node = int(label.split('_')[1])
        if kind == 'ranges':
            ns = ns_of(msg.received_at)
            if start-SECOND <= ns < end+SECOND:
                result['mr'].append(measurement(msg.raw_record.encode('ascii'), node, ns,
                                                msg.capture_session, msg.connection_generation, msg.sequence))
        elif kind == 'connection':
            result['connection'].append(dict(node=node, ns=ns_of(msg.stamp), session=msg.capture_session,
                generation=msg.connection_generation, connected=msg.connected, **{k:getattr(msg,k) for k in
                ('bytes_received','measurements','queue_dropped','raw_log_errors','disconnects','reporter_mismatches')}))
        elif kind == 'tdoa_vector':
            ns = ns_of(msg.header.stamp)
            result['vectors'].append(dict(node=node, ns=ns, cycle=msg.cycle, seen=msg.seen_mask,
                valid=msg.valid_mask, plan=msg.plan_fingerprint, revision=msg.plan_revision,
                period=msg.cycle_ms, roster=tuple(msg.anchor_ids), source_epoch=msg.receiver_epoch,
                generation=msg.connection_generation, session=msg.capture_session))
        elif kind == 'acquisition' and msg.kind == 'clock':
            clock = json.loads(msg.data_json)
            result['clocks'].append(dict(node=node, ns=ns_of(msg.header.stamp), cycle=clock.get('reference_sequence'), **{
                k:clock.get(k) for k in ('mapping_status','capture_valid','fit_ready',
                                       'fit_applied','applied_ppb','innovation_abs_dtu')}))
    return result


def pair_at(cycle):
    return ROTATION[cycle % len(ROTATION)]


def reference_axis(sl, vectors, start, end):
    by_source = defaultdict(list)
    for r in sl:
        if (r['node'], r['event'], r['why'], r['pair']) == (132, 2, 0, (132, 0)) and start <= r['ns'] < end:
            by_source['ALR132 reference TX SL1'].append(r)
    for r in vectors:
        if start <= r['ns'] < end:
            if (r['plan'], r['revision'], r['period'], r['roster']) != (FINGERPRINT, 1, 100, SLOTS):
                raise ValueError('unexpected reference plan or roster within the window')
            by_source[f'RLR{r["node"]} vector'].append(r)
    for source, rows in by_source.items():
        ids = {(r['session'], r['generation'], r.get('source_epoch')) for r in rows}
        cycles = [r['cycle'] for r in sorted(rows, key=lambda x:x['ns'])]
        if len(ids) != 1 or any(y < x for x,y in zip(cycles, cycles[1:])):
            raise ValueError(f'{source} changed session, epoch, or cycle order. Split the window.')
        if not source.startswith('RLR') and any(
            (b['times'][1]-a['times'][1]) % (1<<40) != (b['cycle']-a['cycle'])*6_389_760_000 % (1<<40)
            for a,b in zip(rows, rows[1:])):
            raise ValueError('reference TX DTU spacing disagrees with CD303F83. Split or verify the window.')
    # Use direct TX if it spans the settled cut. For clipped legacy SL1 use the
    # independently admitted reference observations in RLR vectors.
    direct = by_source.get('ALR132 reference TX SL1', [])
    if direct and min(r['ns'] for r in direct)-start < SECOND and end-max(r['ns'] for r in direct) < SECOND:
        selected = direct
        source = 'ALR132 reference TX SL1'
    else:
        selected = [r for key,rows in by_source.items() if key.startswith('RLR') for r in rows if r['seen']&1]
        source = 'RLR vectors with reference seen' if selected else None
    if selected and end-start > 10*SECOND:
        source_offsets = [median(r['ns']-PERIOD_NS*r['cycle'] for r in rows)
                          for name,rows in by_source.items() if name.startswith('RLR') and len(rows)>20]
        if len(source_offsets)>1 and max(source_offsets)-min(source_offsets)>2*SECOND:
            raise ValueError('RLR reference time axes disagree. Split or verify the window.')
        if (max(r['cycle'] for r in selected)-min(r['cycle'] for r in selected))*PERIOD_NS > end-start+2*SECOND:
            raise ValueError('reference cycle span exceeds the receipt window. Split or verify the window.')
    axis = {r['cycle'] for r in selected}
    spans = {key:dict(rows=len(rows), first_cycle=min(r['cycle'] for r in rows),
                      last_cycle=max(r['cycle'] for r in rows),
                      first_ns=min(r['ns'] for r in rows),last_ns=max(r['ns'] for r in rows))
             for key,rows in by_source.items()}
    return axis, dict(source=source, reference_cycles=len(axis), first_cycle=min(axis, default=None),
                      first_ns=min((r['ns'] for r in selected),default=None),
                      last_ns=max((r['ns'] for r in selected),default=None),
                      last_cycle=max(axis, default=None),
                      unobserved_inside_span=max(axis)-min(axis)+1-len(axis) if axis else None,
                      sources=spans)


def match_receipts(raw, ros, start, end):
    def key(r):
        return r['session'], r['generation'], r['ns'], r['wire']
    a, b = (Counter(key(r) for r in rows if start <= r['ns'] < end) for rows in (raw, ros))
    return dict(raw=a.total(), ros=b.total(), identical=(a&b).total(),
                raw_only=(a-b).total(), ros_only=(b-a).total())


def opportunities(axis, raw, ros, sl, vectors, clocks, start, end):
    traces, mrs, seen, fits, slot, broadcast = (defaultdict(list) for _ in range(6))
    inside = lambda r: start <= r['ns'] < end
    for rows in (raw, ros):
        for node in ALRS:
            records = [r for r in rows if inside(r) and r['node'] == node]
            if len({(r['epoch'],r['session'],r['generation']) for r in records}) > 1:
                raise ValueError(f'ALR{node} MR1 crosses a session, generation or epoch. Split the window.')
    for source, rows in (('USB', raw), ('ROS', ros)):
        for r in rows:
            if r['pair'] not in PAIRS and r['pair'][::-1] not in PAIRS:
                continue
            if inside(r) or r['cycle'] in axis:
                if r['plan'] != FINGERPRINT or r['pair'] != pair_at(r['cycle']) or r['node'] != r['reporter']:
                    raise ValueError(f'MR1 identity disagrees with plan: {r}')
                mrs[r['cycle']].append((source,r))
    for r in sl:
        if not (inside(r) or r['cycle'] in axis):
            continue
        if r['pair'] in PAIRS and r['pair'] == pair_at(r['cycle']):
            traces[r['cycle']].append(r)
        if r['event'] == 1 and r['node'] in SLOTS[1:]:
            slot[r['cycle'],r['node']].append(r)
        if r['event'] == 2 and r['why'] in (0,1):
            broadcast[r['cycle'],r['node']].append(r)
    for r in vectors:
        seen[r['cycle'],r['node']].append(r)
    for r in clocks:
        if r['cycle'] is not None:
            fits[r['cycle'],r['node']].append(r)
    axis_base = min(axis, default=None)
    for cycle in sorted(axis | mrs.keys() | traces.keys()):
        i,j = pair_at(cycle)
        if (i,j) not in PAIRS:
            continue
        m = mrs[cycle]
        t = traces[cycle]
        ok = [r for _,r in m if r['ok']]
        fail = [r for _,r in m if not r['ok']]
        complete = [r for r in t if (r['event'],r['why']) == (4,0)]
        cancel = [r for r in t if (r['event'],r['why']) == (4,2)]
        dispatch = [r for r in t if (r['event'],r['why']) == (4,3)]
        skips = [r for r in dispatch if r.get('follower_unseen') or r.get('insufficient_lead')]
        # Firmware event 5 w1 rejects preparation and w2 rejects the staged
        # mapping at admission. Count only when there is no later RF evidence.
        rejected = [r for r in t if r['event']==5 and r['why'] in (1,2) and r['node']==i]
        outcome = ('success' if ok or complete else 'timeout' if any(r['reason']=='timeout' for r in fail)
                   else 'failure' if fail or cancel else 'skipped' if skips or rejected else 'unknown')
        successful = sorted(ok,key=lambda r:r['node']!=i)
        values = [(r['range_mm'], r['raw_mm']) for r in successful]
        if not values:
            values = [tuple((dtu*299792458000+31948800000)//63897600000 for dtu in r['times'][2:4])
                      for r in complete]
        out = dict(cycle=cycle, i=i, j=j, rotation=cycle//len(ROTATION), schedule_index=cycle%len(ROTATION),
            scheduled=cycle in axis, seconds_from_first_reference=(cycle-axis_base)/10 if axis_base is not None else None,
            outcome=outcome, usb_success=any(s=='USB' and r['ok'] for s,r in m),
            ros_success=any(s=='ROS' and r['ok'] for s,r in m), sl1_success=len(complete),
            usb_reports=len({(r['node'],r['wire']) for s,r in m if s=='USB'}),
            ros_reports=len({(r['node'],r['wire']) for s,r in m if s=='ROS'}),
            init_ok=any(r['node']==i for r in ok), resp_ok=any(r['node']==j for r in ok),
            init_reasons=' '.join(sorted({r['reason'] for r in fail if r['node']==i})),
            resp_reasons=' '.join(sorted({r['reason'] for r in fail if r['node']==j})),
            mapping_rejection=' '.join(map(str, sorted({r['why'] for r in rejected}))),
            follower_unseen=any(r.get('follower_unseen') for r in dispatch) if dispatch else None,
            insufficient_lead=any(r.get('insufficient_lead') for r in dispatch) if dispatch else None,
            dispatch_phase_us=min((r['dispatch_phase_us'] for r in dispatch),default=None),
            poll_tx_seen=any(r['node']==i and r['event']==7 and r.get('stage',16)==16 for r in t),
            result_tx_seen=any(r['node']==i and r['event']==7 and r.get('stage')==20 for r in t),
            cancel_stages=' '.join(sorted({f'{r["node"]}:{STAGES.get(r["stage"],r["stage"])}' for r in cancel})),
            cancel_irq=' '.join(sorted({f'{r["node"]}:{r["irq_status_snapshot"]:010X}' for r in cancel})),
            range_mm=values[0][0] if values else None, raw_range_mm=values[0][1] if values else None,
            range_conflict=len(set(values))>1)
        for endpoint in (i,j):
            arm = slot[cycle,endpoint]
            tx = broadcast[cycle,endpoint]
            out[f'broadcast_{endpoint}_tx'] = len(tx)
            out[f'broadcast_{endpoint}_marker_error'] = sum(bool(r.get('tx_error_dtu')) for r in tx)
            out[f'slot_{endpoint}_w'] = ' '.join(map(str, sorted({r['why'] for r in arm})))
            leads = [r['prepared_lead_us'] for r in arm if r.get('prepared_lead_us') is not None]
            out[f'slot_{endpoint}_lead_us'] = min(leads, default=None)
        for rlr in (141,142):
            vector = seen[cycle,rlr]
            out[f'rlr{rlr}_seen_mask'] = vector[0]['seen'] if len(vector)==1 else None
            out[f'rlr{rlr}_valid_mask'] = vector[0]['valid'] if len(vector)==1 else None
            clock = fits[cycle,rlr]
            out[f'rlr{rlr}_clock'] = clock[0]['mapping_status'] if len(clock)==1 else None
        yield out


def dispersion(values):
    if not values:
        return dict(samples=0)
    mid = median(values)
    q1, _, q3 = quantiles(values,n=4,method='inclusive') if len(values)>1 else [mid]*3
    width = q3-q1
    return dict(samples=len(values), median_mm=mid, sd_mm=stdev(values) if len(values)>1 else None,
                mad_mm=median(abs(v-mid) for v in values), iqr_mm=width,
                tukey_outliers=sum(v<q1-1.5*width or v>q3+1.5*width for v in values) if width else None)


def summarize(rows, axis):
    links, runs, gaps = [], [], []
    for i in ALRS:
        for j in ALRS:
            if i==j:
                continue
            pair = [r for r in rows if (r['i'],r['j'])==(i,j)]
            planned = (i,j) in PAIRS
            covered = [r for r in pair if r['scheduled']]
            counts = Counter(r['outcome'] for r in covered)
            n = len(covered) if planned and axis else None
            success = [r for r in covered if r['outcome']=='success']
            for a,b in zip(success,success[1:]):
                between = [r for r in covered if a['cycle']<r['cycle']<b['cycle']]
                missing = (b['cycle']-a['cycle'])//len(ROTATION)-1-len(between)
                gaps.append(dict(i=i,j=j,first_cycle=a['cycle'],last_cycle=b['cycle'],
                    seconds=(b['cycle']-a['cycle'])/10,unknown=sum(r['outcome']=='unknown' for r in between),
                    reference_unobserved=missing))
            bursts = []
            for r in covered:
                if r['outcome'] not in ('timeout','failure'):
                    continue
                if not bursts or r['cycle']-bursts[-1][-1]['cycle']!=len(ROTATION):
                    bursts.append([])
                bursts[-1].append(r)
            for burst in bursts:
                runs.append(dict(i=i,j=j,first_cycle=burst[0]['cycle'],last_cycle=burst[-1]['cycle'],
                                 length=len(burst),timeouts=sum(x['outcome']=='timeout' for x in burst)))
            links.append(dict(i=i,j=j,direction_scheduled=planned,
                scheduled=n, **{k:counts[k] if n is not None else None for k in OUTCOMES},
                success_lower=counts['success']/n if n else None,
                success_upper=(counts['success']+counts['unknown'])/n if n else None,
                off_reference_evidence=len(pair)-len(covered),
                observed_success_any=sum(r['outcome']=='success' for r in pair),
                observed_success_usb=sum(r['usb_success'] for r in pair),
                observed_success_ros=sum(r['ros_success'] for r in pair),
                observed_success_sl1_only=sum(r['outcome']=='success' and not (r['usb_success'] or r['ros_success']) for r in pair),
                bilateral_mr1_success=sum(r['init_ok'] and r['resp_ok'] for r in pair),
                longest_confirmed_failure_run=max(map(len,bursts),default=0) if n is not None else None,
                max_success_gap_s=max((r['seconds'] for r in gaps if (r['i'],r['j'])==(i,j)),default=None),
                **dispersion([r['range_mm'] for r in (covered if n else pair)
                              if r['range_mm'] is not None and not r['range_conflict']])))
    return links, runs, gaps


def cofailures(rows):
    rotations = defaultdict(dict)
    for r in rows:
        if r['scheduled']:
            rotations[r['rotation']][(r['i'],r['j'])] = r['outcome']
    clusters, summary = [], []
    bad = {'timeout','failure','skipped'}
    for rot, outcomes in sorted(rotations.items()):
        failing = [f'{i}-{j}' for (i,j),outcome in outcomes.items() if outcome in bad]
        if len(failing)>1:
            clusters.append(dict(rotation=rot, confirmed_nonsuccess=len(failing), links=' '.join(failing)))
    for a,b in combinations(PAIRS,2):
        known = [(v[a] in bad,v[b] in bad) for v in rotations.values()
                 if a in v and b in v and 'unknown' not in (v[a],v[b])]
        counts = Counter(known)
        n11,n10,n01,n00 = (counts[x] for x in ((True,True),(True,False),(False,True),(False,False)))
        den = math.sqrt((n11+n10)*(n01+n00)*(n11+n01)*(n10+n00))
        summary.append(dict(link_a=f'{a[0]}-{a[1]}',link_b=f'{b[0]}-{b[1]}',comparable=len(known),
            both=n11,only_a=n10,only_b=n01,neither=n00,phi=(n11*n00-n10*n01)/den if den else None))
    return clusters, summary


def diagnostics(rows, traces):
    by_cycle = {r['cycle']:r for r in rows if r['scheduled']}
    groups = defaultdict(list)
    for r in traces:
        if r['cycle'] in by_cycle and r['pair']==pair_at(r['cycle']):
            groups[r['cycle']].append(r)
    for key, section in groupby(sorted(by_cycle.values(),key=lambda r:(r['i'],r['j'],r['outcome'])),
                                key=lambda r:(r['i'],r['j'],r['outcome'])):
        subset = list(section)
        events = [t for r in subset for t in groups[r['cycle']]]
        timings = [t['armed_lead_us'] for t in events if t.get('armed_lead_us') is not None]
        phases = [r['dispatch_phase_us'] for r in subset if r['dispatch_phase_us'] is not None]
        yield dict(i=key[0],j=key[1],outcome=key[2],opportunities=len(subset),
            poll_tx_seen=sum(r['poll_tx_seen'] for r in subset),result_tx_seen=sum(r['result_tx_seen'] for r in subset),
            cancel_stage_counts=dict(Counter(s for r in subset for s in r['cancel_stages'].split())),
            trace_cycles=sum(bool(groups[r['cycle']]) for r in subset),
            init_broadcast_tx=sum(bool(r[f'broadcast_{key[0]}_tx']) for r in subset),
            resp_broadcast_tx=sum(bool(r[f'broadcast_{key[1]}_tx']) for r in subset),
            mapping_rejections=sum(bool(r['mapping_rejection']) for r in subset),
            rx_audit_records=sum((t['event'],t['why'])==(4,4) for t in events),
            timed_arms=len(timings),min_armed_lead_us=min(timings,default=None),
            median_armed_lead_us=median(timings) if timings else None,
            dispatch_samples=len(phases),median_dispatch_us=median(phases) if phases else None,
            rlr141_vector_samples=sum(r['rlr141_seen_mask'] is not None for r in subset),
            rlr142_vector_samples=sum(r['rlr142_seen_mask'] is not None for r in subset),
            **{f'rlr{rlr}_clock_states':dict(Counter(r[f'rlr{rlr}_clock'] for r in subset
                                                  if r[f'rlr{rlr}_clock'] is not None)) for rlr in (141,142)},
            **{f'rlr{rlr}_ALR{a}_absent':sum(mask is not None and not mask&(1<<slot)
                    for mask in (r[f'rlr{rlr}_seen_mask'] for r in subset))
               for rlr in (141,142) for slot,a in enumerate(SLOTS)})


def rx_profiles(rows,traces):
    outcomes = {(r['cycle'],r['i'],r['j']):r['outcome'] for r in rows if r['scheduled']}
    groups = defaultdict(list)
    for t in traces:
        key = (t['cycle'],*t['pair'])
        if key in outcomes and (t['event'],t['why'])==(4,4):
            groups[(*t['pair'],t['node'],t['stage'],outcomes[key])].append(t)
    for (i,j,node,stage,outcome),group in sorted(groups.items()):
        yield dict(i=i,j=j,receiving_node=node,stage=STAGES.get(stage,stage),outcome=outcome,
            records=len(group), cycles=len({t['cycle'] for t in group}),
            amplitude1_median_raw=median(t['first_path_amplitude1'] for t in group),
            fp_index_median_raw=median(t['first_path_index'] for t in group),
            lde_done=sum(t['lde_done'] for t in group),lde_error=sum(t['lde_error'] for t in group))


def time_blocks(rows):
    counts = defaultdict(Counter)
    for r in rows:
        if r['scheduled']:
            start_second = int(r['seconds_from_first_reference']//30)*30
            counts[start_second,r['i'],r['j']][r['outcome']] += 1
    for (second,i,j),outcomes in sorted(counts.items()):
        yield dict(start_nominal_second=second,i=i,j=j,opportunities=outcomes.total(),
                   **{k:outcomes[k] for k in OUTCOMES})


def trace_evidence(rows,traces,start,end):
    selected = {(r['cycle'],r['i'],r['j']):r for r in rows}
    for t in traces:
        pair = t['pair']
        if (t['cycle'],*pair) in selected or (t['event'] in (1,2) and start<=t['ns']<end):
            hit = selected.get((t['cycle'],*pair))
            yield dict(**t, outcome=hit['outcome'] if hit else None, scheduled=hit['scheduled'] if hit else None)


def bracketing_counters(root,node):
    paths = [root/f'ALR-{node}.{phase}.diag' for phase in ('before','after')]
    if not all(p.is_file() for p in paths):
        paths = [root/f'ALR-{node}.{phase}.txt' for phase in ('before','after')]
    if not all(p.is_file() for p in paths):
        return None
    import re
    counts = []
    for p in paths:
        raw = p.read_text().split('>>> :diag')[-1].split('>>>')[0]
        counts.append({k:int(v) for k,v in re.findall(r'^LOG (\w+)=(\d+)$',raw,re.M)})
    before,after = counts
    return dict(drained=all(s.get('mr1_used')==s.get('diag_used')==0 for s in counts),
         deltas={k:(after[k]-before[k])%2**32 for k in before.keys()&after.keys()
                 if not k.endswith(('_used','_peak'))})


def dump_csv(path, rows):
    rows = list(rows)
    fields = list(dict.fromkeys(k for row in rows for k in row))
    if not fields:
        fields = ['no_records']
    opener = gzip.open if path.suffix=='.gz' else open
    with opener(path,'wt',newline='') as stream:
        writer = csv.DictWriter(stream,fields)
        writer.writeheader()
        writer.writerows({k:json.dumps(v,sort_keys=True) if isinstance(v,(tuple,list,dict)) else v
                           for k,v in row.items()} for row in rows)


def plots(out,rows,links):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np

    slots = [f'{i}–{j}' for i,j in PAIRS]
    colors = dict(success='#16807b',timeout='#b64732',failure='#7d3447',skipped='#c5893c',unknown='#8d969e')
    fig, (a,b) = plt.subplots(2,1,figsize=(11,7),layout='constrained')
    for label in OUTCOMES:
        data = [r for r in rows if r['outcome']==label and r['scheduled']]
        a.scatter([r['seconds_from_first_reference'] for r in data],
                  [PAIRS.index((r['i'],r['j'])) for r in data],s=14,label=label,color=colors[label])
    if not any(r['scheduled'] for r in rows):
        a.text(.5,.5,'Reference cycle timeline unavailable',ha='center',transform=a.transAxes)
    a.set(ylim=(-.25,6.15),yticks=range(6),yticklabels=slots,xlabel='Nominal seconds from first verified cycle',title='Scheduled link outcomes')
    a.legend(ncol=5,loc='upper center')
    axis_available = any(r['scheduled'] for r in rows)
    ranges = [[r['range_mm']/1000 for r in rows if (r['i'],r['j'])==pair and r['range_mm'] is not None
               and not r['range_conflict'] and (r['scheduled'] or not axis_available)]
              for pair in PAIRS]
    present = [(i,v) for i,v in enumerate(ranges,1) if v]
    if present:
        b.boxplot([v for _,v in present],positions=[i for i,_ in present])
    b.set(xticks=range(1,7),xticklabels=slots,ylabel='Selected range (m)',title='Successful exchange ranges')
    fig.savefig(out/'outcomes.png',dpi=150)
    plt.close(fig)

    fig, a = plt.subplots(figsize=(6,5),layout='constrained')
    matrix = np.full((4,4),np.nan)
    for r in links:
        i,j = ALRS.index(r['i']),ALRS.index(r['j'])
        if r['success_lower'] is not None:
            matrix[i,j] = r['success_lower']
        label = (f'{r["success"]}/{r["scheduled"]}' if r['scheduled'] else
                 'n/a' if r['direction_scheduled'] else 'unscheduled')
        a.text(j,i,label,ha='center',va='center',
               color='white' if matrix[i,j]>.6 else '#263238',fontsize=9)
    img = a.imshow(matrix,vmin=0,vmax=1,cmap='GnBu')
    fig.colorbar(img,label='Observed success / verified opportunities')
    a.set(xticks=range(4),yticks=range(4),xticklabels=ALRS,yticklabels=ALRS,
          xlabel='Responder',ylabel='Initiator',title='Directed reliability')
    fig.savefig(out/'reliability_matrix.png',dpi=150)
    plt.close(fig)


def make_report(root,out,details,links,clusters):
    r = details['reference']
    text = [f'# Link reliability · {root.name}', '',
            f'Measurement window {details["duration_s"]:.6f} s. Reference denominator source '
            f'{r["source"] or "unavailable"}. Verified reference cycles {r["reference_cycles"]}.',
            '', '| Initiator → responder | Scheduled | Success | Timeout | Failure | Skipped | Unknown | Success bounds |',
            '|---|---:|---:|---:|---:|---:|---:|---:|']
    for l in links:
        if not l['direction_scheduled']:
            continue
        cells = [l[k] if l[k] is not None else 'n/a' for k in ('scheduled',*OUTCOMES)]
        observed = (f'{l["success_lower"]:.1%} to {l["success_upper"]:.1%}' if l['success_lower'] is not None
                    else f'n/a ({l["observed_success_any"]} evidenced successes)')
        text.append('| '+' | '.join(map(str,(f'{l["i"]} → {l["j"]}',*cells,observed)))+' |')
    focus = next(r for r in links if (r['i'],r['j'])==(134,135))
    text.extend(['', f'134 → 135 longest confirmed failure run {focus["longest_confirmed_failure_run"]} opportunities. '
                 f'Longest successful cycle gap {focus["max_success_gap_s"]} s.',
                 f'{len(clusters)} 14-cycle rotations had multiple confirmed failures or skips. '
                 'The plan schedules one operation per cycle. Co-failures within a rotation are near in time.',
                 '', 'Index limits count all unknowns as unsuccessful or successful, respectively. '
                 'Unseen reference cycles are outside the denominator. Missing USB or ROS evidence alone is unknown. '
                 'Reverse directions are absent from this plan. An endpoint failure can coexist with an exchange success.',
                 '', '[Diagnostics](diagnostic_correlations.csv) · [Ranging cycles](cycles.csv) · '
                 '[Directed statistics](links.csv) · [Transport and coverage](summary.json) · '
                 '[Outcome plots](outcomes.png) · [Reliability matrix](reliability_matrix.png)'])
    (out/'REPORT.md').write_text('\n'.join(text)+'\n')


def analyze(root,out,decoder,overrides,ros_only=False):
    start,end = window(root)
    bag_path = next((root/p for p in ('bag','stationary-bag') if (root/p/'metadata.yaml').is_file()),None)
    bag = read_bag(bag_path,start,end) if bag_path else dict(mr=[],vectors=[],clocks=[],connection=[],topics=[])
    raw,sl,health = [],[],[]
    for node in ALRS:
        paths = [] if ros_only else overrides.get(node) or locate_raw(root,node)
        item = dict(node=node,paths=[])
        m,s = [],[]
        if paths:
            m,s,item = raw_records(paths,node,decoder,start,end)
            raw.extend(m)
            sl.extend(s)
        ros = [r for r in bag['mr'] if r['node']==node]
        settled_ros = [r for r in ros if start<=r['ns']<end]
        connection = [r for r in bag['connection'] if r['node']==node and start<=r['ns']<end]
        item.update(receipt_match=match_receipts(m,ros,start,end),firmware_bracket=bracketing_counters(root,node),
                    matching_scope='both streams' if paths and f'/uwb/alr_{node}/ranges' in bag['topics']
                                   else 'one or both streams unavailable',
                    connection=connection[-1] if connection else None,
                    bridge_status_samples=len(connection),
                    ros_sequence_missing=sum(max(b['sequence']-a['sequence']-1,0) for a,b in zip(settled_ros,settled_ros[1:])
                                             if a['session']==b['session']))
        health.append(item)
    if not raw and not sl and not bag['mr'] and not bag['vectors']:
        raise ValueError('no MR1, SL1 or RLR vectors decoded')
    axis,reference = reference_axis(sl,bag['vectors'],start,end)
    rows = list(opportunities(axis,raw,bag['mr'],sl,bag['vectors'],bag['clocks'],start,end))
    links,runs,gaps = summarize(rows,axis)
    clusters,cofailure = cofailures(rows)
    details = dict(plan=f'{FINGERPRINT:08X}', revision=1, capture=str(root), start_ns=start,end_ns=end,
                   duration_s=(end-start)/SECOND, reference=reference, usb=health, bag=str(bag_path) if bag_path else None,
                   sl1_records=len(sl),rlr_vectors=len(bag['vectors']),rlr_clock_records=len(bag['clocks']),
                   raw_decoder=decoder.__file__ if decoder else None, links=links)
    out.mkdir(parents=True)
    for name, records in [('links.csv',links),('cycles.csv',rows),('failure_runs.csv',runs),
                          ('success_gaps.csv',gaps),('cofailure_rotations.csv',clusters),
                          ('cofailure_pairs.csv',cofailure),('diagnostic_correlations.csv',diagnostics(rows,sl)),
                          ('rx_quality.csv',rx_profiles(rows,sl)),('time_blocks.csv',time_blocks(rows)),
                          ('bridge_connection.csv',bag['connection']),('rlr_clock.csv',bag['clocks']),
                          ('trace_evidence.csv.gz',trace_evidence(rows,sl,start,end))]:
        dump_csv(out/name, records)
    (out/'summary.json').write_text(json.dumps(details,indent=2)+'\n')
    plots(out,rows,links)
    make_report(root,out,details,links,clusters)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture',type=Path)
    parser.add_argument('--output',type=Path,required=True,help='new output directory outside the capture')
    parser.add_argument('--sl1-decoder',type=Path,
        help='path to lps-node-firmware/tools/analyze_mul_timing.py, required for SL1 evidence')
    parser.add_argument('--raw',action='append',default=[],metavar='ALR=FILE',
        help='override per node, oldest to newest, including any rotated archives')
    parser.add_argument('--ros-only',action='store_true',help='evaluate the permanent-bridge passive workflow')
    args = parser.parse_args()
    if args.ros_only and (args.raw or args.sl1_decoder):
        parser.error('--ros-only cannot be combined with USB inputs')
    root,out = args.capture.resolve(),args.output.resolve()
    if out == root or root in out.parents or out.exists():
        parser.error('--output must be a new directory outside the input capture')
    try:
        paths = defaultdict(list)
        for entry in args.raw:
            node,path = entry.split('=',1)
            if int(node) not in ALRS:
                raise ValueError(f'invalid raw ALR {node}')
            paths[int(node)].append(Path(path))
        decoder = trace_decoder(args.sl1_decoder) if args.sl1_decoder else None
        analyze(root,out,decoder,paths,args.ros_only)
    except (OSError,ValueError) as exc:
        parser.exit(1,f'{exc}\n')


if __name__=='__main__':
    main()
