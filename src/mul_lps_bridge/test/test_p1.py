"""P1 evidence classification and capture preflight with synthetic data only."""
import json

import pytest

from test_tooling import ROOT, load


@pytest.fixture
def analysis(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT/'scripts'))
    return load('analyze_p1')


def mr(cycle,node,ok,reason='ok',pair=(134,135)):
    return dict(cycle=cycle,node=node,reporter=node,plan=0xCD303F83,pair=pair,ns=100,
                epoch=1,session='a',generation=1,ok=ok,reason=reason,range_mm=1800,raw_mm=1750,
                wire=f'{cycle}-{node}-{ok}-{reason}')


def sl(cycle,node,event,why,pair=(134,135),**extra):
    return dict(cycle=cycle,node=node,ns=100,event=event,why=why,pair=pair,**extra)


def test_known_direction_rates_timeout_burst_and_unknown(analysis):
    cycles = {5,19,33,47,61,75,89}
    raw = [mr(5,134,True), mr(5,135,False,'radio_event'), mr(19,134,False,'timeout'),
           mr(33,134,False,'radio_event'), mr(61,134,False,'timeout')]
    ros = [raw[0],raw[1],raw[2],mr(89,134,True),mr(89,135,True)]
    trace = [sl(75,134,4,0,times=[0,0,380,370]),sl(19,134,4,2,stage=17,irq_status_snapshot=0)]
    rows = list(analysis.opportunities(cycles,raw,ros,trace,[],[],90,110))
    assert [r['outcome'] for r in rows]==['success','timeout','failure','unknown','timeout','success','success']
    assert rows[0]['init_ok'] and not rows[0]['resp_ok'] and rows[0]['resp_reasons']=='radio_event'
    assert rows[1]['cancel_stages']=='134:RESPONSE'
    stats, bursts, gaps = analysis.summarize(rows,cycles)
    link = next(r for r in stats if (r['i'],r['j'])==(134,135))
    reverse = next(r for r in stats if (r['i'],r['j'])==(135,134))
    assert (link['scheduled'],link['success'],link['timeout'],link['failure'],link['unknown'])==(7,3,2,1,1)
    assert (link['success_lower'],link['success_upper'])==pytest.approx((3/7,4/7))
    assert link['observed_success_sl1_only']==1 and link['bilateral_mr1_success']==1
    assert reverse['scheduled'] is None and not reverse['direction_scheduled']
    assert [r['length'] for r in bursts]==[2,1]
    assert [(r['seconds'],r['unknown']) for r in gaps]==[(7,1),(pytest.approx(1.4),0)]
    with pytest.raises(ValueError,match='disagrees with plan'):
        list(analysis.opportunities(cycles,[mr(5,135,True,pair=(135,134))],[],[],[],[],90,110))


def test_denominator_guard_and_transport_gaps(analysis):
    v = dict(node=141,session='x',generation=1,source_epoch='a',plan=analysis.FINGERPRINT,
             revision=1,period=100,roster=analysis.SLOTS)
    raw = [mr(5,134,True),mr(19,134,True)]
    axis, meta = analysis.reference_axis([], [dict(v,ns=99,cycle=5,seen=15),dict(v,ns=100,cycle=19,seen=14),
                                                dict(v,ns=101,cycle=33,seen=15)], 90,110)
    assert axis=={5,33} and meta['unobserved_inside_span']==27
    op = list(analysis.opportunities(axis,raw,[],[],[],[],90,110))
    assert [(r['cycle'],r['scheduled']) for r in op]==[(5,True),(19,False),(33,True)]
    assert analysis.match_receipts(raw,raw[:1],90,110)==dict(raw=2,ros=1,identical=1,raw_only=1,ros_only=0)
    without_axis = list(analysis.opportunities(set(),raw,[],[],[],[],90,110))
    focus = next(r for r in analysis.summarize(without_axis,set())[0] if (r['i'],r['j'])==(134,135))
    assert focus['scheduled'] is None and focus['observed_success_any']==2
    with pytest.raises(ValueError,match='changed session'):
        analysis.reference_axis([], [dict(v,ns=99,cycle=5,seen=15),
                                     dict(v,ns=100,cycle=6,seen=15,generation=2)],90,110)


def test_confirmed_mapping_skip_and_rotation_cofailure(analysis):
    axis = {4,5,18,19,32,33}
    raw = [mr(4,133,False,'timeout',pair=(133,135)),mr(18,133,True,pair=(133,135)),
           mr(19,134,True),mr(32,133,False,'timeout',pair=(133,135))]
    rows = list(analysis.opportunities(axis,raw,[],[sl(5,134,5,2)],[],[],90,110))
    assert next(r for r in rows if r['cycle']==5)['outcome']=='skipped'
    clusters,comparison = analysis.cofailures(rows)
    assert clusters==[dict(rotation=0,confirmed_nonsuccess=2,links='133-135 134-135')]
    pair = next(r for r in comparison if r['link_a']=='133-135' and r['link_b']=='134-135')
    assert (pair['comparable'],pair['both'],pair['phi'])==(2,1,1)


def test_robust_distance_stats(analysis):
    summary = analysis.dispersion([1,2,2,3,500])
    assert summary['median_mm']==2 and summary['mad_mm']==1 and summary['tukey_outliers']==1


def test_passive_collector_finalizes_and_records_window(tmp_path,monkeypatch):
    tool = load('capture_p1')
    with pytest.raises(ValueError,match='at least one RLR'):
        tool.required_topics(tool.ALR_TOPICS)
    needed = tool.required_topics(tool.ALR_TOPICS|{'/uwb/rlr_141/tdoa_vector'})
    # Exercise recorder lifecycle without a ROS graph or device access.
    fake = tmp_path/'ros2'
    fake.write_text(
        '#!/usr/bin/python3\nimport json,pathlib,signal,sys,time\n'
        f'topics={sorted(needed)!r}\n'
        'if sys.argv[1:3] == ["topic","list"]:\n print("\\n".join(topics)); sys.exit(0)\n'
        'out=pathlib.Path(sys.argv[sys.argv.index("-o")+1]); out.mkdir()\n'
        'def stop(*_):\n'
        ' rows=[dict(topic_metadata=dict(name=t),message_count=1) for t in topics]\n'
        ' (out/"metadata.yaml").write_text(json.dumps(dict(rosbag2_bagfile_information=dict(topics_with_message_count=rows))))\n'
        ' sys.exit(0)\n'
        'signal.signal(signal.SIGINT,stop)\n'
        'for t in topics: print(f"Subscribed to topic \'{t}\'",flush=True)\n'
        'while True: time.sleep(.01)\n')
    fake.chmod(0o755)
    monkeypatch.setenv('PATH',str(tmp_path))
    root = tmp_path/'new'
    assert tool.preflight()==needed
    tool.capture(root,.05,0,needed)
    capture = json.loads((root/'capture-p1.json').read_text())
    assert capture['completed'] and capture['end_ns']-capture['start_ns']>=50_000_000
