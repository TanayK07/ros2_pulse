"""agnocast rates: pub_agnocast_hz / recv_agnocast_hz and the endpoint agnocast_hz.

The probe counts agnocast (zero-copy IPC) traffic from libagnocast's own ros_trace_agnocast_*
hooks. The rates are SUBSETS of the publish / receive inter totals and, like every optional
field, absent when zero: an absent agnocast rate must stay None here.
"""

import json

from pulse_top.model import LogParser, parse_jsonl_line

TEXT = """\
# ts_ns=1782887153000000000 window_s=2.000
TOPIC /points 10.000000
AGNOCAST /points pub hz=10.000000
RECV /points inter=9.000000 intra=0.000000
AGNOCAST /points recv hz=9.000000
NODE /lidar
EP /points pub id=3 node=/lidar inter=10.000000 intra=0.000000 agnocast_hz=10.000000

"""


def _text_windows(text):
    p = LogParser()
    out = []
    for line in text.splitlines(keepends=True):
        out.extend(p.feed(line))
    return out, p


def test_text_agnocast_lines_parsed_and_recognised():
    windows, parser = _text_windows(TEXT)
    assert len(windows) == 1
    t = windows[0].topics[0]
    assert t.pub_inter_hz == 10.0
    assert t.pub_agnocast_hz == 10.0
    assert t.recv_agnocast_hz == 9.0
    assert windows[0].endpoints[0].agnocast_hz == 10.0
    assert parser.unrecognised == 0


def test_jsonl_agnocast_fields_parsed():
    w = parse_jsonl_line(json.dumps({"ts_ns": "1", "window_s": 2.0, "topics": [
        {"topic": "/points", "pub_inter_hz": 10.0, "pub_intra_hz": 0.0,
         "pub_agnocast_hz": 10.0}], "nodes": [], "warns": [],
        "endpoints": [{"topic": "/points", "side": "pub", "id": 3, "inter_hz": 10.0,
                       "intra_hz": 0.0, "agnocast_hz": 10.0}]}))
    assert w.topics[0].pub_agnocast_hz == 10.0
    assert w.topics[0].recv_agnocast_hz is None  # absent stays absent
    assert w.endpoints[0].agnocast_hz == 10.0


def test_absent_agnocast_stays_none():
    w = parse_jsonl_line(json.dumps({"ts_ns": "1", "window_s": 1.0, "topics": [
        {"topic": "/x", "pub_inter_hz": 5.0, "pub_intra_hz": 0.0}], "nodes": [], "warns": []}))
    assert w.topics[0].pub_agnocast_hz is None
    assert w.topics[0].recv_agnocast_hz is None
