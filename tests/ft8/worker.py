"""Replay a 15 s synthetic fixture through the live decoder queue, with no DB."""
import sys
import time
import numpy as np
from pathlib import Path

root = str(Path(sys.argv[1]).resolve())
sys.path.insert(0, root)
from radio import FT8

rx = FT8(root, log=False)
samples = np.fromfile(sys.argv[2], dtype='<f4')
assert rx.ready and len(samples) == rx.size
for slot, deep in [(150, False), (165, True)]:
    rx.deep = deep
    for start in range(0, len(samples), 400):
        chunk = samples[start:start+400]
        rx.feed(chunk, (7074000,), slot+(start+len(chunk))/rx.rate)
    deadline = time.monotonic()+12
    while rx.status()['last'].get('utc') != slot:
        assert time.monotonic() < deadline
        time.sleep(.02)
    report = rx.status()['last']
    print(report, flush=True)
    assert report['deep'] == deep and not report['error'] and report['count'] > 0
    assert 0 < report['attempts'] <= (240 if deep else 140)
    assert not report['limited']
