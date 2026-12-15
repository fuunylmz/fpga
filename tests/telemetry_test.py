from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"web"))
from telemetry import Accounting, Mailbox, Monitor, MAGIC, READER, unpack

class GPIO:
    def __init__(self):
        self.cmd = self.ack = 0
        self.hold = False
        self.words = [0]*31
    def write(self, addr, val):
        assert addr == 0
        self.cmd = val
        if not self.hold:
            self.ack = val >> 8
    def read(self, addr):
        if addr == 0:
            return self.cmd
        index = self.cmd & 31
        return self.words[index-1] if index else MAGIC | self.ack

class Lib:
    def reader_stats(self, dst):
        dst[5] = 1

gpio = GPIO()
gpio.words[1] = 22000
gpio.words[13:24] = [4,1,0xfffdfffd,5,512,36,0,25,0,0xfffffff4,0xffffffff]
gpio.words[24:] = [0xfffffffe,9,0x7c|(72<<7),300,7,8,9]
box = Mailbox(gpio)
s = box.read()
assert s["adc_dc"] == -3 and s["adc_rms"] == 3 and s["adc_ac_rms"] == 0
assert s["adc_min"] == s["adc_max"] == -3 and s["pre_peak"] == 2 and s["iq_rms"] == 5
assert s["nb_active"] and s["auto_active"] and s["effective_gain"]==12
assert s['gain_db']==72.25 and s['rx_ready'] and s['wait_pairs']==300
assert (s['clip_wait'],s['clip_mute'],s['clip_sent'])==(7,8,9)
extra=Accounting()
extra.update(s,dict(dict.fromkeys(READER,0),batches=1),0)
r2=extra.update(dict(s,blanked=2,gain_changes=10),dict(dict.fromkeys(READER,0),batches=2),.1)
assert r2["delta"]["blanked"]==4 and r2["delta"]["gain_changes"]==1 and r2["generation"]==0
a = Accounting()
r = dict.fromkeys(READER,0)
assert not a.update(s,r,0)["ready"]
r["batches"] = 1
first = a.update(s,r,.1)
assert first["startup_lost"]==22000 and first["runtime_lost"]==0
assert a.update(dict(s,lost=22001),r,.2)["runtime_lost"] == 1
assert a.update(dict(s,lost=0xfffffffe,epoch=1),r,.3)["segment"]==1
wrapped = a.update(dict(s,lost=2,epoch=1),r,.4)
assert wrapped["delta"]["lost"]==4 and wrapped["runtime_lost"]==5
assert not a.update(dict(s,epoch=1),r,70)["window_valid"]
assert a.update(dict(s,epoch=1),dict(r,fifo_resets=1),71)["generation"]==5
monitor = Monitor(box,Lib(),123)
monitor.sample()
assert monitor.status()["ready"] and not monitor.status()["stale"]
monitor.last_good -= 1
assert monitor.status()["stale"]
gpio.hold=True
try:
    monitor.sample()
    raise AssertionError("missing ACK accepted")
except TimeoutError:
    pass
gpio.hold=False
monitor.sample()
assert monitor.status()["before_init_lost"]==123 and not monitor.status()["stale"]
print("PASS snapshot, signed math, startup baseline, wrap, relock, stale, timeout recovery")
