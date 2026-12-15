import os,sys,time,math,ctypes,types,json,threading,tempfile
from unittest.mock import patch,MagicMock
import numpy as np
from pathlib import Path
root=Path.cwd()/'web'
sys.path.insert(0,str(root))
from telemetry import MAGIC
class FakeGPIO:
    def __init__(self, addr, length):
        self.addr = addr
        self.cmd = 0
        self.writes = []
        self.lost=23000
        self.epoch=1
    def write(self, idx, val):
        if self.addr==0x41200000 and val&0x800:
            assert lib.start_reader.called and lib.iq_reset.called
        self.writes.append((idx,val))
        self.cmd=val
    def read(self, idx):
        if self.addr==0x41200000:
            return (int(time.monotonic()*64e6/4096)&4095)<<20
        if self.addr==0x41220000:
            if idx==0:return self.cmd
            idx=self.cmd&31
            return {0:MAGIC|((self.cmd>>8)&1),2:self.lost,12:self.epoch<<16,
                    14:6400000,15:6250,16:0x400fc00,17:1234,18:256,19:32400,25:7,26:3,27:0x76|(36<<7)}.get(idx,0)
        return 0
class FakeOverlay:
    def __init__(self, path, download):
        assert not download
        self.ip_dict={k:{'phys_addr':v} for k,v in {
        'rx_stats':0x41220000,'axi_gpio_0':0x41200000,'axi_gpio_1':0x41210000,
        'axi_dma_0':0x40400000,'axi_fifo_iq':0x43c00000}.items()}
    def download(self):pass
def allocate(shape,dtype):
    return np.zeros(shape,dtype=dtype).view(type('Buf',(np.ndarray,),dict(physical_address=0)))
def reader_stats(out):
    out[5]=10
def state_query(path):
    h=env['WebSDRHandler'].__new__(env['WebSDRHandler'])
    h.path=path
    out=[]
    h._send_json=lambda x:out.append(json.loads(json.dumps(x,allow_nan=False)))
    h.do_GET()
    return out[0]
pynq=types.SimpleNamespace(Clocks=types.SimpleNamespace(),MMIO=FakeGPIO,Overlay=FakeOverlay,allocate=allocate)
lib=MagicMock()
lib.start_reader.return_value=0
lib.iq_init.return_value=0
lib.dropped_iq.return_value=0
lib.reader_stats.side_effect=reader_stats
with tempfile.TemporaryDirectory() as td:
    env=dict(__file__=td+'/websdr.py',__name__='mock_rx')
    for f in ['ad9226_v43.bit','ad9226_v43.hwh','iq_reader.c','libiq.so']:(Path(td)/f).touch()
    code=(root/'websdr.py').read_text().split('threading.Thread(target=dsp_worker,')[0]
    with patch.dict(sys.modules,{'pynq':pynq}),patch.object(ctypes,'CDLL',return_value=lib),patch.object(threading.Thread,'start'):
        exec(compile(code,'websdr.py','exec'),env)
    assert env['committed_ctrl'] & 0x800 and not lib.iq_tune_barrier.called
    mon=env['monitor']
    assert state_query('/api/state')['iq_lost'] is None
    mon.sample()
    s=state_query('/api/state')
    assert s['iq_lost']==0 and s['health']['startup_lost']==23000
    mon.mailbox.gpio.lost+=5
    mon.sample()
    h=state_query('/api/health')
    assert h['runtime_lost']==5 and h['delta']['lost']==5 and h['generation']==1
    state_query('/api/tune?freq=7074000&mode=USB')
    ctrl=env['committed_ctrl']
    assert ctrl&0x100 and not ctrl&8 and env['tune_serial']==2
    state_query('/api/tune?freq=7074000')
    assert env['tune_serial']==2
    state_query('/api/tune?gain=8')
    assert env['committed_ctrl']&8 and env['tune_serial']==3
    assert lib.iq_tune_barrier.call_count==2
    mon.last_good-=1
    assert state_query('/api/state')['iq_lost'] is None
    print('PASS V4 mock boot, native reader hooks, health/state, loss, atomic tune, same-value write, stale indication')
    assert not env['committed_ctrl']&0x600
    assert h['blanked']==7 and h['gain_changes']==3 and h['effective_gain']==6
    result=state_query('/api/tune?nb=1&auto_gain=1')
    assert result['nb']==result['auto_gain']==1 and env['committed_ctrl']&0x600==0x600
    state_query('/api/tune?nb=1&auto_gain=1')
    assert env['tune_serial']==4
    state_query('/api/tune?auto_gain=0')
    assert env['committed_ctrl']&0x600==0x200 and env['tune_serial']==5
    state_query('/api/tune?nb_wide=1&nb_sens=2&deep=1')
    assert env['committed_ctrl']&0xf800==0xd800
    print('PASS V4.3 controls, snapshot and duplicate requests')
