from pathlib import Path
import ast, math, sys
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'web'))
from listening import Listening,ChannelMeter

FIR_TAPS=65
for node in ast.parse((Path(__file__).resolve().parents[1]/'web/websdr.py').read_text()).body:
    if isinstance(node,ast.FunctionDef) and node.name=='design_complex_fir':
        exec(compile(ast.Module(body=[node],type_ignores=[]),'dsp','exec'))
rng=np.random.default_rng(441)
fs=62500
m=ChannelMeter(fs)
h=dict(ready=True,stale=False,rx_ready=True,window_valid=True,auto_active=True,
       generation=0,gain_changes=0,delta={})
t=np.arange(m.size)/fs
for mode,bw,tone in [('USB',2800,1500),('LSB',3300,-1700),('CW',500,700),('NFM',5500,1200),('AM',4500,0)]:
    taps=design_complex_fir(mode,bw,fs)
    noise=(rng.normal(size=len(t))+1j*rng.normal(size=len(t)))/math.sqrt(2)
    strength=math.sqrt(100*np.vdot(taps,taps).real)
    sig=noise+strength*np.exp(2j*np.pi*t*tone)
    readings=[]
    for step in (24,48,67,72):
        h['gain_steps']=step
        iq=sig*2**(step/6)
        iq=np.rint(iq.real)+1j*np.rint(iq.imag)
        r=m.update(iq,12000,taps,h,1,True,12)
        readings.append(r['input_dbfs'])
        assert abs(r['snr_db']-20)<1.2,(mode,r)
    assert np.ptp(readings)<.25
    print(mode,'compensated dBFS',readings,'SNR',r['snr_db'],'noise',r['noise_dbfs'])
    h['auto_active']=False
    r=m.update(iq,12000,taps,h,2,False,12)
    assert r['input_dbfs']==readings[-1]
    h['auto_active']=True
    assert m.update(noise,12000,taps,h,3,True,12)['snr_db'] is None
    for change in [dict(stale=True),dict(delta={'gain_changes':1}),dict(delta={'clip_sent':2})]:
        assert m.update(iq,12000,taps,dict(h,**change),3,True,12)['input_dbfs'] is None
    assert m.update(iq,512,taps,h,4,True,12)['input_dbfs'] is None

from unittest.mock import patch
h.update(gain_steps=48,gain_changes=0)
with patch('listening.time.monotonic') as clock:
    clock.return_value=1.
    base=m.update(sig*256,12000,taps,h,5,True,12)
    h.update(gain_steps=54,gain_changes=1,delta={'gain_changes':1})
    clock.return_value=1.2
    assert m.update(sig,512,taps,h,5,True,12)==dict(base,meter_status='hold')
    h.update(delta={})
    assert m.update(sig,512,taps,h,5,True,12)['meter_status']=='hold'
    assert m.update(sig*512,12000,taps,h,5,True,12)==base
    h.update(delta={'gain_changes':1})
    clock.return_value=3.
    assert m.update(sig,512,taps,h,5,True,12)['noise_dbfs'] is None
    h.update(delta={})
    assert m.update(sig*512,12000,taps,h,5,True,12)==base
    assert m.update(sig,512,taps,h,6,True,12)['noise_dbfs'] is None
print('PASS gain change hold, expiry, input-referred averaging, retune')
rate=15625
a=Listening(rate)
t=np.arange(4*rate)/rate
noise=rng.normal(size=t.size)
tone=np.sin(2*np.pi*1234*t)
def render(x,nr,anf,mode='USB',chunk=413):
    a.clear()
    blocks=[]
    for j in range(0,len(x),chunk):
        part=x[j:j+chunk]
        result=a.process(part,nr,anf,mode)
        assert len(result)==len(part) and np.all(np.isfinite(result))
        blocks.append(result)
    return np.concatenate(blocks)
assert np.array_equal(render(noise,0,0),noise)
assert np.array_equal(render(tone,0,1,'CW'),tone)
def rms(z):return np.sqrt(np.mean(z**2))
def db(x):return 20*np.log10(max(1e-12,x))
def level(z,hz):
    return abs(np.mean(z[-rate:]*np.exp(2j*np.pi*hz*t[-rate:])))
weak=np.sin(2*np.pi*630*t)
x=tone+.12*weak+.01*noise
z=render(x,0,1)
assert abs(a.notch-1234)<20
notched=db(level(z,1234)/level(x,1234))
off=db(level(z,630)/level(x,630))
print('ANF tone change %.2f dB, nearby test tone %.2f dB'%(notched,off))
assert notched < -20 and abs(off)<.4
assert np.allclose(z,render(x,0,1,chunk=512))
a.process(noise[:5000],0,True,'USB')
assert a.notch is None
for nr in (1,2):
    z=render(noise,nr,0)
    attenuation=db(rms(z[-rate:])/rms(noise[-rate:]))
    z=render(noise+tone,nr,0)
    delta=db(level(z,1234)/level(tone,1234))
    print('NR',nr,'noise %.2f dB, tone %.2f dB'%(attenuation,delta))
    assert attenuation< -1.0 and abs(delta)<2
    assert np.allclose(z,render(noise+tone,nr,0,chunk=1024))
print('PASS variable blocks, ANF unlock, CW bypass, NR, meter and stale data')
