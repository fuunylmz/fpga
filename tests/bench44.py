"""Offline timing of V4.4 additions. No access to FPGA or receive service."""
import math,sys,time
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'web'))
from listening import Listening,ChannelMeter
np.random.seed(44)
h=dict(ready=True,rx_ready=True,window_valid=True,auto_active=True,gain_steps=72,
       generation=0,gain_changes=0,delta={})
x=np.arange(4096)/62500.
iq=(np.random.randn(4096)+1j*np.random.randn(4096)+np.exp(2j*np.pi*1250*x)*4).astype('complex64')
taps=np.sinc((np.arange(65)-32)*.12)*np.hanning(65)
taps/=taps.sum()
audio=np.random.randn(1600)+np.sin(2*np.pi*1250*np.arange(1600)/15625.)*5
print(sys.version.split()[0],np.__version__)
for nr,anf in [(0,0),(2,1)]:
    m=ChannelMeter(62500)
    a=Listening(15625)
    duration=[]
    cpu=time.process_time()
    for j in range(160):
        begin=time.monotonic()
        meter=m.update(iq,1600,taps,h,1,True,12)
        y=a.process(audio[(j%4)*400:(j%4+1)*400],nr,anf,'USB')
        duration.append(1000*(time.monotonic()-begin))
        assert len(y)==400 and np.isfinite(y).all()
    frac=(time.process_time()-cpu)/(160*400/15625.)
    assert meter['meter_status']=='ok'
    print('NR=%d ANF=%d extra CPU %.2f%% of one core, median %.3f ms, p95 %.3f ms per 25.6 ms, notch %s Hz'%
          (nr,anf,frac*100,np.median(duration),np.percentile(duration,95),a.notch))
