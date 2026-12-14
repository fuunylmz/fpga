import numpy as np,re
from pathlib import Path
src=(Path(__file__).resolve().parents[1]/'src/zoom_ddc.v').read_text()
h=np.array([int(x) for x in re.findall('coeff=(-?[0-9]+);',src)])
assert len(h)==12
h=np.r_[h,h[-2::-1]]/65536
assert h.sum()==1
f=np.linspace(0,.5,32769)
H=abs(np.fft.rfft(h,65536))
for e in range(3,15):
    resp=20*np.log10(np.maximum(H*(np.sinc(f)/np.sinc(f/(2**e)))**6,1e-12))
    peak=max(abs(resp[f<=.125]))
    stop=max(resp[f>=.375])
    print("R=%5d max passband error %.5f dB, folded stopband peak %.2f dB"%(2**e,peak,stop))
    assert peak<.03 and stop < -80
