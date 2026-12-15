"""Replay identical inputs through the whole ADC-to-AXI path."""
import concurrent.futures as cf
from pathlib import Path
import subprocess as sp
import tempfile
import numpy as np

def run(case):
    name,opts,gain=case
    log=sp.check_output(['vvp',exe,'+file='+str(tmp/(name+'.hex')),
                         '+lo=1000000','+gain='+str(gain),'+opts='+str(opts)],text=True)
    rows=np.array([list(map(int,l.split()[1:])) for l in log.splitlines() if l.startswith('I ')])
    stats=list(map(int,next(l for l in log.splitlines() if l.startswith('Stats ')).split()[1:]))
    assert rows.shape==(487,4) and np.all(np.diff(rows[:,0])==1024)
    assert np.array_equal(rows[:,3],np.arange(1,488)%64==0)
    print(case,'blanked, changes, gain, clips',stats,flush=True)
    return rows[:,1:3],stats

with tempfile.TemporaryDirectory() as directory:
    tmp=Path(directory)
    exe=tmp/'sim'
    sp.run(['iverilog','-g2012','-s','bench','-o',exe,*sorted(Path('src').glob('*.v')),'tests/weak.sv'],check=True)
    t=np.arange(520*1024)
    wave=np.cos(2*np.pi*1001953.125*t/64000000)
    clean=np.rint(2123+wave*2+np.random.default_rng(42).normal(size=len(t))*2).astype(int)
    pulse=clean.copy()
    pulse[80000::8000]=4095
    for name,x in [('clean',clean),('pulse',pulse),('strong',np.rint(2123+wave*100).astype(int))]:
        np.savetxt(tmp/(name+'.hex'),x,fmt='%03x')
    with cf.ThreadPoolExecutor(4) as pool:
        (ref,_),(noisy,_),(delayed,base),(filtered,nb),(strong,auto)=pool.map(run,[
            ('clean',0x108,8),('pulse',0x108,8),('clean',0x308,8),('pulse',0x308,8),('strong',0x508,12)])
    assert nb[0]==len(pulse[80000::8000])*7 and nb[1:]==[0,8,0]
    # The enabled NB buffers 16 ADC clocks even on an impulse-free signal.
    # Compare each run to the clean reference through the SAME delay.
    assert base[0]==0
    ratio=10*np.log10(np.sum((noisy-ref)**2)/max(1,np.sum((filtered-delayed)**2)))
    print('Simulated IQ error power reduction %.2f dB'%ratio)
    assert ratio>15 and 1<=auto[2]<12 and auto[1]>0 and auto[3]==0 and np.abs(strong).max()<=23170
