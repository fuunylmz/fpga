from pathlib import Path
import os,subprocess as sp, numpy as np, tempfile, concurrent.futures
root=Path(__file__).resolve().parent.parent
src=root/'src' if (root/'src').is_dir() else root
def run(args):
    rate,bin_,amp,gain,stall=args
    result=sp.check_output(['vvp',exe,'+exp='+str(rate),'+bin='+str(bin_),'+amp='+str(amp),'+gain='+str(gain),'+stall='+str(stall)],text=True)
    pairs=np.array([list(map(int,l.split()[1:])) for l in result.splitlines() if l.startswith('IQ ')])
    tag=int(next(l for l in result.splitlines() if l.startswith('status ')).split()[1],16)
    assert pairs.shape==(16384,2) and (tag&0xfff0ffff)==(0xdb006b12|(rate<<20)),hex(tag)
    x=pairs[:,0]+1j*pairs[:,1]
    fft=abs(np.fft.fft(x))/16384
    peak=int(np.argmax(fft))
    level=float(fft[bin_%16384])
    print(args,'peak',peak,'amplitude',round(level,3),'tag',hex(tag),flush=True)
    if stall:assert tag&0x20000
    elif amp==160:assert tag&0x10000
    elif bin_==15000:assert level<10 and not tag&0x30000
    else:
        expected=amp*4*2**gain
        assert peak==bin_%16384 and abs(level/expected-1)<.035 and not tag&0x30000,(peak,level,expected)
with tempfile.TemporaryDirectory() as tmp:
    exe=tmp+'/a.out'
    sp.run(['iverilog','-g2012','-s','tb','-o',exe,src/'rx_condition.v',src/'rx_monitor.v',src/'rx_dds.v',src/'ad9226_sdr_core.v',src/'zoom_ddc.v',root/'tests/tb.sv'],check=True)
    tests=[(3,128,8,8,0),(3,-3900,8,8,0),(4,15000,8,8,0),(3,128,160,9,0),(3,128,8,8,1),(5,-210,8,8,0)]
    with concurrent.futures.ThreadPoolExecutor(4) as pool:list(pool.map(run,tests))
