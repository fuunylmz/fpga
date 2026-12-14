from pathlib import Path
import subprocess as sp, tempfile, concurrent.futures, numpy as np
root=Path(__file__).resolve().parents[1]
def trial(lo):
    t=np.arange(520*1024)/64e6
    noise=np.random.default_rng(41).normal(size=len(t))*1.31
    tone=.030*np.cos(2*np.pi*(lo+1953.125)*t)
    path=Path(tmp)/('%d.hex'%lo)
    np.savetxt(path,np.rint(2123+noise+tone).astype(int),fmt='%03x')
    out=sp.check_output(['vvp',exe,'+file='+str(path),'+lo='+str(lo)],text=True)
    data=np.array([list(map(int,l.split()[1:])) for l in out.splitlines() if l.startswith('I ')])
    print("startup cycle",data[0,0],"samples",len(data),flush=True)
    assert len(data)==519 and np.all(np.diff(data[:,0])==1024)
    x=(data[:,1]+1j*data[:,2])[-448:]
    fft=abs(np.fft.fft(x))/len(x)
    fft[0]=0
    snr=20*np.log10(fft[14]/np.median(fft[1:80]))
    print('LO %d Hz, 0.030 LSB + 1.31 LSB noise + 75 DC, bin %d/14, local %.1f dB'%(lo,fft.argmax(),snr),flush=True)
    assert fft.argmax()==14 and snr>9
with tempfile.TemporaryDirectory() as tmp:
    exe=tmp+'/weak'
    sp.run(['iverilog','-g2012','-s','bench','-o',exe,*sorted((root/'src').glob('*.v')),root/'tests/weak.sv'],check=True)
    with concurrent.futures.ThreadPoolExecutor(3) as pool:list(pool.map(trial,[702000,1557000,9800000]))
