from pathlib import Path
import numpy as np,subprocess as sp,tempfile
root=Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as tmp:
    exe=tmp+'/dds'
    sp.run(['iverilog','-g2012','-s','precision_tb','-o',exe,root/'src/rx_dds.v',root/'tests/precision.sv'],check=True)
    for step in [2875,6209,40141,97075]:
        a=np.fromstring(b" ".join(sp.check_output(["vvp",exe,"+step=%d"%step]).splitlines()[:262144]),sep=" ").reshape(-1,2)
        assert a.shape==(262144,2)
        s=abs(np.fft.fft(a[:,0]+1j*a[:,1]))
        assert s.argmax()==step
        peak=s[step];s[step]=0
        sfdr=20*np.log10(peak/s.max())
        print('DDS %.6f MHz SFDR %.2f dBc'%(step*64/len(s),sfdr),flush=True)
        assert sfdr>=95
    for freq in (1515999,1516000,1516001):
        inc=round(freq*(1<<32)/64e6)
        raw=sp.check_output(["vvp",exe,"+inc=%d"%inc]).splitlines()[:262144]
        a=np.fromstring(b" ".join(raw),sep=" ").reshape(-1,2)
        phase=(np.arange(len(a),dtype=np.int64)*inc)&0xffffffff
        carrier=np.exp(2j*np.pi*phase/2**32)
        old=np.exp(2j*np.pi*((phase>>20)+0.5)/4096)
        new=(a[:,0]+1j*a[:,1])/131070
        def residual_db(z):
            err=z-carrier*np.mean(z*carrier.conj())
            return 20*np.log10(np.max(abs(np.fft.fft(err)))/len(z))
        ref,now=residual_db(old),residual_db(new)
        print('LO %d Hz peak residual old ideal 12-bit phase %.2f dBc / interpolated RTL %.2f dBc'%(freq,ref,now))
        assert now < -95 and now < ref-20
