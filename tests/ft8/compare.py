"""Compare both receive modes using the same synthetic 15 s slots."""
import concurrent.futures as cf
import math
from pathlib import Path
import subprocess
import numpy as np

HERE = Path(__file__).resolve().parent
DECODER = HERE.parents[1]/'web'/'ft8rx'
FS = 15625
T = np.arange(2500*79)/FS


def phases(filename):
    # Gaussian-smoothed continuous phase, 2500 samples per symbol.
    k = np.arange(-1250,1251)/2500
    h = np.exp(-2*(np.pi*2*k)**2/np.log(2))
    kernel = np.fft.rfft(h/h.sum(),262144)
    result = {}
    for line in (HERE/filename).read_text().splitlines():
        msg, digits = line.rsplit(' ',1)
        z = np.repeat(np.array(list(digits),float),2500)
        padded = np.pad(z,1250,mode='edge')
        v = np.fft.irfft(np.fft.rfft(padded,262144)*kernel)[2500:2500+len(z)]
        result[msg] = np.cumsum(v*2*np.pi/2500)
    return result


tones = phases('tones.txt')
others = phases('other.txt')


def frame(seed,snr,near,drift):
    rng = np.random.default_rng(seed)
    x = rng.normal(size=FS*15)
    truth = {}
    if snr is not None:
        amp = math.sqrt(2*5000/FS)*10**(snr/20)
        for j,(msg,phi) in enumerate(tones.items()):
            dt = rng.uniform(-.28,.28)
            start = round((.5+dt)*FS)
            f = 370+213*j+rng.uniform(-10,10)
            truth[msg] = (f,dt)
            x[start:start+len(T)] += amp*np.sin(phi+2*np.pi*(T*f+drift*T*T/25.28+rng.random()))
    x = x.astype('<f4')
    if near:
        for j,phi in enumerate(others.values()):
            x[7812:7812+len(T)] += .25*np.sin(phi+2*np.pi*(370+213*j+65)*T)
    return x.tobytes(),truth,near


def test(slot):
    x,truth,near = slot
    counts = []
    for args in ([],['--deep']):
        r = subprocess.run([DECODER]+args,input=x,capture_output=True,check=True,timeout=10)
        rows = [line.split('\t') for line in r.stdout.decode().splitlines()]
        assert len(set(row[-1] for row in rows)) == len(rows)
        hits = 0
        for hz,score,snr,dt,msg in rows:
            if near and msg in others:
                continue
            assert msg in truth, msg
            f,delay = truth[msg]
            assert abs(float(dt)-delay)<.2 and abs(float(hz)-f)<15, (msg,hz,dt)
            hits += 1
        counts.append(hits)
    return counts


if __name__ == '__main__':
    with cf.ThreadPoolExecutor(4) as pool:
        for scenario in [(-19,0,0),(-20,0,0),(-19,1,0),(-20,1,0),(-19,0,2),(None,0,0)]:
            slots = [frame(seed,*scenario) for seed in range(1250,1266)]
            counts = np.sum(list(pool.map(test,slots)),axis=0)
            print('SNR, neighbor, drift',scenario,'standard, deep',counts,flush=True)
            assert counts[1]>counts[0] if scenario[0] is not None else not counts.any()
