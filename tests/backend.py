from pathlib import Path
import ast,sys,threading,json,math,time,queue
import numpy as np
from http.server import HTTPServer,BaseHTTPRequestHandler
from socketserver import ThreadingMixIn
from urllib.parse import urlparse,parse_qs
from types import SimpleNamespace
folder=Path(__file__).resolve().parents[1]
code=(folder/'web/websdr.py').read_text()
for item in ast.parse(code).body:
    if isinstance(item,ast.ClassDef) or isinstance(item,ast.FunctionDef) and item.name in ['parse_ppm','clock_hz','scan_update','scan_span','capture_spectrum','design_complex_fir']:
        exec(compile(ast.Module(body=[item],type_ignores=[]),'server','exec'))
    if isinstance(item,ast.Assign) and isinstance(item.targets[0],ast.Name) and item.targets[0].id in ('MODE_DEFAULTS','HTML','FIR_TAPS'):
        globals()[item.targets[0].id]=ast.literal_eval(item.value)

state=dict(freq_hz=7200000,test=0,bypass=0,ppm=0.0)
def publish(*args): pass
def fft_db(samples, start, count, bins):
    # Stand-in for the board C FFT, used to test the DMA protocol offline.
    x=samples[:,0]+1j*samples[:,1]
    z=np.fft.fftshift(np.fft.fft(x*np.hanning(len(x))))
    return 20*np.log10(abs(z[start:start+count])/len(x)+1e-12)
FS_HZ=64e6
FS_IQ=62500
FS_AUD=15625
audio_clients=[]
state_lock,wb_lock,zoom_lock,clients_lock,fir_lock,scan_lock=[threading.Lock() for i in range(6)]
def apply_hardware_tune():pass
scan_available=True
SCAN_N=16384
SCAN_BYTES=65540
scan_window=np.hanning(SCAN_N)
scan_buffer=np.zeros(SCAN_N+1,dtype=np.uint32).view(type('Buf',(np.ndarray,),dict(physical_address=0,invalidate=lambda self:None)))
scan_config=dict(available=True,exponent=7,gain=6,follow=True,center_hz=7200000,revision=1)
scan_last={}
class MockDMA:
 def read(self,offset):return {0x30:0,0x34:2,0x58:SCAN_BYTES}[offset]
 def write(self,i,v):pass
class MockCtl:
 def write(self,i,v):
    if i==0:self.phase=v
    if i!=8 or not v&1:return
    exp=(v>>4)&15
    gain=(v>>8)&15
    t=np.arange(16384)
    c=self.phase*FS_HZ/(1<<32)
    y=np.random.default_rng(32).normal(size=(16384,2))
    x=(y[:,0]+1j*y[:,1])*5
    for f in [558000,1557000,7200000,7218000,9800000,9820000,c+scan_span(exp)*.14]:
        if abs(f-c)<scan_span(exp)*.5:x+=100*np.exp(2j*np.pi*(f-c)*t/(2*scan_span(exp)))
    x*=2**(gain-6)
    scan_buffer[:-1].view('<i2').reshape(-1,2)[:]=np.column_stack((x.real,x.imag))
    scan_buffer[-1]=0xdb000000|(exp<<20)|(v>>16)
scan_ctl=MockCtl();scan_dma=MockDMA()
class SimTime:
    monotonic=staticmethod(time.monotonic)
    @staticmethod
    def sleep(dt): pass
time=SimTime()
if __name__=="__main__":
 for e in range(3,15):
    cfg=scan_update({'follow':['0'],'exponent':[e],'center_hz':[7200000]})
    f=capture_spectrum(cfg,e+1)
    assert len(f['bins'])==8192 and abs(f['bin_hz']-FS_HZ/(32768*(1<<e)))<1e-6
    assert abs(int(np.argmax(f['bins'][5220:5270]))+5220-5243)<=1
    assert f['bins'][4096]>-60
    assert state['freq_hz']==7200000
    print(e, f['span_hz'],f['bin_hz'])
 before=scan_config.copy()
 for k,n in [('gain',11),('exponent',2),('exponent',15),('center_hz','nan')]:
    try:scan_update({k:[n]})
    except ValueError:pass
    else:raise AssertionError('bad parameter')
    assert scan_config==before
 for center in [-1000,40000000]:
    cfg=scan_update(dict(center_hz=[center],exponent=[3]))
    assert 1e6<=cfg['center_hz']<=31e6
 print('12 spans, validation & boundary checks OK')
 for flags in [0x1000000,0x20000,1]:
    real=scan_ctl
    class Corrupt(MockCtl):
        def write(self,i,v):
            super().write(i,v)
            if i==8 and v&1:scan_buffer[-1]^=flags
    scan_ctl=Corrupt()
    try:capture_spectrum(cfg,10)
    except RuntimeError:pass
    else:raise AssertionError('failed to reject broken frame')
    scan_ctl=real
 print("Legacy tag, drop bit and incorrect sequence rejected")
 state["ppm"]=parse_ppm("-13.88")
 assert abs(clock_hz()-63999111.68)<.01
 for invalid in ("nan","inf","101"):
    try:parse_ppm(invalid)
    except ValueError:continue
    raise AssertionError(invalid)
 import subprocess
 subprocess.run(["node","--check"],input=HTML.split("<script>")[1].split("</script>")[0].encode(),check=True)
 print("Web UI syntax OK")
 import re
 names=re.findall(r'\bid="([^"]+)"',HTML.split('<script>')[0])
 for name in ('ftDepth','snrRead','noiseRead','meterNote','gainNow','sTxt','anf','nr','gain','deep','notchRead'):
    assert names.count(name)==1,name
 render=HTML[HTML.index('function showHealth('):HTML.index('async function healthPoll(')]
 subprocess.run(['node'],input=('''
 const assert=require("assert");
 const elements={};
 const $=id=>elements[id]??=( {style:{},replaceChildren(){},append(){}} );
 const document={createElement:()=>({style:{},append(){}})};
 const clamp=(v,a,b)=>Math.min(b,Math.max(a,v));
 const receiver={mode:"USB",anf:1};
 '''+render+'''
 const h={ready:true,totals:{},gain_db:72.25,notch_hz:1221,
          meter:{meter_status:"ok",input_dbfs:-104.7,snr_db:8.2,noise_dbfs:-113.5,enbw_hz:2100}};
 showHealth(h);
 assert.equal($("sTxt").textContent,"-104.7 dBFS");
 assert.equal($("snrRead").textContent,"8.2 dB");
 assert.equal($("noiseRead").textContent,"-113.5 dBFS");
 assert.equal($("notchRead").textContent,"1221 Hz");
 h.meter.meter_status="hold";
 showHealth(h);
 assert.equal($("noiseRead").textContent,"-113.5 dBFS");
 assert($("meterNote").textContent.includes("保持"));
 showHealth(null);
 assert.equal($("snrRead").textContent,"—");
 assert.equal($("sTxt").textContent,"— dBFS");
 ''').encode(),check=True)
 print("PASS WebSDR V4.5 meter DOM bindings, live updates and loss of telemetry")
