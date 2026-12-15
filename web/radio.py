"""Board-local, receive-only FT8, 15625 Hz USB before squelch and AGC."""
import time,os,threading,queue,subprocess
import numpy as np
import sqlite3,math,json

class FT8:
    rate=15625
    size=15*rate
    def __init__(self,root,log=True):
        self.exe=os.path.join(root,'ft8rx')
        self.lock=threading.Lock()
        self.deep=True
        self.jobs=queue.Queue(maxsize=1)
        self.key=None
        self.buf=np.zeros(self.size,dtype='<f4')
        self.slot=None
        self.n=0
        self.db=os.path.join(root,'reception.sqlite3') if log else None
        self.rows=[]
        self.log_error=False
        if self.db:
            try:
                with sqlite3.connect(self.db) as db:
                    db.execute("CREATE TABLE IF NOT EXISTS rx (utc INTEGER,freq INTEGER,hz INTEGER,msg TEXT,body TEXT,PRIMARY KEY(utc,freq,hz,msg))")
                    self.rows=[json.loads(r[0]) for r in db.execute("SELECT body FROM rx ORDER BY utc DESC,hz LIMIT 150")]
            except Exception as e:
                self.log_error=True
                print('[FT8] log',e)
        self.report={}
        self.generation=0
        self.phase='usb'
        self.ready=os.access(self.exe,os.X_OK)
        threading.Thread(target=self.worker,daemon=True).start()

    def save(self,rows):
        if not self.db or not rows:return
        try:
            with sqlite3.connect(self.db,timeout=2) as db:
                db.executemany('INSERT OR IGNORE INTO rx VALUES(?,?,?,?,?)',[(r['utc'],r['freq'],r['hz'],r['text'],json.dumps(r)) for r in rows])
                db.execute('DELETE FROM rx WHERE rowid IN (SELECT rowid FROM rx ORDER BY utc DESC,hz LIMIT -1 OFFSET 5000)')
            self.log_error=False
        except Exception as e:
            self.log_error=True
            print('[FT8] log',e)

    def page(self,offset):
        if not self.db:return []
        try:
            with sqlite3.connect(self.db,timeout=2) as db:
                return [json.loads(r[0]) for r in db.execute('SELECT body FROM rx ORDER BY utc DESC,hz,freq,msg LIMIT 250 OFFSET ?', (offset,))]
        except Exception:
            self.log_error=True
            return []

    def feed(self,samples,key,now):
        if key!=self.key:
            with self.lock:
                self.key=key
                self.generation+=1
                self.slot=None
                self.phase='waiting' if key else 'usb'
                self.report={}
                self.n=0
        if not key or not self.ready:return
        if self.slot is None or abs(now-self.slot-(self.n+len(samples))/self.rate)>.35:
            self.slot=int(now//15)*15
            self.n=max(0,int(round((now-self.slot)*self.rate))-len(samples))
            self.partial=self.n>self.rate*.4
            self.buf.fill(0)
        pos=0
        while pos<len(samples):
            take=min(len(samples)-pos,self.size-self.n)
            self.buf[self.n:self.n+take]=samples[pos:pos+take]
            self.n+=take;pos+=take
            self.phase='waiting' if self.partial else 'collecting'
            if self.n==self.size:
                if not self.partial:
                    try:self.jobs.put_nowait((self.generation,self.slot,key[0],self.buf.tobytes(),self.deep))
                    except queue.Full:self.phase='busy'
                self.slot+=15
                self.partial=False
                self.n=0
                self.phase='collecting'

    def worker(self):
        while True:
            gen,slot,freq,raw,deep=self.jobs.get()
            start=time.monotonic()
            rows=[];err=False;stats={}
            try:
                result=subprocess.run([self.exe]+(["--deep"] if deep else []),input=raw,stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=10,check=True)
                for line in result.stderr.splitlines():
                    if line.startswith(b'STATS '):
                        stats=dict(zip(('found','attempts','extra','limited'),map(int,line.split()[1:])))
                for line in result.stdout.decode('ascii',errors='replace').splitlines():
                    hz,score,snr,dt,msg=line.split('\t',4)
                    snr=float(snr)
                    rows.append(dict(utc=slot,freq=freq,hz=int(hz),sync=int(score),snr=snr if math.isfinite(snr) else None,dt=float(dt),text=msg))
                rows.sort(key=lambda row:row['hz'])
            except Exception as exc:
                print('[FT8] decoder error',exc,flush=True)
                rows=[];err=True
            with self.lock:
                if gen!=self.generation:continue
                self.report=dict(utc=slot,count=len(rows),error=err,deep=deep,ms=round(1000*(time.monotonic()-start)),**stats)
                self.rows=(rows+self.rows)[:150]
            self.save(rows)

    def status(self):
        with self.lock:
            return dict(deep=self.deep,now=time.time(),log_error=self.log_error,phase=self.phase if self.ready else 'missing',last=self.report,
                        freq=self.key[0] if self.key else 0,rows=self.rows)
