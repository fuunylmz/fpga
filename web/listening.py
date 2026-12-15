"""V4.5 receive measurements and optional playback-only processing."""
import math
import time
import numpy as np


def empty_meter(status='warming'):
    return dict(input_dbfs=None, noise_dbfs=None, snr_db=None, enbw_hz=None,
                meter_status=status)


class ChannelMeter:
    """Measure channel power before demodulation. Reference = unity DDC gain."""
    size = 4096

    def __init__(self, rate):
        self.rate = rate
        self.window = np.hanning(self.size)
        self.norm = float(np.dot(self.window, self.window))*self.size
        self.freq = np.fft.fftfreq(self.size, 1.0/rate)
        self.key = None
        self.last = None
        self.updated = None
        self.power = None
        self.reading = empty_meter()
        self.samples = 0

    def reset(self, status='warming'):
        self.last = self.power = self.updated = None
        self.reading = empty_meter(status)
        self.samples = 0
        return self.reading

    def update(self, ring, count, taps, health, serial, automatic, manual):
        # The snapshot applies to a time window, not to individual FIFO words.
        if (not health.get('ready') or health.get('stale') or health.get('reader_idle')
                or not health.get('rx_ready') or not health.get('window_valid')
                or health.get('settling') or health.get('flushing')
                or bool(health.get('auto_active')) != bool(automatic)):
            return self.reset('unavailable')
        if health['delta'].get('clip_sent'):
            return self.reset('clipped')
        steps = health['gain_steps'] if automatic else manual*6
        key = (serial, health['generation'], automatic, manual)
        if self.key != key or self.last is not taps:
            self.reset()
            self.key, self.last = key, taps
            self.gain_key = None
            # Undo reversal used by fir4. Use actual filter energy including skirts.
            self.response = np.abs(np.fft.fft(taps[::-1], self.size))**2
            self.area = float(self.response.sum())
            self.bw = self.area*self.rate/self.size/self.response.max()
            # Avoid the channel, transition bands and the outer CIC rolloff.
            self.reference = ((self.response < 0.001*self.response.max()) &
                              (np.abs(self.freq) < min(14500, self.rate*0.233)))
        now = time.monotonic()
        gain_key = (steps, health['gain_changes'])
        changing = automatic and health['delta'].get('gain_changes')
        transition = changing or self.gain_key != gain_key
        if transition:
            self.samples = 0
            self.gain_key = gain_key
        if self.updated is not None and now-self.updated > 1.5:
            self.power = self.updated = None
            self.reading = empty_meter()
        if transition:
            if self.updated is not None:
                self.reading = dict(self.reading, meter_status='hold')
            elif changing:
                self.reading = empty_meter('changing')
        if changing:
            return self.reading
        self.samples += count
        if self.samples < max(self.size, int(.16*self.rate)):
            return self.reading
        self.samples = 0
        mag = np.abs(np.fft.fft(ring[-self.size:]*self.window))**2
        # A two-sided complex periodogram. The median of exponential noise
        # power is ln(2) times its mean; isolated neighbouring carriers are outliers.
        density = float(np.median(mag[self.reference]))/math.log(2)
        measured = np.array([np.dot(mag,self.response),density*self.area])/self.norm
        if not np.all(np.isfinite(measured)) or measured.min() <= 0:
            return self.reset('unavailable')
        # Average only input-referred powers across gain changes.
        measured /= 2.0**(steps/3.0)
        if self.power is None:
            self.power = measured
        else:
            a = np.array([.35,.12])
            self.power += a*(measured-self.power)
        self.updated = now
        total,noise = self.power
        db = 10*np.log10(self.power/(32768.0**2))
        ratio = total/noise-1
        self.reading = dict(input_dbfs=round(float(db[0]),1), noise_dbfs=round(float(db[1]),1),
                            snr_db=round(10*math.log10(ratio),1) if ratio>.25 else None,
                            enbw_hz=round(float(self.bw),1), meter_status='ok')
        return self.reading


class Listening:
    """50% overlap/add. One shared FFT for noise reduction and tone rejection."""
    size = 512
    hop = 256

    def __init__(self, rate):
        self.rate = rate
        self.win = np.sqrt(np.hanning(self.size+1)[:-1])
        self.freq = np.fft.rfftfreq(self.size, 1.0/rate)
        self.allowed = (self.freq>=180) & (self.freq<=5500)
        self.key = None
        self.notch = None

    def clear(self):
        self.key = self.notch = None

    def process(self, audio, nr, anf, mode):
        anf = bool(anf and mode!='CW')
        if not nr and not anf:
            self.clear()
            return audio
        key = (nr,anf,mode)
        if self.key != key:
            self.key = key
            self.buf = np.zeros(self.hop)
            self.tail = np.zeros(self.hop)
            self.queue = np.zeros(self.hop)
            self.noise = None
            self.weights = np.ones(len(self.freq))
            self.bin = self.candidate = self.notch = None
            self.hits = self.misses = 0
        x = np.concatenate((self.buf,audio))
        blocks = [self.queue]
        pos = 0
        while pos+self.size<=len(x):
            spec = np.fft.rfft(x[pos:pos+self.size]*self.win)
            power = spec.real**2+spec.imag**2
            if nr:
                if self.noise is None:
                    self.noise = np.minimum(power, np.median(power[self.allowed])*2)
                # Slow upward tracking avoids learning speech onsets as noise.
                self.noise += np.where(power<self.noise,.14,.012)*(power-self.noise)
                # Limit noise estimates at persistent narrow peaks using
                # neighbouring bins. Do not learn a steady wanted tone as hiss.
                estimate = self.noise.copy()
                local = .25*(self.noise[:-12]+self.noise[2:-10]+self.noise[10:-2]+self.noise[12:])
                estimate[6:-6] = np.minimum(self.noise[6:-6],2*local)
                target = np.sqrt(np.maximum(.10 if nr==1 else .025,
                                1-(1.5 if nr==1 else 2.4)*estimate/(power+1.e-18)))
                target[1:-1] = .25*target[:-2]+.5*target[1:-1]+.25*target[2:]
                self.weights += .4*(target-self.weights)
                spec *= self.weights
            if anf:
                self._tone(power)
                if self.bin is not None:
                    spec[self.bin-2:self.bin+3] *= (.40,.045,.01,.045,.40)
            y = np.fft.irfft(spec)*self.win
            blocks.append(y[:self.hop]+self.tail)
            self.tail = y[self.hop:].copy()
            pos += self.hop
        self.buf = x[pos:].copy()
        output = np.concatenate(blocks)
        self.queue = output[len(audio):].copy()
        return output[:len(audio)]

    def _tone(self,power):
        k = int(np.argmax(power*self.allowed))
        valid = False
        if self.allowed[k]:
            left = power[max(0,k-9):k-2]
            right = power[k+3:k+10]
            local = np.mean(np.concatenate((left,right)))
            valid = (power[k]>100*(local+1.e-12)
                     and power[k]>.10*power.sum())
        if valid and self.candidate is not None and abs(k-self.candidate)<=1:
            self.hits += 1
        else:
            self.candidate = k if valid else None
            self.hits = int(valid)
        if valid and self.hits>=16:
            self.bin = k
            self.misses = 0
        elif self.bin is not None:
            self.misses += 1
            if self.misses>=6:
                self.bin = None
        self.notch = round(float(self.freq[self.bin])) if self.bin is not None else None
