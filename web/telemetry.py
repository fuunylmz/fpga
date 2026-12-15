"""Receive-only V4 snapshot protocol. Only the monitor thread touches rx_stats."""
import ctypes
import math
import time
import threading

MASK = 0xffffffff
MAGIC = 0x53440404
COUNTERS = ("ticks", "lost", "produced", "sent", "otr", "near", "clip",
            "stall_cycles", "tunes", "muted")
READER = ("reader_lost", "fifo_resets", "fifo_high", "queue_high", "max_gap_us",
          "batches", "tune_discard", "queued", "flushing")


ALL_COUNTERS = COUNTERS + ("blanked", "gain_changes", "wait_pairs", "clip_wait", "clip_mute", "clip_sent")


def signed(x, bits):
    return (x & ((1 << (bits - 1)) - 1)) - (x & (1 << (bits - 1)))


def unpack(w):
    if len(w) != 31:
        raise ValueError("short monitor snapshot")
    s = dict(zip(COUNTERS, w))
    s.update(blanked=w[24], gain_changes=w[25], effective_gain=w[26] & 15,
             nb_active=bool(w[26] & 16), auto_active=bool(w[26] & 32))
    s.update(rx_ready=bool(w[26]&64), gain_steps=(w[26]>>7)&127,
             gain_db=round(((w[26]>>7)&127)*20*math.log10(2)/6,2),
             wait_pairs=w[27], clip_wait=w[28], clip_mute=w[29], clip_sent=w[30])
    n, m = w[13:15]
    s.update(tune_at=w[10], epoch=w[11] >> 16, control=(w[11] >> 8) & 255,
             frame_otr=bool(w[11] & 128), settling=w[11] & 63,
             phase=w[12], window_adc=n, window_iq=m,
             adc_min=signed(w[15], 16) if n else None,
             adc_max=signed(w[15] >> 16, 16) if n else None,
             iq_peak=w[16] if m else None, pre_peak=w[17] / 256 if m else None)
    dc = signed(w[22] | w[23] << 32, 64) / n if n else None
    power = (w[18] | w[19] << 32) / n if n else None
    s.update(adc_dc=dc, adc_rms=math.sqrt(power) if n else None,
             adc_ac_rms=math.sqrt(max(0, power-dc*dc)) if n else None,
             iq_rms=math.sqrt((w[20] | w[21] << 32) / m) if m else None)
    return s


class Mailbox:
    def __init__(self, gpio):
        self.gpio = gpio
        # GPIO channel 1 defaults to zero on overlay load.
        self.toggle = (int(gpio.read(0)) >> 8) & 1

    def wait(self):
        until = time.monotonic() + .05
        while True:
            response = int(self.gpio.read(8))
            if response == MAGIC | self.toggle:
                return
            if time.monotonic() >= until:
                raise TimeoutError("V4 rx_stats ACK timeout or ABI mismatch")
            time.sleep(.0001)

    def read(self):
        # Recover a timed-out transfer without issuing a second toggle early.
        self.gpio.write(0, self.toggle << 8)
        self.wait()
        self.toggle ^= 1
        req = self.toggle << 8
        self.gpio.write(0, req)
        self.wait()
        words = []
        for index in range(1, 32):
            self.gpio.write(0, req | index)
            words.append(int(self.gpio.read(8)))
        return unpack(words)


class Accounting:
    def __init__(self):
        self.last = None
        self.last_at = None
        self.started = False
        self.generation = 0
        self.breaks = 0
        self.total = dict.fromkeys(ALL_COUNTERS, 0)

    def update(self, s, r, now):
        prev = self.last
        # A 64 MHz counter wraps after ~67 s. Refuse to guess across an
        # unobserved wrap, relock or lost sampling interval.
        reset = prev is not None and (s["epoch"] != prev["epoch"] or
                                      now - self.last_at >= 60)
        if reset:
            self.started = False
            self.breaks += 1
            self.generation += 1
        delta = dict.fromkeys(ALL_COUNTERS, 0)
        if self.started:
            for k in ALL_COUNTERS:
                delta[k] = (s[k] - prev[k]) & MASK
                self.total[k] += delta[k]
            if (delta["lost"] or delta["tunes"] or delta["muted"] or
                    any(r[k] != prev[k] for k in ("reader_lost", "fifo_resets"))):
                self.generation += 1
        elif r["batches"] and not r["flushing"]:
            self.startup = s["lost"]
            self.started = True
        self.last = {**s, **r}
        self.last_at = now
        return dict(**self.last, ready=self.started, segment=self.breaks,
                    startup_lost=getattr(self, "startup", None) if self.started else None,
                    runtime_lost=self.total["lost"], totals=self.total.copy(),
                    delta=delta, generation=self.generation, window_valid=not reset)


class Monitor:
    def __init__(self, mailbox, lib, boot_lost):
        self.mailbox, self.lib = mailbox, lib
        self.accounting = Accounting()
        self.boot_lost = boot_lost
        self.buf = (ctypes.c_uint32 * len(READER))()
        self.report = {"ready": False, "generation": 0}
        self.last_good = None
        self.last_batch = None
        self.error = None
        self.lock = threading.Lock()

    def sample(self):
        s = self.mailbox.read()
        self.lib.reader_stats(self.buf)
        now = time.monotonic()
        r = dict(zip(READER, self.buf))
        report = self.accounting.update(s, r, now)
        report["before_init_lost"] = self.boot_lost
        with self.lock:
            if r["batches"] != self.report.get("batches") and r["batches"]:
                self.last_batch = now
            self.report = report
            self.last_good = now
            self.error = None

    def status(self):
        with self.lock:
            now = time.monotonic()
            age = now - self.last_good if self.last_good is not None else None
            return dict(self.report, error=self.error, age_s=age,
                        stale=bool(self.error) or age is None or age > .5,
                        reader_idle=self.last_batch is None or now-self.last_batch > .5)

    def run(self):
        while True:
            try:
                self.sample()
            except Exception as exc:
                with self.lock:
                    self.error = str(exc)
            time.sleep(.1)
