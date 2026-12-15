#!/usr/bin/env python3
"""
EBAZ4205 + AD9226 Full WebSDR Server
- Wideband 0-32 MHz live spectrum + waterfall (AXI DMA Channel A)
- Hardware 32-bit NCO + 6-stage CIC (R=512) + compensated FIR /2 continuous I/Q DDC (AXI FIFO Channel B)
- Real-time AM / USB / LSB / CW / NFM demodulation + AGC + S-Meter
- Independent 12-span spectrum DDC (zoom overlay), plus the original RF and audio IQ views
- HTTP streaming PCM audio -> Safari / Chrome WebAudio (works on plain HTTP!)

Usage on EBAZ4205:
  sudo python3 websdr.py
Open in Mac browser:
  http://<board-ip>:8080
"""
import ctypes
import json
import math
import os
import queue
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn
from urllib.parse import parse_qs, urlparse

import numpy as np
from telemetry import Mailbox, Monitor
from listening import ChannelMeter, Listening, empty_meter
from pynq import Clocks, MMIO, Overlay, allocate

HERE = os.path.dirname(os.path.realpath(__file__))
BIT_PATH = os.path.join(HERE, "ad9226_v45.bit")
if not all(os.path.isfile(BIT_PATH[:-4]+ext) for ext in (".bit",".hwh")):
    raise RuntimeError("V4.5 requires its matching ad9226_v45.bit and .hwh")
IQ_C_PATH = os.path.join(HERE, "iq_reader.c")
IQ_SO_PATH = os.path.join(HERE, "libiq.so")

WB_SAMPLES = 32768
WB_WORDS = WB_SAMPLES // 2
WB_BYTES = WB_SAMPLES * 2
WB_BINS = 4096

CIC_DECIM = 1024
AUD_DECIM = 4       # 62.5 kSPS / 4 = 15.625 kSPS audio
FIR_TAPS = 65
ZOOM_FFT = 16384

MODE_DEFAULTS = {
    "AM":  {"bw": 4500},
    "USB": {"bw": 2800},
    "LSB": {"bw": 2800},
    "CW":  {"bw": 500},
    "NFM": {"bw": 5500},
}


class ThreadedHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


# ----------------------------------------------------------------------
# 1. Load FPGA Bitstream & Auto-Calibrate 64.000 MHz Sample Clock
# ----------------------------------------------------------------------
print("[1/4] Loading FPGA DDC bitstream:", BIT_PATH)
ol = Overlay(BIT_PATH, download=False)
if "rx_stats" not in ol.ip_dict:
    raise RuntimeError("Missing rx_stats in V4 HWH")
ol.download()

def ip_addr(keyword, fallback):
    for name, info in ol.ip_dict.items():
        if keyword in name:
            return info["phys_addr"]
    return fallback

ADDR_DMA   = ip_addr("axi_dma", 0x40400000)
ADDR_GPIO0 = ip_addr("axi_gpio_0", 0x41200000)
ADDR_GPIO1 = ip_addr("axi_gpio_1", 0x41210000)
ADDR_FIFO  = ip_addr("axi_fifo_iq", 0x43C00000)
print(f"[INFO] IP Map: DMA=0x{ADDR_DMA:08x} GPIO0=0x{ADDR_GPIO0:08x} GPIO1=0x{ADDR_GPIO1:08x} IQ_FIFO=0x{ADDR_FIFO:08x}")

dma   = MMIO(ADDR_DMA, 0x10000)
gpio0 = MMIO(ADDR_GPIO0, 0x10000)
gpio1 = MMIO(ADDR_GPIO1, 0x10000)
fifo_mmio = MMIO(ADDR_FIFO, 0x10000)

def measure_fs(dur=0.12):
    v1 = (gpio0.read(0x08) >> 20) & 0xFFF
    t1 = time.monotonic()
    time.sleep(dur)
    v2 = (gpio0.read(0x08) >> 20) & 0xFFF
    t2 = time.monotonic()
    diff = (v2 - v1) & 0xFFF
    return (diff * 4096.0) / (t2 - t1)

try:
    Clocks.fclk0_mhz = 100.0
    time.sleep(0.12)
    fs_probe = measure_fs(0.10)
    # EBAZ4205 has 33.333 MHz PS crystal; PYNQ assumes 50 MHz -> 2/3 ratio (~42.67 MHz)
    if 36e6 < fs_probe < 49e6:
        print(f"[INFO] Detected 33.333MHz PS crystal (Fs={fs_probe/1e6:.2f} MHz). Scaling FCLK0 -> 150.0 nominal...")
        Clocks.fclk0_mhz = 150.0
        time.sleep(0.15)
except Exception as e:
    print(f"[WARN] Clocks adjustment skipped: {e}")

# Average 3 measurements for accurate NCO calibration
fs_samples = [measure_fs(0.10) for _ in range(3)]
FS_HZ = float(np.median(fs_samples))
if abs(FS_HZ - 64.0e6) < 0.8e6:
    FS_HZ = 64.0e6
elif abs(FS_HZ - 42.666667e6) < 0.5e6:
    FS_HZ = 42.666667e6

FS_IQ  = FS_HZ / CIC_DECIM
FS_AUD = FS_IQ / AUD_DECIM
print(f"[2/4] Calibrated ADC Fs = {FS_HZ/1e6:.4f} MHz | DDC I/Q = {FS_IQ:.1f} Hz | Audio = {FS_AUD:.1f} Hz")


# ----------------------------------------------------------------------
# 2. Compile & Load Fast C MMIO FIFO Reader (native capture required)
# ----------------------------------------------------------------------
mailbox = Mailbox(MMIO(ol.ip_dict["rx_stats"]["phys_addr"], 0x10000))
boot_lost = mailbox.read()["lost"]
c_lib = None
if os.path.exists(IQ_C_PATH):
    if not os.path.exists(IQ_SO_PATH) or os.path.getmtime(IQ_C_PATH) > os.path.getmtime(IQ_SO_PATH):
        print("[3/4] Compiling libiq.so for fast zero-overhead FIFO drain...")
        r = subprocess.run(["gcc", "-O3", "-ffast-math", "-shared", "-fPIC", IQ_C_PATH, "-pthread", "-lm", "-o", IQ_SO_PATH],
                           stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        if r.returncode != 0:
            print("[WARN] gcc failed, native build failed:", r.stderr.decode(errors="ignore"))
    if os.path.exists(IQ_SO_PATH):
        try:
            lib = ctypes.CDLL(IQ_SO_PATH)
            lib.iq_init.argtypes = [ctypes.c_uint32]
            lib.iq_init.restype = ctypes.c_int
            lib.iq_reset.argtypes = []
            lib.pop_iq.argtypes = [ctypes.POINTER(ctypes.c_int16), ctypes.c_int]
            lib.pop_iq.restype = ctypes.c_int
            lib.c_fft_iq_db.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_void_p]
            lib.reader_stats.argtypes = [ctypes.POINTER(ctypes.c_uint32)]
            lib.reader_stats.restype = None
            lib.iq_tune_barrier.argtypes = []
            lib.iq_tune_barrier.restype = None
            lib.dropped_iq.restype = ctypes.c_uint
            lib.fir4.argtypes=[ctypes.c_void_p]*3+[ctypes.c_int]*2
            lib.fir4.restype=None
            rc = lib.iq_init(ADDR_FIFO)
            if rc == 0:
                c_lib = lib
                print("[OK] libiq.so active (C /dev/mem fast FIFO reader)")
        except Exception as e:
            print("[WARN] Could not load libiq.so:", e)

if c_lib is None:
    print("[INFO] Using Python MMIO FIFO reader")
    fifo_mmio.write(0x18, 0xA5)
    fifo_mmio.write(0x00, 0xFFFFFFFF)

def reset_iq_fifo():
    if c_lib is not None:
        c_lib.iq_reset()
    else:
        fifo_mmio.write(0x18, 0xA5)
        fifo_mmio.write(0x00, 0xFFFFFFFF)

iq_raw_buf = np.zeros(8192 * 2, dtype=np.int16)
iq_raw_ptr = iq_raw_buf.ctypes.data_as(ctypes.POINTER(ctypes.c_int16))

def read_iq_chunk():
    if c_lib is not None:
        n = c_lib.pop_iq(iq_raw_ptr, 8192)
        if n <= 0:
            return None
        pairs = iq_raw_buf[: 2 * n].reshape(n, 2)
        return pairs[:, 0].astype(np.float32) + 1j * pairs[:, 1].astype(np.float32)
    else:
        out = []
        while len(out) < 2048:
            occ = fifo_mmio.read(0x1C) & 0x7FFFFF
            if occ < 128:
                break
            words = (fifo_mmio.read(0x24) & 0x7FFFFF) >> 2
            if words == 0 or words > 64 or words > (occ - 32):
                fifo_mmio.write(0x18, 0xA5)
                break
            for _ in range(words):
                w = fifo_mmio.read(0x20)
                i_v = w & 0xFFFF
                q_v = (w >> 16) & 0xFFFF
                if i_v >= 32768: i_v -= 65536
                if q_v >= 32768: q_v -= 65536
                out.append(complex(i_v, q_v))
        if not out:
            return None
        return np.array(out, dtype=np.complex64)


# ----------------------------------------------------------------------
# 3. Shared SDR State & Filter Designer
# ----------------------------------------------------------------------
state_lock = threading.Lock()
PPM_PATH = os.path.join(HERE, "clock.ppm")
def parse_ppm(raw):
    v = float(raw)
    if not -100 <= v <= 100:
        raise ValueError("invalid clock ppm")
    return round(v, 2)

def load_ppm():
    try:
        with open(PPM_PATH) as fp:
            return parse_ppm(fp.read())
    except (ValueError, OSError):
        return 0.0

def save_ppm(v):
    # Caller holds state_lock. Replace the small settings file atomically.
    import tempfile
    with tempfile.NamedTemporaryFile(mode="w", dir=HERE, delete=False) as tmp:
        tmp.write("%.2f\n" % v)
    os.replace(tmp.name, PPM_PATH)

def clock_hz():
    # Keep nominal PCM block sizes and the FT8 timebase unchanged.
    return FS_HZ * (1.0 + state["ppm"] * 1e-6)

state = {
    "ppm": load_ppm(),
    "freq_hz": 7200000.0,
    "mode": "AM",
    "bw": 4500.0,
    "nr": 0, "anf": 0, "notch_hz": None, "meter": empty_meter(),
    "nb": 0, "auto_gain": 1, "nb_wide": 0, "nb_sens": 0, "deep": 0,
    "ddc_gain": 12,       # Auto ceiling; manual mode uses fixed steps
    "squelch": -120.0,    # dBFS
    "s_db": -100.0,
    "clip": 0,
    "iq_pkts": 0, "iq_lost_legacy": 0, "test": 0, "bypass": 0,
}

def design_complex_fir(mode, bw, fs_iq):
    bw = max(200.0, min(float(bw), fs_iq * 0.11))
    if mode == "AM":
        f_lo, f_hi = -bw, +bw
    elif mode == "USB":
        f_lo, f_hi = 200.0, max(500.0, bw)
    elif mode == "LSB":
        f_lo, f_hi = -max(500.0, bw), -200.0
    elif mode == "CW":
        f_lo, f_hi = 700.0 - bw * 0.5, 700.0 + bw * 0.5
    else:  # NFM
        f_lo, f_hi = -bw, +bw

    f_mid  = 0.5 * (f_lo + f_hi)
    f_half = 0.5 * (f_hi - f_lo)
    n = np.arange(FIR_TAPS, dtype=np.float64) - (FIR_TAPS - 1) / 2.0
    # Blackman-Harris window (>75 dB stopband rejection)
    k = np.arange(FIR_TAPS, dtype=np.float64) / (FIR_TAPS - 1)
    win = (0.35875 - 0.48829 * np.cos(2 * np.pi * k)
           + 0.14128 * np.cos(4 * np.pi * k)
           - 0.01168 * np.cos(6 * np.pi * k))
    h_lp = 2.0 * (f_half / fs_iq) * np.sinc(2.0 * (f_half / fs_iq) * n) * win
    norm = np.sum(h_lp)
    if norm > 0:
        h_lp /= norm
    h_bp = h_lp * np.exp(1j * 2.0 * np.pi * (f_mid / fs_iq) * n)
    # Reverse for direct dot product convolution
    return h_bp[::-1].astype(np.complex64)

fir_lock = threading.Lock()
fir_taps_rev = design_complex_fir(state["mode"], state["bw"], FS_IQ)

gpio0_lock = threading.Lock()

# Wideband starts must replay the last committed tuple, even while an HTTP
# handler is editing state. The strobe is independent of the commit toggle.
committed_ctrl = 0x100
committed_phase = None
tune_serial = 0

def apply_hardware_tune():
    global committed_ctrl, committed_phase, tune_serial
    with gpio0_lock:
        with state_lock:
            fs = clock_hz()
            f = max(10000.0, min(state["freq_hz"], fs * 0.499))
            base = ((WB_WORDS << 16) | 0x900 | ((int(state["ddc_gain"]) & 15) << 4)
                    | (state["nb_wide"] << 12) | (state["nb_sens"] << 13) | (state["deep"] << 15)
                    | (state["nb"] << 9) | (state["auto_gain"] << 10)
                    | (state["test"] << 1) | (state["bypass"] << 2))
        phase = int(round((f / fs) * (1 << 32))) & 0xFFFFFFFF
        if (committed_ctrl & ~8, committed_phase) == (base, phase):
            return
        next_ctrl = base | ((committed_ctrl ^ 8) & 8)
        gpio1.write(0, phase)
        gpio0.write(0, next_ctrl)
        committed_phase, committed_ctrl = phase, next_ctrl
        if tune_serial:
            c_lib.iq_tune_barrier()
        tune_serial += 1

if c_lib is None:
    raise RuntimeError("V4 native FIFO reader unavailable")
gpio0.write(0, committed_ctrl)
reset_iq_fifo()
if c_lib.start_reader() != 0:
    raise RuntimeError("V4 native FIFO reader failed")
apply_hardware_tune()
for _ in range(20):
    if mailbox.read()["rx_ready"]:
        break
    time.sleep(.005)
else:
    raise RuntimeError("FPGA did not acknowledge RX enable")
monitor = Monitor(mailbox, c_lib, boot_lost)
threading.Thread(target=monitor.run, name="rx-stats", daemon=True).start()
fft_lock = threading.Lock()
import struct
line_cv = threading.Condition()
lines = {}
demand = {}
from collections import OrderedDict
windows = OrderedDict()

def busy(k):
    return demand.get(k,0)>time.monotonic()
def publish(k,db,center,width,revision=0,clip=0):
    # Quarter-dB resolution, little endian, immutable for concurrent clients.
    buf=np.rint(db*4).astype('<i2').tobytes()
    with line_cv:
        seq=1+lines.get(k,(0,))[0]
        lines[k]=(seq,revision,center,width,clip,buf)
        line_cv.notify_all()

def fft_db(samples, start, count, bins):
    raw = np.ascontiguousarray(samples, dtype=np.int16)
    out = np.empty(bins, dtype=np.float32)
    rc = c_lib.c_fft_iq_db(raw.ctypes.data, raw.size//2, start, count, bins, out.ctypes.data)
    if rc:
        raise RuntimeError("C FFT failed %d" % rc)
    return out.astype(np.float64)


# ----------------------------------------------------------------------
# 4. Audio Client Broadcast & Real-Time DSP Thread (Channel B)
# ----------------------------------------------------------------------
clients_lock = threading.Lock()
audio_clients = []

def broadcast_pcm(pcm_bytes):
    with clients_lock:
        dead = []
        for q in audio_clients:
            try:
                q.put_nowait(pcm_bytes)
            except queue.Full:
                try:
                    q.get_nowait()
                    q.put_nowait(pcm_bytes)
                except Exception:
                    dead.append(q)
        for q in dead:
            if q in audio_clients:
                audio_clients.remove(q)

zoom_lock = threading.Lock()
latest_zoom = {"bins": [], "span_khz": round(FS_IQ / 1000.0, 2), "s_db": -100.0, "clip": 0}

from radio import FT8
ft8=FT8(HERE)

def dsp_worker():
    global latest_zoom
    overlap = np.zeros(FIR_TAPS - 1, dtype=np.complex64)
    iq_ring = np.zeros(ZOOM_FFT, dtype=np.complex64)


    agc_gain = 1.0
    dc_est = None
    # 40 Hz envelope DC blocker, continuous across variable FIFO chunks.
    # Precompute the one-pole coefficients for up to 8192 input samples.
    alpha_dc = 1.0 - math.exp(-2.0 * math.pi * 40.0 * AUD_DECIM / FS_IQ)
    decay = (1.0 - alpha_dc) ** np.arange(1, 8192 // AUD_DECIM + 1, dtype=np.float64)
    drive = alpha_dc / decay
    meter = ChannelMeter(FS_IQ)
    listening = Listening(FS_AUD)
    previous_gain = None
    fm_prev = np.complex64(1.0 + 0j)
    last_zoom_ts = 0.0
    dec_phase = 0

    while True:
        serial = tune_serial
        chunk = read_iq_chunk()
        if chunk is None or len(chunk) == 0:
            time.sleep(0.004)
            continue

        with state_lock:
            mode_at_read, bw_at_read = state["mode"], state["bw"]
            gain = (state["ddc_gain"], state["freq_hz"], state["test"], state["bypass"],
                    tune_serial, mode_at_read, bw_at_read)
        if gain != previous_gain:
            # Flush stale history after a retune or source change.
            previous_gain = gain
            meter.reset()
            listening.clear()
            overlap.fill(0)
            iq_ring.fill(0)
            dc_est = None
            fm_prev = np.complex64(1.0 + 0j)
            dec_phase = 0
            continue


        # Update narrowband zoom ring buffer
        nc = len(chunk)
        if nc >= ZOOM_FFT:
            iq_ring[:] = chunk[-ZOOM_FFT:]
        else:
            iq_ring[:-nc] = iq_ring[nc:]
            iq_ring[-nc:] = chunk

        # Complex FIR + exact 4x decimation (continuous across chunks)
        x = np.concatenate((overlap, chunk))
        with fir_lock:
            h = fir_taps_rev

        n_avail = len(x) - FIR_TAPS + 1
        if n_avail > dec_phase:
            starts = np.arange(dec_phase, n_avail, AUD_DECIM)
            n_out = len(starts)
            if n_out > 0:
                base_off = starts[0]
                y = np.empty(n_out, dtype=np.complex64)
                c_lib.fir4(x.ctypes.data+int(base_off)*8,h.ctypes.data,y.ctypes.data,n_out,FIR_TAPS)
                dec_phase = int((starts[-1] + AUD_DECIM) - n_avail)
            else:
                y = None
        else:
            dec_phase -= n_avail
            y = None

        overlap = x[-(FIR_TAPS - 1):].copy()

        if y is not None and len(y) > 0:
            # Preserve post-gain dBFS for squelch and the legacy line protocol.
            p_rms = float(np.sqrt(np.mean(y.real * y.real + y.imag * y.imag) + 1e-12))
            s_db = 20.0 * math.log10(p_rms / 32768.0 + 1e-9)

            with state_lock:
                mode = state["mode"]
                squelch = state["squelch"]
                nr,anf = state["nr"],state["anf"]
                automatic = state["auto_gain"]
                state["s_db"] = round(s_db, 1)

            # Demodulate
            if mode == "AM":
                env = np.abs(y)
                # Remove sub-audio fading before AGC, without block boundaries.
                if dc_est is None:
                    dc_est = float(env[0])
                dc = decay[:n_out] * (dc_est + np.cumsum(env * drive[:n_out]))
                dc_est = dc[-1]
                aud = env - dc
            elif mode in ("USB", "LSB", "CW"):
                aud = y.real
            else:  # NFM
                y_shift = np.empty_like(y)
                y_shift[0] = fm_prev
                y_shift[1:] = y[:-1]
                fm_prev = y[-1]
                aud = np.angle(y * np.conj(y_shift)) * 12000.0

            # Tap USB before squelch, playback AGC and limiter.
            health = monitor.status()
            if serial != tune_serial:
                continue
            with state_lock:
                ft_key=(int(state["freq_hz"]),state["bw"],state["ddc_gain"],state["bypass"],state["ppm"],
                        c_lib.dropped_iq(),serial,health["generation"]) if (
                            mode=="USB" and not state["test"] and FS_AUD==15625
                            and health["ready"] and not health["stale"] and not health["reader_idle"]) else None
            ft8.feed(aud,ft_key,time.time())
            reading = meter.update(iq_ring,nc,h,health,serial,automatic,gain[0])
            # Smooth AGC (fast attack, slow release, linear ramp within block)
            aud_rms = float(np.sqrt(np.mean(aud * aud) + 1e-12))
            if s_db < squelch:
                target_gain = 0.0
            else:
                target_gain = min(1600.0, 6500.0 / (aud_rms + 3.0))
            alpha = 0.35 if target_gain < agc_gain else 0.045
            new_gain = agc_gain + alpha * (target_gain - agc_gain)
            g_vec = np.linspace(agc_gain, new_gain, len(aud), dtype=np.float32)
            agc_gain = new_gain

            # Compute AGC from unprocessed audio so it cannot undo NR attenuation.
            playback = listening.process(aud, nr, anf, mode)
            with state_lock:
                if serial != tune_serial or (mode_at_read,bw_at_read) != (state["mode"],state["bw"]):
                    continue
                state["meter"] = reading
                state["notch_hz"] = listening.notch
            scaled = np.tanh((playback * g_vec) / 24000.0) * 28000.0
            pcm = scaled.astype("<i2").tobytes()
            broadcast_pcm(pcm)

        # Periodically update narrowband zoom spectrum (~15 FPS)
        now = time.monotonic()
        if now - last_zoom_ts >= (0.15 if nc>4096 else (0.045 if busy("iq") else 0.115)):
            last_zoom_ts = now
            iq_stat = gpio1.read(0x08)
            clip_flag = iq_stat & 0x3
            pkts = (iq_stat >> 16) & 0xFFFF

            z_db = fft_db(iq_ring.view(np.float32), 0, ZOOM_FFT, ZOOM_FFT if busy("iq") else 1024)
            if len(z_db)==ZOOM_FFT:
                publish("iq",z_db,gain[1],clock_hz()/CIC_DECIM,clip=clip_flag)
                z_db=z_db.reshape(1024,-1).max(axis=1)
            lost = c_lib.dropped_iq()
            with state_lock:
                state["clip"] = clip_flag
                state["iq_pkts"] = pkts
                state["iq_lost_legacy"] = (iq_stat >> 2) & 0x3fff
                state["reader_lost"] = lost
                cur_sdb = state["s_db"]

            with zoom_lock:
                latest_zoom = {
                    "bins": np.round(z_db,1).tolist(),
                    "span_khz": round(FS_IQ / 1000.0, 2),
                    "s_db": cur_sdb,
                    "clip": clip_flag,
                    "pkts": pkts, "lost": lost, "fpga_lost": monitor.status().get("runtime_lost"),
                }


# ----------------------------------------------------------------------
# 5. Wideband 0-32 MHz Snapshot Thread (Channel A - AXI DMA)
# ----------------------------------------------------------------------
wb_buf = allocate(shape=(WB_SAMPLES,), dtype=np.int16)
wb_phys = wb_buf.physical_address
wb_win = np.hanning(WB_SAMPLES).astype(np.float32)
wb_lock = threading.Lock()
latest_wb = {"fs_mhz": clock_hz() / 1e6, "bins": [], "min": 0, "max": 0, "std": 0.0, "otr": 0}

def wb_worker():
    global latest_wb
    z=np.zeros((WB_SAMPLES,2),np.int16)
    while True:
        start=time.monotonic()
        try:
            dma.write(0x30, 4)
            until = time.monotonic()+0.05
            while dma.read(0x30) & 4:
                if time.monotonic() > until:
                    raise RuntimeError("WB reset timeout")
            dma.write(0x30, 1)
            dma.write(0x48, wb_phys)
            dma.write(0x58, WB_BYTES)
            with gpio0_lock:
                base = committed_ctrl
                gpio0.write(0, base)
                gpio0.write(0, base | 1)
                gpio0.write(0, base)
            until = time.monotonic()+0.4
            while True:
                status = dma.read(0x34)
                if status & 0x70 or time.monotonic() > until:
                    raise RuntimeError("WB DMA error or timeout")
                if status & 2:
                    break
                time.sleep(0.002)
            live = gpio0.read(8)
            if (live & (1<<17)) or dma.read(0x58)!=WB_BYTES:
                raise RuntimeError("WB frame lost samples")
            wb_buf.invalidate()
            otr = (live >> 16) & 1
            sig = np.array(wb_buf, dtype=np.float32)
            s_min, s_max, s_std = int(sig.min()), int(sig.max()), float(sig.std())
            z[:,0]=wb_buf-int(round(float(sig.mean())))
            if busy("rf"):
                db=fft_db(z,WB_SAMPLES//2,WB_SAMPLES//2,WB_SAMPLES//2)+24.0824
                publish("rf",db,clock_hz()/4,clock_hz()/2,clip=otr)
                binned=db.reshape(WB_BINS,-1).max(axis=1)
            else:
                spec=np.abs(np.fft.rfft((sig-sig.mean())*wb_win))/(WB_SAMPLES*0.5*2048.0)
                binned=(20*np.log10(spec[:-1]+1e-7)).reshape(WB_BINS,-1).max(axis=1)
            with wb_lock:
                latest_wb = {
                    "fs_mhz": clock_hz() / 1e6,
                    "bins": np.round(binned,1).tolist(),
                    "min": s_min,
                    "max": s_max,
                    "std": round(s_std, 2),
                    "otr": otr,
                }
        except Exception as e:
            with wb_lock:
                latest_wb = dict(bins=[], error=str(e))
            print("[ERR] wb:", e)
            time.sleep(0.3)
        time.sleep(max(.001,(.048 if busy("rf") else .3)-(time.monotonic()-start)))


# ----------------------------------------------------------------------
# 6. Single-Page WebSDR Frontend (Safari / Chrome compatible, zero deps)
# ----------------------------------------------------------------------
# 5b. Spectrum DDC. One owner for zoom_dma on HP1. The RF snapshot
# and the listening receiver continue on their original interfaces.
SCAN_N = 16384
SCAN_BYTES = (SCAN_N + 1) * 4
scan_available = "zoom_ctrl" in ol.ip_dict and "zoom_dma" in ol.ip_dict
scan_lock = threading.Lock()
scan_config = dict(available=scan_available, exponent=7, center_hz=7200000,
                   follow=True, gain=6, revision=1)
scan_last = dict(bins=[], seq=0, revision=0)
if scan_available:
    scan_ctl = MMIO(ol.ip_dict["zoom_ctrl"]["phys_addr"], 0x10000)
    scan_dma = MMIO(ol.ip_dict["zoom_dma"]["phys_addr"], 0x10000)
    scan_buffer = allocate(shape=(SCAN_N + 1,), dtype=np.uint32)

    print("[OK] Independent spectrum DDC, HP1 DMA, CIC6 + FIR /2")


def scan_span(exponent):
    return clock_hz() / (4 * (1 << exponent))


def scan_update(qs):
    # Validate a whole update before committing it, including the actual
    # Nyquist boundary rather than a nominal 32 MHz.
    with state_lock:
        tuned = state["freq_hz"]
        source = (state["test"] | (state["bypass"] << 1))
    with scan_lock:
        cfg = dict(scan_config)
        if not cfg["available"]:
            return cfg
        def field(key, default):
            return int(qs[key][0]) if key in qs else default
        exp = field("exponent", cfg["exponent"])
        gain = field("gain", cfg["gain"])
        follow = field("follow", int(cfg["follow"]))
        if not 3 <= exp <= 14 or not 0 <= gain <= 10 or follow not in (0, 1):
            raise ValueError("Invalid spectrum controls")
        center = tuned if follow else field("center_hz", cfg["center_hz"])
        half = scan_span(exp) * 0.5
        center = max(math.ceil(half), min(center, math.floor(clock_hz()/2-half)))
        cfg.update(fft_n=SCAN_N, bin_hz=2*half/(SCAN_N//2), source=source, exponent=exp, gain=gain, follow=bool(follow),
                   center_hz=int(round(center)), span_hz=2*half)
        if cfg != scan_config:
            cfg["revision"] += 1
            scan_config.update(cfg)
        return cfg


def capture_spectrum(cfg, seq):
    exp, gain = cfg["exponent"], cfg["gain"]
    tag = seq & 0xffff
    ctrl = (tag << 16) | (gain << 8) | (exp << 4)
    phase = int(round(cfg["center_hz"] / clock_hz() * (1 << 32)))
    scan_ctl.write(8, ctrl)
    scan_ctl.write(0, phase)
    # Reset only this DMA. Program address and byte count before strobing.
    scan_dma.write(0x30, 4)
    until = time.monotonic() + 0.05
    while scan_dma.read(0x30) & 4:
        if time.monotonic() > until:
            raise RuntimeError("HP1 reset timeout")
    scan_dma.write(0x30, 1)
    scan_dma.write(0x48, int(scan_buffer.physical_address))
    scan_dma.write(0x58, SCAN_BYTES)
    capture_time = (SCAN_N+32)*2*(1 << exp)/FS_HZ
    until = time.monotonic() + capture_time + 0.45
    scan_ctl.write(8, ctrl | 1)
    try:
        time.sleep(max(0.001, capture_time*0.98))
        while True:
            status = scan_dma.read(0x34)
            if status & 0x70:
                raise RuntimeError("HP1 S2MM error 0x%x" % status)
            if status & 2:
                break
            if time.monotonic() > until:
                raise RuntimeError("HP1 capture timeout 0x%x" % status)
            time.sleep(0.001)
    finally:
        scan_ctl.write(8, ctrl)
    if scan_dma.read(0x58) != SCAN_BYTES:
        raise RuntimeError("Short spectrum packet")
    scan_buffer.invalidate()
    footer = int(scan_buffer[-1])
    if (footer & 0xfffcffff) != ((0xdb << 24) | (exp << 20) | tag):
        raise RuntimeError("Unexpected frame tag 0x%08x" % footer)
    if footer & (1 << 17):
        raise RuntimeError("Spectrum frame lost samples")
    samples = np.asarray(scan_buffer)[:-1].view("<i2").reshape(SCAN_N,2)
    db = fft_db(samples, SCAN_N//4, SCAN_N//2, SCAN_N//2)
    publish(cfg.get("window","ddc"),db,cfg["center_hz"],cfg["span_hz"],cfg["revision"],int(bool(footer & 65536)))
    if "window" in cfg: return None
    return dict(bins=np.round(db,1).tolist(),seq=seq,clip=int(bool(footer & 65536)),
                revision=cfg["revision"], center_hz=cfg["center_hz"],
                span_hz=cfg["span_hz"], bin_hz=cfg["span_hz"]/(SCAN_N//2),
                fft_n=SCAN_N, gain=gain, exponent=exp)


def spectrum_worker():
    global scan_last
    seq = 0
    last_base = 0
    while True:
        cfg = scan_update({})
        now=time.monotonic()
        with line_cv:
            for k in list(windows):
                if windows[k]<now:
                    del windows[k]
                    lines.pop(k,None)
            if windows and not (busy("legacy") and now-last_base>.35):
                key=next(iter(windows))
                windows.move_to_end(key)
                center,exp,g=key
                cfg.update(window=key,exponent=exp,center_hz=center,gain=g,span_hz=scan_span(exp),revision=0)
            else:
                last_base=now
        seq += 1
        start = time.monotonic()
        try:
            frame = capture_spectrum(cfg, seq)
        except Exception as exc:
            print("[ERR] spectrum:", exc)
            frame = dict(bins=[],seq=seq,revision=cfg["revision"],error=str(exc))
            time.sleep(0.3)
        with scan_lock:
            if "window" not in cfg and cfg["revision"] == scan_config["revision"]:
                scan_last = frame
        period=.041 if (windows or busy("ddc")) else .32
        while time.monotonic()-start<period:
            if (windows or busy("ddc")) and time.monotonic()-start>.041: break
            time.sleep(.006)


HTML = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<title>WebSDR · EBAZ4205</title>
<link rel="icon" href="data:,">
<style>
:root{color-scheme:dark;--bg:#101317;--panel:#20252d;--edge:#373e48;--muted:#a7b3c3;--ice:#79c3ff;--blue:#338fea;--mono:Menlo,Consolas,monospace}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:#edf1f7;font:13px/1.4 -apple-system,BlinkMacSystemFont,"Segoe UI","PingFang SC","Microsoft YaHei",sans-serif;height:100vh;height:100dvh;min-height:510px;display:grid;grid-template-rows:68px minmax(0,1fr) 29px}
button,input,select{font:inherit;color:inherit}
button,select,summary,input[type=range],input[type=checkbox]{cursor:pointer}
button,.row,header,footer,summary,.tools,.level,.meterTop,.station,.tabs{display:flex;align-items:center;gap:8px}
button{justify-content:center;border:1px solid transparent;background:none;border-radius:4px;padding:0 8px;height:30px;white-space:nowrap}
button:hover,summary:hover{background:#384352}
button:active{background:#425268}
button[aria-pressed=true]{background:#254d73;color:#c7e7ff;border-color:#3974ad}
button[title]:focus-visible,select:focus-visible,input:focus-visible,summary:focus-visible{outline:2px solid var(--ice);outline-offset:1px}
[hidden]{display:none!important}
svg{width:17px;height:17px;flex:none;stroke:currentColor;fill:none;stroke-width:1.8;stroke-linecap:round;stroke-linejoin:round}
.grow{flex:1}
.icon{width:30px;padding:0;flex:none;color:#c3cdd9}
.sep{height:25px;border-left:1px solid #414751}
.mono,output,time,.station b{font:12px var(--mono)}
header{gap:13px;padding:0 15px 0 10px;background:linear-gradient(#2b313b,#20252d);border-bottom:1px solid #090b0e;box-shadow:0 1px 0 #404653 inset}
.brand{font-size:18px;font-weight:680;letter-spacing:-.6px;gap:7px;margin-right:4px}
.brand svg{width:28px;height:28px;color:#65b9ff;stroke-width:3}
#audioBtn{width:38px;height:38px;padding:0;background:linear-gradient(#3598f3,#1971c8);border-color:#469aeb;color:white;border-radius:6px}
#audioBtn[aria-pressed=true]{background:#31475c;color:#88ceff}
#audioBtn svg{fill:currentColor;stroke-width:2.4}
#audioBtn span,.sr{position:absolute;width:1px;height:1px;overflow:hidden;clip-path:inset(50%)}
.volume{gap:6px}#vol{width:clamp(65px,7vw,125px)}#volVal{min-width:4ch}
#dial{gap:4px;padding:0 6px;height:54px;position:relative}
#digits{display:flex;align-items:baseline;gap:0;color:#f3f8ff;font:600 clamp(32px,3vw,45px)/1 var(--mono);user-select:none}
#digits button{height:1.28em;padding:0 .025em;color:inherit;border:0;position:relative;border-radius:3px}
#digits button:hover,#digits button:focus-visible{color:white;background:#2369ad}
#digits i{font-style:normal;color:#788fa9;margin:0 -.06em;font-size:.8em}
#digits .dim{color:#697788}
#unit{font:15px var(--mono);color:var(--muted);align-self:flex-end;margin:0 3px 9px}
#freqInput{background:#111923;border:1px solid var(--blue);font:600 25px var(--mono);padding:4px 7px;width:10.5ch}
#save[aria-pressed=true]{color:#ffcf68;background:none;border-color:transparent}#save[aria-pressed=true] svg{fill:currentColor}
.level{display:block;width:clamp(170px,20vw,355px);margin-left:auto}
.quality{display:grid;grid-template-columns:1fr 1fr;gap:6px;font-size:11px;color:var(--muted)}
.quality>div{background:#111b24;border:1px solid #293945;border-radius:6px;padding:7px}
.quality output{display:block;margin-top:4px;color:#8be0d5;font:12px var(--mono);white-space:nowrap}
.listenHint,#notchRead{font-size:11px;color:var(--muted)}
.gainMore{padding:0 6px 6px}
.gainMore .row,.group>label.row{justify-content:space-between}
.meterTop{justify-content:space-between;font:11px var(--mono);color:var(--muted)}
#sTxt{color:#e2eaff;font-size:13px}
.meter{height:9px;background:#10151b;margin:5px 0 3px;mask:repeating-linear-gradient(90deg,black 0 4px,transparent 4px 6px);-webkit-mask:repeating-linear-gradient(90deg,black 0 4px,transparent 4px 6px)}
#sbar{height:100%;background:linear-gradient(90deg,#35ab87,#68e097 57%,#ffdf60 78%,#ff5f49);clip-path:inset(0 100% 0 0)}
.ticks{display:flex;justify-content:space-between;color:#a6b2c2;font:10px var(--mono)}
main{display:flex;min-height:0;position:relative}
aside{width:254px;flex:none;background:#1d2229;border-right:1px solid #080b10;overflow:auto;scrollbar-width:thin;scrollbar-color:#465364 transparent}
summary,.tabs{list-style:none;height:36px;padding:0 12px;background:linear-gradient(#303843,#29303a);border-top:1px solid #414955;border-bottom:1px solid #11161b;font-weight:600}
summary::-webkit-details-marker{display:none}
summary svg:first-child{color:var(--ice)}
summary svg:last-child{margin-left:auto;width:14px}
details:not([open]) summary svg:last-child{transform:rotate(-90deg)}
.group{padding:10px 12px 12px;display:grid;gap:7px}
.source{justify-content:space-between;color:#e7edf6;font-weight:600}
.type{font:11px var(--mono);color:#9dabbd}
#modeBar{display:grid;grid-template-columns:repeat(5,1fr);gap:3px;margin:2px 0 4px}
#modeBar button,.steps button,.tools .tab,#reset{background:#2c3440;border-color:#414b59;font:600 12px var(--mono);padding:0 4px}
#modeBar button:hover,.steps button:hover,.tools .tab:hover,#reset:hover{background:#384759}
#modeBar button[aria-pressed=true],.tools .tab[aria-pressed=true]{background:#2469ab;border-color:#448cd0;color:white}
.control,.steps{display:grid;grid-template-columns:56px minmax(0,1fr) 61px;gap:6px;align-items:center;min-height:27px;font-size:12px;color:#cbd4de}
.steps{grid-template-columns:56px 28px 1fr 28px}
.steps button,.steps select{height:27px}
select{border:1px solid #404957;background:#12171d;border-radius:3px;padding:0 5px;text-align:center}
output{text-align:right;color:#e1e9f5}
input[type=range]{accent-color:var(--blue);width:100%;min-width:0;margin:0;height:22px}
input[type=range]:not(.vertical){appearance:none;-webkit-appearance:none;background:transparent}
input[type=range]:not(.vertical)::-webkit-slider-runnable-track{height:4px;border-radius:2px;background:linear-gradient(90deg,#50a8fa var(--p),#454f5c var(--p))}
input[type=range]:not(.vertical)::-webkit-slider-thumb{appearance:none;-webkit-appearance:none;width:11px;height:15px;background:linear-gradient(#fff,#bbc7d4);border-radius:3px;margin-top:-5.5px;box-shadow:0 1px 3px #0008}
input[type=checkbox]{margin:0;accent-color:var(--blue);height:14px;width:14px}
.checks{justify-content:space-between;color:#cfdae7;font-size:12px;min-height:25px}
.tabs{padding:0;gap:0;height:39px}
.tabs button{flex:1;height:100%;border:0;font-size:12px;border-radius:0;color:#b7c3d4}
.tabs button[aria-pressed=true]{background:#222a35;color:#cce6ff;box-shadow:inset 0 -2px #52a9ff}
.tabs svg{height:15px;width:15px}
#stations{padding:4px 0}
.station{display:grid;grid-template-columns:1fr auto 33px;gap:6px;width:100%;height:32px;padding:0 10px;font-size:12px;text-align:left;color:#d3dce8;border-radius:0}
.station b{font-size:11px}
.station small{font:11px var(--mono);color:var(--muted);text-align:right}
.station[aria-current=true]{background:#1d4266;box-shadow:inset 3px 0 #69baff;color:#fff}
#stations p{color:var(--muted);text-align:center;margin:20px 0;font-size:12px}
#scope{flex:1;min-width:0;display:flex;flex-direction:column}
.tools{height:40px;flex:none;gap:6px;background:#1d232c;padding:0 8px;border-bottom:1px solid #090b0e}
.tools .tab{font-size:12px;font-weight:500;padding:0 12px;height:26px}
#span,#cursor,#limits{color:#b3c3d6;white-space:nowrap;font:12px var(--mono)}
#span{margin-left:6px}#cursor{color:#c6d7ed}
.tools .sep{height:18px;margin:0 3px}
.tools .icon[aria-pressed=true]{color:#ffc876;background:#423524;border-color:#826034}
#display{display:flex;min-height:0;flex:1}
#plots{display:flex;flex-direction:column;flex:1;min-width:0;min-height:0;background:#050709}
.plot{display:grid;position:relative;isolation:isolate;min-height:0;min-width:0;overflow:hidden;grid-template-columns:minmax(0,1fr)}
.plot.big{grid-template-rows:minmax(0,var(--split,47%)) 27px minmax(0,1fr);order:1;flex:1}
.plot.mini{height:clamp(90px,17vh,175px);grid-template-rows:55% 20px minmax(0,1fr);border-bottom:3px solid #343c46}
canvas{width:100%;height:100%;display:block;min-width:0;min-height:0;cursor:crosshair;background:#070a10;touch-action:none}
.wf{background:#00032a}
.axis{position:relative;cursor:ns-resize;user-select:none;touch-action:none;z-index:2;background:linear-gradient(#272f3a,#1c222b);border-block:1px solid #414a57;overflow:hidden}
.mini .axis{cursor:crosshair;background:#141b24}
.tick{position:absolute;top:50%;transform:translate(-50%,-50%);white-space:nowrap;font:11px var(--mono);color:#ced9e9}
.mini .tick{font-size:10px;color:#9eafc4}
.marker,.pass,.guide{position:absolute;pointer-events:none;inset-block:0}
.marker{width:1px;background:#ff4949;z-index:1;box-shadow:0 0 3px #ff00005e}
.marker:before{content:"";position:absolute;left:-5px;top:0;border:5px solid transparent;border-top:8px solid #ff4949}
.pass{background:#dde9ff24;border-inline:1px solid #e5edff57}
.guide{border-left:1px dashed #b4e1ffce;z-index:1}
.guide span{position:absolute;top:10px;left:6px;background:#141c29e8;color:white;border:1px solid #63738c;border-radius:3px;font:12px var(--mono);white-space:nowrap;padding:5px 7px}
.empty{position:absolute;inset:0;display:grid;place-items:center;pointer-events:none;background:#040914a3;color:#c7d4e6;z-index:3}
.plotLabel{position:absolute;top:6px;right:8px;color:#bccde3;background:#0b111bb3;font:11px var(--mono);pointer-events:none;padding:2px 5px}
#rail{display:flex;align-items:stretch;background:#212731;border-left:1px solid #383f4a;padding:10px 4px;gap:2px;width:111px}
#rail label{font-size:11px;color:#bac6d5;display:flex;flex:1;min-width:0;flex-direction:column;align-items:center;gap:9px}
#rail output{font-size:11px;color:#dbeaff}
input.vertical{writing-mode:vertical-lr;direction:rtl;appearance:slider-vertical;flex:1;min-height:60px;width:20px;height:auto;accent-color:#69acf0}
#legend{width:8px;flex:none;border-left:1px solid #222;opacity:.95}
footer{gap:18px;background:#222832;color:#b4c2d4;font:11px var(--mono);padding:0 13px;border-top:1px solid #3a424e;white-space:nowrap}
#status{color:#78e9ad;display:flex;align-items:center;gap:7px;font:12px sans-serif}
#status:before{content:"";background:currentColor;width:7px;height:7px;border-radius:50%}
#status.warn,#alert{color:#ffc165}
#toast{position:fixed;left:50%;bottom:42px;transform:translateX(-50%);width:max-content;max-width:92vw;background:#273447;color:white;border:1px solid #586b82;padding:10px 18px;border-radius:5px;z-index:10;box-shadow:0 6px 30px #0008}
body.full aside,body.full header,body.full footer,body.full .mini,body.full #rail,body.full #legend{display:none}
body.full{grid-template-rows:100dvh}
@media(max-width:1100px){
 header{gap:8px;padding-inline:8px}.brand{font-size:16px}#volVal,.audioSep{display:none}
 aside{width:233px}.group{padding:8px}#rail{width:98px}
 footer{gap:10px}#cursor{display:none}
}
@media(max-width:920px){
 .brand,.brandSep,#limits,footer .extra{display:none}
 .level{width:155px}
 #rail{width:91px;padding-inline:2px}
 .tools .tab{padding:0 7px}
 #span{font-size:11px;margin-left:0}
}
@media(max-width:790px){
 aside{position:absolute;inset:0 auto 0 0;z-index:6;width:260px;box-shadow:5px 0 16px #0007}
 #shade{position:absolute;inset:0;background:#0006;z-index:5}
 body{grid-template-rows:58px minmax(0,1fr) 28px;min-height:400px}
 #dial{padding:0}
 #digits{font-size:30px}
 .volume,#unit,.level .ticks,.level .meterTop span,#pcm{display:none}
 .level{width:115px}
 .tools{height:37px}
}
@media(min-width:791px){#shade,#mobileVolume{display:none}}
@media(max-width:555px){
 body{grid-template-rows:54px minmax(0,1fr) 27px}
 #digits{font-size:clamp(21px,6vw,29px)}
 .level,.tools .sep,#std,footer time,#legend{display:none}
 header{padding:0 5px;gap:5px;justify-content:space-between}
 .tools{padding:0 5px;gap:3px}
 .tools .icon{width:27px}
 #audioBtn{height:32px;width:32px}
 #dial{margin:auto;gap:2px}
 #display{flex-direction:column}
 #rail{height:52px;width:100%;padding:4px 9px;gap:14px}
 #rail label{display:grid;grid-template-columns:1fr auto;gap:0 4px}
 #rail input.vertical{grid-column:1/3;writing-mode:horizontal-tb;direction:ltr;appearance:auto;min-height:0;width:100%;height:20px}
 .plot.mini{height:105px}
 .plotLabel{font-size:10px}
 footer{font-size:10px;gap:6px;padding:0 7px}
 #status{font-size:11px}
}
@media(max-width:358px){#dial:has(#freqInput:not([hidden])) #save{display:none}}
@media(max-width:385px){#span{display:none}#freqInput{font-size:19px}}
@media(max-height:540px){.plot.mini{height:70px}.plot.mini .plotLabel{display:none}}

#fps{font:11px var(--mono);color:#81ccb6;white-space:nowrap}
#span{color:#aecbea}
.tools .tab{padding:0 8px}
#rail output{font-size:10px}
@media(max-width:790px){#cursor,#limits{display:none}}
@media(max-width:555px){.tools .tab{padding:0 5px}#span{display:none}.tools{gap:2px}#fps{font-size:10px}}
@media(max-width:360px){#fps{display:none}}

.pass .grip{position:absolute;top:22%;width:5px;height:26px;border-radius:3px;background:#bddcff;border:1px solid #385773;opacity:.82;transform:translate(-50%,-50%)}
.grip.left{left:0}.grip.right{left:100%}
.pass[data-edge]{background:#8ccaff30}
.pass[data-edge=left]{border-left-color:#62ceff}
.pass[data-edge=right]{border-right-color:#62ceff}
.pass[data-edge=left] .left,.pass[data-edge=right] .right{background:#62ceff;opacity:1;box-shadow:0 0 6px #48beff}
.bwHint{position:absolute;top:14%;transform:translateX(-50%);z-index:4;pointer-events:none;background:#102435;color:#cdecff;border:1px solid #4f9fd9;font:12px var(--mono);padding:5px 8px;border-radius:4px;white-space:nowrap}
#ftPanel{--dx:#80c9ff;display:flex;flex-direction:column;flex:0 0 var(--ftHeight,43%);min-height:0;background:#101721;border-top:1px solid #455769;container-type:inline-size;font-size:12px}
#scope.dxMax #display,#scope.dxMax .tools{display:none}
#scope.dxMax #ftPanel{flex:1}
#ftHandle{height:6px;flex:none;cursor:ns-resize;touch-action:none;background:#202b38}
#ftHandle:before{content:'';display:block;width:48px;height:2px;background:#687b90;margin:2px auto}
.dxHead,.dxTools,.dxFoot,.dxTabs{display:flex;align-items:center;gap:6px}
.dxHead,.dxTools{padding:3px 10px 6px;background:#202b38;flex-wrap:wrap}
.dxHead b{color:var(--dx);font:700 15px var(--mono);letter-spacing:1px}
.dxTools{padding:5px 10px;background:#151e29;border-bottom:1px solid #2a394a}
#ftPanel button,#ftPanel select,#ftPanel input{height:26px;padding:0 8px;font-size:12px;border-radius:4px;border:1px solid #37485c;background:#222f3e}
#ftPanel button:hover{background:#304864}
#ftPanel button[aria-pressed=true],#ftPanel #ftTune{background:#1d5a91;color:white;border-color:#3986c9}
#ftPanel button:disabled{opacity:.45}
#ftPanel #ftClose{font-size:18px;background:none;border:none}
#ftPanel #ftSearch,#ftPanel #ftHome{background:#0b121c;width:150px}
#ftPanel #ftHome{width:84px;text-transform:uppercase}
#ftHome[aria-invalid=true]{outline:1px solid salmon}
.dxTabs{gap:2px;margin-left:7px}
#ftClock{font:12px var(--mono);color:#a2d6ff}
#ftBar{height:2px;flex:none;background:#293344}#ftBar i{display:block;height:2px;background:#42c6f4}
.dxContent{display:flex;min-height:0;flex:1}
#ftList,#mapFT{overflow:auto;flex:1;min-width:0;scrollbar-width:thin;scrollbar-color:#3e5369 transparent}
#ftList table{border-collapse:separate;border-spacing:0;width:100%;font:12px var(--mono);white-space:nowrap;text-align:left;user-select:text}
#ftList th,#ftList td{padding:5px 7px;border-bottom:1px solid #202d3d}
#ftList th{font:11px sans-serif;color:#9fb3ca;background:#192534;position:sticky;top:0}
#ftList tr{color:#b6c9dc;cursor:pointer}
#ftList td:nth-child(6){color:#f2f6ff;font-weight:600}
#ftList tr.cq{background:#112d28}#ftList tr.cq td:nth-child(6){color:#81efbc}
#ftList tr:hover,#ftList tr.picked{background:#203d5b}#ftList tr.picked td:first-child{box-shadow:inset 3px 0 #56b7ff}
#ftList .starred{color:#ffd173}
#dxInfo{position:static;flex:0 0 208px;padding:10px;overflow:auto;background:#15202d;border-left:1px solid #304156;font-size:12px;color:#afc4d7;line-height:1.8}
#dxInfo strong{color:#f2f7ff;font:700 17px var(--mono)}
#dxInfo button{margin:4px 5px 0 0}
#ftPanel .dxFoot{padding:5px 10px;justify-content:space-between;color:#a2b5cb;background:#192431;font-size:11px}
#ftStats{color:#7bc5f8;white-space:nowrap}
.dxEmpty{padding:14px;color:#99b2c8;text-align:center}
#mapFT{position:relative;background:#0b1725}
#world{display:block;width:100%;height:100%;min-height:155px}
#routes circle{cursor:pointer;stroke:#091828;stroke-width:2}
#mapNote{position:absolute;bottom:4px;left:5px;font-size:10px;color:#b1c7dc;background:#0c1724ce;padding:3px;pointer-events:none}
#ftMark{position:absolute;inset-block:0;pointer-events:none;z-index:1;border:1px solid #ffbf50;background:#ffc24721;min-width:2px}
#ftMark span{position:absolute;top:34px;background:#ffd586;color:#10202a;padding:3px 6px;border-radius:3px;font:600 11px var(--mono);white-space:nowrap}
@container(max-width:1080px){#ftList :is(th,td):nth-child(10){display:none}#dxInfo{flex-basis:176px}}
@container(max-width:895px){#ftList :is(th,td):nth-child(9),#ftList :is(th,td):nth-child(8){display:none}#dxInfo{flex-basis:153px}#ftPanel #ftSearch{width:117px}}
@container(max-width:750px){.dxContent{flex-direction:column}#dxInfo{flex:0 0 auto;max-height:64px;width:100%;padding:4px 7px;line-height:1.4}#dxInfo strong{font-size:13px}#dxInfo div{display:inline;margin-right:6px}#dxInfo button{height:23px;margin:0 3px}#ftPanel .dxHead,#ftPanel .dxTools{gap:3px;padding:3px 5px}#ftPanel button,#ftPanel select,#ftPanel input{font-size:11px;padding:0 5px}#ftStats,.dxHead b,#ftClock{display:none}.dxTabs{margin:0}#ftPanel #ftSearch{width:110px}#ftPanel #ftBand{max-width:96px}#ftPanel #ftHome{width:68px}}
@container(max-width:530px){#ftList :is(th,td):nth-child(2),#ftList :is(th,td):nth-child(4),#ftList :is(th,td):nth-child(7){display:none}#ftList table{font-size:11px}#ftList th,#ftList td{padding:5px 4px}.dxTools .grow,.dxHead .grow{display:none}#ftPanel #ftBand{width:82px}#ftPanel .dxHead{justify-content:space-between}}
@media(max-width:790px){#ftPanel{flex-basis:var(--ftHeight,52%)}}
@media(max-height:580px){#ftPanel{flex-basis:var(--ftHeight,62%)}}
</style>
</head>
<body>
<header>
  <button class="icon" id="menu" title="接收面板" aria-controls="side"><svg data-icon="menu"></svg></button>
  <div class="row brand"><svg viewBox="0 0 36 36" aria-hidden="true"><path d="M3 16v4m5-10v16m5-21v26m5-18v10m5-15v20m5-16v12m5-8v4"/></svg>WebSDR</div>
  <i class="sep brandSep"></i>
  <button id="audioBtn" aria-pressed="false" title="开启或停止音频"><svg data-icon="play"></svg><span>开启音频</span></button>
  <div class="row volume">
    <button id="mute" class="icon" title="静音"><svg data-icon="volume"></svg></button>
    <input id="vol" type="range" aria-label="音量" min="0" max="200" value="100"><output for="vol" id="volVal"></output>
  </div>
  <i class="sep audioSep"></i>
  <div id="dial" class="row">
    <div id="digits" role="group" aria-label="逐位调谐"></div>
    <input id="freqInput" hidden inputmode="decimal" aria-label="接收频率" autocomplete="off" title="输入 MHz 或 Hz 后回车">
    <span id="unit">Hz</span>
    <button id="edit" class="icon" title="输入频率"><svg data-icon="edit"></svg></button>
    <button id="save" class="icon" title="收藏当前频率"><svg data-icon="star"></svg></button>
  </div>
  <div class="level">
    <div class="meterTop" title="按 DDC 增益折算的带内总功率，含噪声"><span>折算电平</span><output id="sTxt">— dBFS</output></div>
    <div class="meter"><div id="sbar"></div></div>
    <div class="ticks"><span>−150</span><span>−120</span><span>−90</span><span>−60</span><span>−30</span></div>
  </div>
</header>
<main>
  <aside id="side">
    <details open>
      <summary><svg data-icon="antenna"></svg>接收机<svg data-icon="down"></svg></summary>
      <div class="group">
        <div class="row source"><span>EBAZ4205</span><span class="type">AD9226 · 12 bit</span></div>
        <div id="modeBar" role="group" aria-label="解调模式">
          <button>AM</button><button>USB</button><button>LSB</button><button>CW</button><button>NFM</button>
        </div>
        <div class="steps"><label for="step">调谐步进</label>
          <button id="down" title="降低频率"><svg data-icon="minus"></svg></button>
          <select id="step" aria-label="调谐步进">
            <option value="1">1 Hz</option><option value="10">10 Hz</option><option value="100">100 Hz</option>
            <option value="500">500 Hz</option><option value="1000" selected>1 kHz</option><option value="5000">5 kHz</option><option value="10000">10 kHz</option>
          </select>
          <button id="up" title="提高频率"><svg data-icon="plus"></svg></button>
        </div>
        <label class="control">带宽<input id="bw" type="range" min="200" max="6800" step="100" value="4500"><output for="bw"></output></label>
        <div class="quality" title="按实际 DDC 增益折算，噪声基于邻频估算。换档时暂不显示。">
          <div>估计 SNR<output id="snrRead">—</output></div>
          <div>带内噪声<output id="noiseRead">—</output></div>
        </div>
        <div class="meterTop"><span id="meterNote">等待测量</span><span id="gainNow"></span></div>
        <label class="row">音频降噪 NR<select id="nr"><option value="0">关闭</option><option value="1">轻度</option><option value="2">强</option></select></label>
        <label class="row"><input type="checkbox" id="anf">自动陷波 ANF <span id="notchRead"></span></label>
        <div class="listenHint">仅处理收听音频，FT8 保留原始输入</div>
        <label class="control">频谱增益<input id="ddcGain" type="range" min="0" max="10" value="6"><output for="ddcGain"></output></label>
        <label class="control">静噪<input id="squelch" type="range" min="-120" max="0" value="-120"><output for="squelch"></output></label>
        <div style="display:flex;align-items:center;gap:5px;margin:5px 0;font-size:12px">
          <label for="ppm" style="flex:1">时钟 ppm</label>
          <input type="number" id="ppm" min="-100" max="100" step="0.01" title="实际采样时钟偏差，输入 0 关闭校准" style="width:75px;padding:4px;color:inherit;background:#141b25;border:1px solid #45566a;border-radius:4px">
          <button id="ppmApply" style="padding:4px">应用</button>
          <button id="ppmZero" style="padding:4px">归零</button>
        </div>
        <details class="gainMore">
          <summary>DDC 增益设置<svg data-icon="down"></svg></summary>
          <label class="row"><input type="checkbox" id="auto_gain" checked>自动 DDC 增益</label>
          <label class="control"><span id="gainLabel">增益上限</span><input id="gain" type="range" min="1" max="12" value="12"><output for="gain"></output></label>
          <label class="row">增益余量<select id="deep"><option value="0">3 dB</option><option value="1">9 dB</option></select></label>
        </details>
        <label><input type="checkbox" id="nb"> 脉冲消隐 NB <span id="nbNote"></span></label>
        <label class="row">消隐灵敏度<select id="nb_sens"><option value="3">低 · 12×</option><option value="0">标准 · 8×</option><option value="1">高 · 6×</option><option value="2">最高 · 4×</option></select></label>
        <label class="row">插值宽度<select id="nb_wide"><option value="0">7 点</option><option value="1">15 点</option></select></label>
        <label><input type="checkbox" id="testTone"> 1 MHz 内部自测（替代天线）</label>
        <label><input type="checkbox" id="dcBypass"> 旁路直流消除</label>
        <label class="control" id="mobileVolume">音量<input id="mobileVol" type="range" min="0" max="200" value="100"><output for="mobileVol"></output></label>
      </div>
    </details>
    <details open>
      <summary><svg data-icon="spectrum"></svg>FFT 显示<svg data-icon="down"></svg></summary>
      <div class="group">
        <div class="row checks">
          <label class="row"><input type="checkbox" id="auto" checked>自动电平</label>
          <label class="row"><input type="checkbox" id="peak">峰值保持</label>
        </div>
        <label class="control">频谱平滑<input id="smooth" type="range" min="0" max="90" step="5" value="60"><output for="smooth"></output></label>
        <label class="control">频谱范围<input id="range" type="range" min="20" max="160" step="5" value="50"><output for="range"></output></label>
        <label class="control">电平下限<input id="floor" type="range" min="-160" max="-20" value="-130"><output for="floor"></output></label>
        <button id="reset">恢复自动显示</button>
      </div>
    </details>
    <details id="healthPanel">
      <summary><svg data-icon="chip"></svg>WebSDR V4.5 · <span id="healthStatus">等待读数</span><svg data-icon="down"></svg></summary>
      <div class="group" id="healthRows" style="font-variant-numeric:tabular-nums;font-size:12px"></div>
    </details>
    <div class="tabs"><button id="presetTab" aria-pressed="true"><svg data-icon="list"></svg>频率预设</button>
      <button id="favTab" aria-pressed="false"><svg data-icon="star"></svg>我的收藏</button>
    </div>
    <div id="stations"></div>
  </aside>
  <div id="shade" hidden></div>
  <section id="scope">
    <div class="tools">
      <button class="tab" id="wideTab" title="显示整个接收范围">全景</button>
      <button class="tab" id="homeRx" title="回到收听频率，保持缩放">居中</button>
      <button class="tab" id="mw" title="浏览中波频段">中波</button>
      <button class="tab" id="ftOpen" aria-pressed="false" title="显示 FT8 解码面板">FT8</button>
      <span id="fps"></span>
      <span id="span"></span><div class="grow"></div><span id="cursor"></span><span id="limits"></span><i class="sep"></i>
      <button class="icon" id="minus" title="缩小频谱"><svg data-icon="minus"></svg></button>
      <button class="icon" id="plus" title="放大频谱"><svg data-icon="plus"></svg></button>
      <i class="sep"></i>
      <button class="icon" id="freeze" title="暂停画面" aria-pressed="false"><svg data-icon="pause"></svg></button>
      <button class="icon" id="full" title="展开频谱"><svg data-icon="expand"></svg></button>
    </div>
    <div id="display">
      <div id="plots"></div>
      <div id="legend"></div>
      <div id="rail">
        <label>缩放<input class="vertical" id="zoom" type="range" min="0" max="15" step="0.001" value="0"><output for="zoom"></output></label>
        <label>对比<input class="vertical" id="contrast" type="range" min="50" max="200" value="100"><output for="contrast"></output></label>
        <label>亮度<input class="vertical" id="brightness" type="range" min="-50" max="50" value="0"><output for="brightness"></output></label>
      </div>
    </div>
<section id="ftPanel" hidden aria-label="FT8 接收日志">
  <div id="ftHandle" title="上下拖动调整高度，双击恢复"></div>
  <div class="dxHead">
    <b>FT8</b><select id="ftBand" aria-label="接收频段"></select>
    <select id="ftDepth" aria-label="FT8 解码深度" title="共享设置，下一次提交的时隙生效"><option value="1">弱信号</option><option value="0">标准</option></select>
    <button id="ftTune" title="切换共享接收机到所选频率 USB 3.3 kHz">接收 USB</button>
    <div class="dxTabs"><button data-tab="live">实时</button><button data-tab="log">日志</button><button data-tab="map">地图</button></div>
    <div class="grow"></div><span id="ftClock"></span>
    <button id="ftSize" title="展开解码面板">展开</button><button id="ftClose" title="关闭面板">×</button>
  </div>
  <div id="ftBar"><i></i></div>
  <div class="dxTools">
    <input id="ftSearch" type="search" placeholder="呼号 / 网格 / 地区" aria-label="搜索报文">
    <button id="onlyCQ" aria-pressed="false">仅 CQ</button><button id="unique" aria-pressed="false">去重</button>
    <button id="onlyFav" aria-pressed="false" title="只看关注的发射台">★ 关注</button>
    <select id="sortFT" aria-label="排序"><option value="recent">最新优先</option><option value="snr">强度优先</option><option value="km">距离最远</option><option value="hz">音频升序</option></select>
    <div class="grow"></div><input id="ftHome" maxlength="6" placeholder="本站网格" title="输入 4 或 6 位 Maidenhead 网格，回车保存" aria-label="本站网格">
    <button id="ftCopy">复制</button><button id="csvFT">CSV</button><button id="ftClear" title="隐藏当前实时记录，保留日志">清屏</button>
  </div>
  <div class="dxContent">
    <div id="ftList"></div>
    <div id="mapFT" hidden><svg id="world" viewBox="0 0 1440 720" aria-label="按发射台网格定位的世界地图"><path id="coast" fill="#334b63" fill-rule="evenodd"/><g id="routes"></g></svg><div id="mapNote"></div></div>
    <aside id="dxInfo"></aside>
  </div>
  <div class="dxFoot"><span id="ftState" role="status"></span><span id="ftStats"></span></div>
</section>
  </section>
</main>
<template id="plotTemplate">
  <div class="plot">
    <canvas class="spec"></canvas><div class="axis"></div><canvas class="wf"></canvas>
    <div class="pass" hidden><i class="grip left"></i><i class="grip right"></i></div><div class="bwHint" hidden></div><div class="marker"></div><div class="guide" hidden><span></span></div>
    <div class="plotLabel"></div><div class="empty">等待频谱数据</div>
  </div>
</template>
<footer>
  <span id="status" class="warn" role="status">连接中</span>
  <span id="adc">ADC —</span><span id="iq">IQ —</span><span id="pcm">PCM —</span>
  <span id="std" class="extra">σ —</span><strong id="alert" role="status"></strong>
  <div class="grow"></div><span class="extra">拖通带边缘调带宽 · 点击选台 · 滚轮缩放 · 拖动平移</span><time id="utc"></time>
</footer>
<div id="toast" role="status" hidden></div>
<script>
'use strict';
const $ = id => document.getElementById(id);
const clamp = (n,a,b) => Math.min(b,Math.max(a,n));
const icons = {
  menu:'M3 5h18M3 12h18M3 19h18',
  edit:'M4 16L16 4l4 4L8 20l-5 1zM14 6l4 4',
  check:'M4 12l5 5L20 6',
  volume:'M3 9h4l5-4v14l-5-4H3z M16 8a6 6 0 0 1 0 8 M19 5a10 10 0 0 1 0 14',
  muted:'M3 9h4l5-4v14l-5-4H3z M16 10l5 5m0-5-5 5',
  play:'M6 4l13 8-13 8z',pause:'M8 5v14m8-14v14',
  sliders:'M3 7h4m4 0h10M3 17h10m4 0h4M7 4h4v6H7zM13 14h4v6h-4z',
  antenna:'M12 11v10m-4 0h8M8 6a5 5 0 0 0 0 7m8-7a5 5 0 0 1 0 7M5 3a9 9 0 0 0 0 13M19 3a9 9 0 0 1 0 13M11 10a1 1 0 1 0 2 0 1 1 0 1 0-2 0',
  spectrum:'M2 17h2l2-8 3 10 4-16 3 12 3-7 2 9h1',
  zoom:'M2 11v2m4-6v10m4-14v18m4-15v12m4-9v6m4-4v2',
  cursor:'M12 2v5m0 10v5M2 12h5m10 0h5M4 12a8 8 0 1 0 16 0 8 8 0 1 0-16 0',
  expand:'M4 9V4h5m6 0h5v5m0 6v5h-5M4 15v5h5',
  shrink:'M4 9h5V4m6 0v5h5m0 6h-5v5M4 15h5v5',
  star:'M12 3l2.9 5.9 6.5.9-4.7 4.6 1.1 6.5-5.8-3.1-5.8 3.1 1.1-6.5-4.7-4.6 6.5-.9z',
  plus:'M5 12h14M12 5v14',minus:'M5 12h14',down:'M6 9l6 6 6-6',close:'M6 6l12 12M6 18L18 6',
  list:'M4 6h1m4 0h11M4 12h1m4 0h11M4 18h1m4 0h11',
  chip:'M5 5h14v14H5zM9 9h6v6H9zM9 2v3m6-3v3M9 19v3m6-3v3M2 9h3m-3 6h3m14-6h3m-3 6h3'
};
function icon(svg,name) {
  svg.setAttribute('viewBox','0 0 24 24');
  svg.setAttribute('aria-hidden','true');
  svg.innerHTML='<path d="'+icons[name]+'"/>';
}
function tool(button,name,title) {
  icon(button.querySelector('svg'),name);
  button.title=title;
  button.setAttribute('aria-label',title);
}
const pressed=(el,on)=>el.setAttribute('aria-pressed',String(on));
let toastTimer;
function notify(msg) {
  clearTimeout(toastTimer);
  $('toast').textContent=msg;
  $('toast').hidden=false;
  toastTimer=setTimeout(()=>$('toast').hidden=true,2600);
}
function loadSetting(key,fallback) {
  try {return JSON.parse(localStorage.getItem('sdr.'+key)) ?? fallback} catch {return fallback}
}
function saveSetting(key,value) {
  try {localStorage.setItem('sdr.'+key,JSON.stringify(value))} catch {notify('此浏览器无法保存设置')}
}
const request=(path,options)=>fetch(path,options);
const liveLabel='已连接';
async function getJSON(path) {
  const abort=new AbortController();
  const timer=setTimeout(()=>abort.abort(),3500);
  try {
    const res=await request(path,{signal:abort.signal,cache:'no-store'});
    if(!res.ok) throw Error(res.status);
    return await res.json();
  } finally {clearTimeout(timer)}
}
let fs=64000000,iqRate=62500,audioRate=15625;
let receiver={freq:7200000,mode:'AM',bw:4500,gain:12,auto_gain:1,nr:0,anf:0,squelch:-120};
const defaults={AM:4500,USB:2800,LSB:2800,CW:500,NFM:5500};
const mhz=hz=>(hz/1e6).toFixed(6);
const presets=[
  ['BPM 授时',5000000,'AM'],['49m 广播',5950000,'AM'],['40m 业余',7050000,'LSB',2700],
  ['40m FT8',7074000,'USB'],['41m 广播',7200000,'AM'],['31m 广播',9500000,'AM'],
  ['BPM 授时',10000000,'AM'],['25m 广播',11800000,'AM'],['20m FT8',14074000,'USB'],
  ['20m 业余',14270000,'USB',2700],['19m 广播',15200000,'AM'],['15m FT8',21074000,'USB'],['CB',27185000,'AM']
].map(([name,freq,mode,bw])=>({name,freq,mode,bw:bw||defaults[mode]}));
let favorites=loadSetting('favorites',[]),showFavorites=false;
const match=s=>s.freq===receiver.freq && s.mode===receiver.mode;
function markStations() {
  const saved=favorites.some(match);
  pressed($('save'),saved);
  $('save').title=saved?'取消收藏':'收藏当前频率';
  $('save').setAttribute('aria-label',$('save').title);
  const list=showFavorites?favorites:presets;
  $('stations').querySelectorAll('button').forEach((button,i)=>button.setAttribute('aria-current',String(match(list[i]))));
}
function renderStations(fav) {
  showFavorites=fav;
  pressed($('presetTab'),!fav); pressed($('favTab'),fav);
  const el=$('stations');
  el.replaceChildren();
  for(const {name,freq,mode,bw} of fav?favorites:presets) {
    const button=document.createElement('button');
    button.className='station';
    const title=document.createElement('span'),value=document.createElement('b'),tag=document.createElement('small');
    title.textContent=name;
    value.textContent=(freq/1e6).toFixed(fav?6:3)+' MHz';
    tag.textContent=mode;
    button.append(title,value,tag);
    button.onclick=()=>{const ft=name.includes('FT8');tune({freq,mode,bw:ft?3300:bw});if(ft){$('ftBand').value=String(freq);openFT(true);view(Math.log2(fs/2/5000),freq+1500)}if(narrow.matches)side(false)};
    el.append(button);
  }
  if(!el.children.length) el.innerHTML='<p>点击接收频率旁的星标即可收藏</p>';
  el.scrollTop=0;
  markStations();
}
$('presetTab').onclick=()=>renderStations(false);
$('favTab').onclick=()=>renderStations(true);
$('save').onclick=()=>{
  const {freq,mode,bw}=receiver;
  if(favorites.some(match)) {
    favorites=favorites.filter(s=>!match(s));
    notify('已取消收藏');
  } else {
    favorites.unshift({name:presets.find(match)?.name||'自定义',freq,mode,bw});
    notify('已收藏 '+mhz(freq)+' MHz');
  }
  saveSetting('favorites',favorites);
  renderStations(showFavorites);
};
function rangeValue(id,val) {
  const el=$(id);
  if(val!==undefined) el.value=val;
  const n=Number(el.value);
  el.style.setProperty('--p',100*(n-el.min)/(el.max-el.min)+'%');
  document.querySelector('output[for="'+id+'"]').textContent=
    id==='zoom'?Number((2**n).toPrecision(3))+'×':id==='ddcGain'?n:['brightness','contrast','smooth'].includes(id)?n+'%':id==='bw'?(n/1000).toFixed(1)+' kHz':id==='gain'?n:
    id==='squelch' && n===-120?'关闭':id==='vol'||id==='mobileVol'?n+'%':n+' dB';
}
$('testTone').onchange=e=>tune({test:+e.target.checked});
$('dcBypass').onchange=e=>tune({bypass:+e.target.checked});
for(const id of ['nb','auto_gain','anf']) $(id).onchange=e=>tune({[id]:+e.target.checked});
for(const id of ['nb_sens','nb_wide','deep','nr']) $(id).onchange=e=>tune({[id]:+e.target.value});
function syncUI() {
  for(const id of ['nb_sens','nb_wide','deep','nr']) $(id).value=String(receiver[id]??0);
  $('anf').disabled=receiver.mode==='CW';
  $('deep').disabled=!receiver.auto_gain;
  $('nb_sens').disabled=$('nb_wide').disabled=!receiver.nb;
  for(const id of ['nb','auto_gain','anf']) $(id).checked=!!receiver[id];
  $('gainLabel').textContent=receiver.auto_gain?'增益上限':'DDC 增益';
  $('nbNote').textContent=receiver.nb&&(receiver.test||receiver.bypass)?'（暂时旁路）':'';
  $('testTone').checked=!!receiver.test;
  $('dcBypass').checked=!!receiver.bypass;
  refreshDigits();
  document.querySelectorAll('#modeBar button').forEach(b=>pressed(b,b.textContent===receiver.mode));
  $('bw').min=['USB','LSB'].includes(receiver.mode)?500:200;
  $('bw').max=Math.floor(iqRate*.11/100)*100;
  for(const id of ['bw','gain','squelch']) if(!$(id).matches(':active')) rangeValue(id,receiver[id]);
  markStations();
  for(const p of plots) p.mark();
}
// Serialize writes to the shared receiver. Merge rapid wheel and slider updates.
let pending={},writing=false,version=0,needState=true;
let lastPPM=null;
function applyPPM(v){
  if(!Number.isFinite(v)||Math.abs(v)>100){notify('时钟偏差范围为 ±100 ppm');return}
  $('ppm').blur();tune({ppm:Math.round(v*100)/100});
}
$('ppmApply').onclick=()=>applyPPM($('ppm').valueAsNumber);
$('ppmZero').onclick=()=>applyPPM(0);
$('ppm').onkeydown=e=>{if(e.key==='Enter')applyPPM(e.target.valueAsNumber)};
function readState(d) {
  if(lastPPM!==d.ppm || writing){
    if(document.activeElement!==$('ppm')) $('ppm').value=d.ppm.toFixed(2);
    if(lastPPM!==null && lastPPM!==d.ppm){sourceKey='';schedule();nextSync=0}
    lastPPM=d.ppm;
  }
  receiver={freq:Math.round(d.freq_hz),mode:d.mode,bw:d.bw,gain:d.ddc_gain,squelch:d.squelch,test:d.test,bypass:d.bypass,nb:d.nb,auto_gain:d.auto_gain,nb_sens:d.nb_sens,nb_wide:d.nb_wide,deep:d.deep,nr:d.nr,anf:d.anf};
}
async function flush() {
  if(writing) return;
  writing=true;
  try {
    while(Object.keys(pending).length) {
      const changes=pending;
      pending={};
      const result=await getJSON('/api/tune?'+new URLSearchParams(changes));
      readState(result);
      Object.assign(receiver,pending);
      syncUI();
    }
  } catch {
    pending={}; needState=true;
    notify('调谐未确认，正在重新同步');
  } finally {writing=false}
}
$('ftDepth').onchange=e=>tune({ft_deep:+e.target.value});
function tune(changes) {
  if(!online) {notify('接收机未连接');syncUI();return}
  if('freq' in changes) {
    const freq=clamp(Math.round(changes.freq),10000,Math.floor(fs*.499));
    if(freq!==Math.round(changes.freq)) notify('已到调谐边界 '+mhz(freq)+' MHz');
    changes.freq=freq;
  }
  if(changes.mode && !changes.bw) changes.bw=defaults[changes.mode];
  if(changes.bw) changes.bw=Math.min(changes.bw,Math.floor(iqRate*.11/100)*100);
  version++;
  Object.assign(receiver,changes);Object.assign(pending,changes);
  syncUI();
  flush();
}
const stepBy=amount=>tune({freq:receiver.freq+amount});
$('up').onclick=()=>stepBy(+$('step').value);
$('down').onclick=()=>stepBy(-$('step').value);
const narrow=matchMedia('(max-width:790px)');
function side(open) {
  $('side').hidden=!open;
  $('shade').hidden=!open;
  $('menu').setAttribute('aria-expanded',String(open));
}
side(!narrow.matches);
narrow.onchange=()=>side(!narrow.matches);
$('menu').onclick=()=>side($('side').hidden);
$('shade').onclick=()=>side(false);
const input=$('freqInput');
const positions=[];
for(let i=8;i>=0;i--) {
  if(i===5||i===2) {
    const dot=document.createElement('i');dot.textContent='.';
    $('digits').append(dot);
  }
  const digit=document.createElement('button'),delta=10**i;
  digit.title='上半部加、下半部减，滚轮调整 '+delta.toLocaleString()+' Hz';
  digit.onclick=e=>{
    const box=digit.getBoundingClientRect();
    stepBy(e.detail && e.clientY>box.top+box.height/2 ? -delta : delta);
  };
  digit.onkeydown=e=>{
    if(['ArrowUp','ArrowDown'].includes(e.key)) {
      e.preventDefault();stepBy(e.key==='ArrowUp'?delta:-delta);
    }
    if(e.key==='ArrowLeft') positions[Math.max(0,7-i)].focus();
    if(e.key==='ArrowRight') positions[Math.min(8,9-i)].focus();
  };
  wheel(digit,()=>delta);
  positions.push(digit);
  $('digits').append(digit);
}
function refreshDigits() {
  const value=String(receiver.freq).padStart(9,'0');
  positions.forEach((el,i)=>{
    el.textContent=value[i];
    el.classList.toggle('dim',i<value.search(/[1-9]/));
    el.setAttribute('aria-label',10**(8-i)+' Hz 位，当前 '+value[i]);
  });
  $('digits').setAttribute('aria-label',mhz(receiver.freq)+' MHz');
}
function editFreq(open) {
  $('digits').hidden=open;input.hidden=!open;
  $('unit').textContent=open?'MHz':'Hz';
  tool($('edit'),open?'check':'edit',open?'确认频率':'输入频率');
  if(open) {input.value=mhz(receiver.freq);input.focus();input.select()}
}
function commitFreq() {
  const n=Number(input.value.trim());
  if(!Number.isFinite(n)||n<=0) {notify('请输入有效频率');input.focus();return}
  editFreq(false);tune({freq:n>1000?n:n*1e6});
}
$('edit').onmousedown=e=>e.preventDefault();
$('edit').onclick=()=>input.hidden?editFreq(true):commitFreq();
document.addEventListener('pointerdown',e=>{
  if(!input.hidden&&!$('dial').contains(e.target)) editFreq(false);
});
input.onkeydown=e=>{
  if(e.key==='Escape') editFreq(false);
  if(e.key==='Enter') commitFreq();
};
document.addEventListener('keydown',e=>{
  if(e.key==='Escape') {
    if(document.body.classList.contains('full')) $('full').click();
    if(narrow.matches) side(false);
  }
  if(e.target.closest('input,select,button,summary')||e.metaKey||e.ctrlKey||e.altKey) return;
  if(e.key==='ArrowRight'||e.key==='ArrowLeft') stepBy((e.key==='ArrowRight'?1:-1)*$('step').value);
  if(/^[0-9]$/.test(e.key)) {e.preventDefault();editFreq(true);input.value=e.key}
});
function wheel(el,step) {
  let last=-Infinity;
  el.addEventListener('wheel',e=>{
    if(e.ctrlKey||!e.deltaY) return;
    e.preventDefault();
    if(performance.now()-last<55) return;
    last=performance.now();
    if(el===input) input.blur();
    stepBy(-Math.sign(e.deltaY)*step());
  },{passive:false});
}
wheel(input,()=>+$('step').value);
document.querySelectorAll('#modeBar button').forEach(b=>b.onclick=()=>tune({mode:b.textContent}));
for(const id of ['bw','gain','squelch']) {
  $(id).oninput=()=>rangeValue(id);
  $(id).onchange=()=>tune({[id]:+$(id).value});
  $(id).onblur=()=>rangeValue(id,receiver[id]);
}

// HTTP PCM playback remains available on a plain LAN origin.
let session=null,lastVolume=100;
function volume(n) {
  if(n) lastVolume=n;
  rangeValue('vol',n);rangeValue('mobileVol',n);
  if(session?.gain) session.gain.gain.value=n/100;
  tool($('mute'),n?'volume':'muted',n?'静音':'取消静音');
}
for(const id of ['vol','mobileVol']) $(id).oninput=()=>volume(+$(id).value);
$('mute').onclick=()=>volume(+$('vol').value?0:lastVolume);
function stopAudio() {
  const prev=session;
  session=null;
  prev?.abort.abort();
  if(prev?.ctx) prev.ctx.close().catch(()=>{});
  pressed($('audioBtn'),false);
  icon($('audioBtn').querySelector('svg'),'play');
  $('audioBtn').querySelector('span').textContent='开启音频';
}
async function startAudio() {
  const current={abort:new AbortController()};
  session=current;
  const btn=$('audioBtn');
  btn.querySelector('span').textContent='连接音频';
  try {
    const ctx=current.ctx=new (window.AudioContext||window.webkitAudioContext)();
    if(ctx.state==='suspended') await ctx.resume();
    if(session!==current) return;
    const gain=current.gain=ctx.createGain();
    gain.gain.value=+$('vol').value/100;
    gain.connect(ctx.destination);
    const deadline=setTimeout(()=>current.abort.abort(),6000);
    let res;
    try {res=await request('/api/audio',{signal:current.abort.signal})}
    finally {clearTimeout(deadline)}
    if(!res.ok) throw Error(res.status);
    const sr=+res.headers.get('X-Audio-Rate')||audioRate;
    const reader=res.body.getReader();
    let next=0,tail=null;
    while(session===current) {
      const {done,value}=await reader.read();
      if(done||session!==current) break;
      let bytes=value;
      if(tail!==null) {
        bytes=new Uint8Array(value.length+1);bytes[0]=tail;bytes.set(value,1);
      }
      tail=bytes.length%2?bytes[bytes.length-1]:null;
      const n=bytes.length>>1;
      if(!n) continue;
      if(!next) {
        pressed(btn,true);icon(btn.querySelector('svg'),'pause');
        btn.querySelector('span').textContent='停止音频';
      }
      const view=new DataView(bytes.buffer,bytes.byteOffset,n*2);
      const buffer=ctx.createBuffer(1,n,sr),ch=buffer.getChannelData(0);
      for(let i=0;i<n;i++) ch[i]=view.getInt16(i*2,true)/32768;
      if(next<ctx.currentTime+.02||next>ctx.currentTime+.45) next=ctx.currentTime+.08;
      const src=ctx.createBufferSource();
      src.buffer=buffer;src.connect(gain);src.start(next);next+=buffer.duration;
    }
  } catch(e) {
    if(session===current) console.warn('Audio:',e);
  } finally {
    if(session===current) {stopAudio();notify('音频流已断开，请重新开启')}
  }
}
$('audioBtn').onclick=()=>session?stopAudio():startAudio();
window.addEventListener('pagehide',stopAudio);

function passband({mode,bw}) {
  if(mode==='USB') return [200,Math.max(bw,500)];
  if(mode==='LSB') return [-Math.max(bw,500),-200];
  if(mode==='CW') return [700-bw/2,700+bw/2];
  return [-bw,bw];
}
// The wideband peak bins and the narrow FFT have different noise floors.
const palette=['#000010','#000442','#031374','#083baf','#007dd6','#16bfef','#59ffe4','#fffd84','#ff9f26','#fa3c1b','#fff4ee'];
$('legend').style.background='linear-gradient(to top,'+palette.join(',')+')';
const rgb=palette.map(s=>s.slice(1).match(/../g).map(h=>parseInt(h,16)));
const lut=Array.from({length:256},(_,i)=>{
  const x=i*(rgb.length-1)/255,j=Math.min(rgb.length-2,Math.floor(x));
  return rgb[j].map((a,k)=>Math.round(a+(rgb[j+1][k]-a)*(x-j)));
});
let active,paused=false;
const value=id=>+$(id).value;
const formatHz=n=>Math.abs(n)>=1e6?Number((n/1e6).toFixed(6))+' MHz':Number((n/1e3).toFixed(3))+' kHz';
let sourceKey='',gainDB=6,target={kind:'rf'},settle,raf=0;
function schedule(){
  clearTimeout(settle);
  settle=setTimeout(configure,95);
}
function view(z,center) {
  const p=active;
  p.zoom=clamp(z,0,15);
  const width=fs/2/2**p.zoom;
  p.center=clamp(center,width/2,fs/2-width/2);
  if(!raf)raf=requestAnimationFrame(()=>{
    raf=0;
    const from=p.left, old=p.span;
    p.layout();
    rangeValue('zoom',p.zoom);
    p.draw();
    if(old!==p.span||from!==p.left){
      const c=p.water,w=p.wf.width,h=p.wf.height;
      c.globalCompositeOperation='copy';
      c.imageSmoothingEnabled=false;
      c.drawImage(p.wf,(from-p.left)/p.span*w,0,old/p.span*w,h);
      c.globalCompositeOperation='source-over';
      p.guide.hidden=true;
    }
    schedule();
  });
}
function scaleAt(z,x,anchor=active.left+x*active.span){
  z=clamp(z,0,15);
  view(z,anchor+(.5-x)*fs/2/2**z);
}
function gestures(el,pos){
  const held=new Map();
  let startX,startHz,startZ,startWidth,dist,drag,resize=null;
  const hint=el.parentNode.querySelector('.bwHint');
  function edgeAt(e){
    if(!online||!active.span)return null;
    const width=el.clientWidth,band=active.edges;
    const pixels=(band[1]-band[0])*width/active.span;
    if(pixels<8)return null;
    const radius=Math.min(pixels*.45,e.pointerType==='touch'?18:8);
    const offset=active.left+pos(e)*active.span-receiver.freq;
    const side=Math.abs(offset-band[0])<Math.abs(offset-band[1])?0:1;
    if((receiver.mode==='USB'&&!side)||(receiver.mode==='LSB'&&side))return null;
    return Math.abs(offset-band[side])*width/active.span<=radius?side:null;
  }
  function highlight(side){
    if(side===null){
      delete active.pass.dataset.edge;el.style.cursor='';hint.hidden=true;return;
    }
    el.style.cursor='ew-resize';
    active.pass.dataset.edge=side?'right':'left';
    active.guide.hidden=true;
    const x=(receiver.freq+active.edges[side]-active.left)/active.span*el.clientWidth;
    const symmetric=['AM','NFM'].includes(receiver.mode);
    hint.textContent='带宽 '+(symmetric?'±':'')+(receiver.bw/1000).toFixed(1)+' kHz';
    hint.style.left=clamp(x,75,el.clientWidth-75)+'px';hint.hidden=false;
  }
  const leave=el.onpointerleave;
  el.onpointerleave=e=>{if(!resize){leave(e);highlight(null)}};
  function adjust(e,final){
    const r=resize;
    if(!r||e.pointerId!==r.id||receiver.mode!==r.mode||receiver.freq!==r.freq)return;
    const delta=(e.clientX-r.x)*r.hz*(r.side?1:-1)*(r.mode==='CW'?2:1);
    const bw=clamp(Math.round((r.bw+delta)/100)*100,valueMin(),+$('bw').max);
    if(bw!==receiver.bw){
      receiver.bw=bw;rangeValue('bw',bw);active.mark();
    }
    if(bw!==r.sent && (final||performance.now()-r.last>=65)){
      r.sent=bw;r.last=performance.now();tune({bw});
    }
    highlight(r.side);
  }
  function valueMin(){return +$('bw').min}

  el.addEventListener('wheel',e=>{
    e.preventDefault();
    if(resize)return;
    if(e.shiftKey){stepBy(-Math.sign(e.deltaY||e.deltaX)*value('step'));return}
    const dy=e.deltaY*(e.deltaMode===1?16:1);
    if(Math.abs(e.deltaX)>Math.abs(dy)){view(active.zoom,active.center+active.span*e.deltaX/el.clientWidth);return}
    const x=pos(e);
    scaleAt(active.zoom-clamp(dy*(e.ctrlKey?.024:.0045),-1,1),x,active.center+(x-.5)*fs/2/2**active.zoom);
  },{passive:false});
  el.onpointerdown=e=>{
    if(e.button!==0)return;
    el.setPointerCapture(e.pointerId);
    const side=edgeAt(e);
    if(held.size===0 && side!==null){
      resize={id:e.pointerId,x:e.clientX,hz:active.span/el.clientWidth,side,mode:receiver.mode,
              freq:receiver.freq,bw:receiver.bw,sent:receiver.bw,last:-Infinity};
      highlight(side);
    }else if(resize){resize=null;highlight(null)}
    held.set(e.pointerId,pos(e));
    startZ=active.zoom;startWidth=active.span;
    const a=[...held.values()];
    drag=a.length>1;
    startX=drag?(a[0]+a[1])/2:a[0];
    startHz=active.left+startX*startWidth;
    dist=Math.max(.001,Math.abs(a[0]-a[1]));
  };
  const hover=el.onpointermove;
  el.onpointermove=e=>{
    if(resize){adjust(e,false);return}
    if(!held.has(e.pointerId)){
      if(e.pointerType!=='touch'){
        const side=edgeAt(e);highlight(side);if(side===null)hover(e);
      }
      return;
    }
    held.set(e.pointerId,pos(e));
    const a=[...held.values()];
    if(a.length>1)scaleAt(startZ+Math.log2(Math.max(.001,Math.abs(a[1]-a[0]))/dist),(a[0]+a[1])/2,startHz);
    else if(drag||Math.abs(pos(e)-startX)*el.clientWidth>3){
      drag=true; view(startZ,startHz+(.5-pos(e))*startWidth);
    }
  };
  el.onpointercancel=el.onlostpointercapture=e=>{
    held.delete(e.pointerId);
    if(resize&&resize.id===e.pointerId){resize=null;highlight(null);needState=true}
  };
  el.onpointerup=e=>{
    if(!held.delete(e.pointerId))return;
    if(resize){adjust(e,true);resize=null;highlight(null);return}
    if(!drag){
      const hz=active.left+pos(e)*active.span;
      if(e.shiftKey)view(active.zoom,hz);
      else{
        if(paused)$('freeze').click();
        const step=Math.min(value('step'),10**Math.floor(Math.log10(Math.max(1,active.span/250))));
        tune({freq:Math.round(hz/step)*step});
      }
    }
    if(held.size){
      startX=[...held.values()][0];startZ=active.zoom;startWidth=fs/2/2**startZ;
      startHz=active.center+(startX-.5)*startWidth;drag=true;
    }
  };
}
function configure(){

  const p=active,w=p.span,c=p.center;
  if(w>fs/32+.01){target={kind:'rf'};sourceKey='rf';return}
  if(w<=iqRate*.48 && Math.abs(c-receiver.freq)+w/2<iqRate*.32){
    target={kind:'iq'};sourceKey='iq';return;
  }
  const exponent=clamp(Math.floor(Math.log2(fs/(4*w))+1e-8),3,7);
  const width=fs/(4*2**exponent);
  const center=Math.round(clamp(c,width/2,fs/2-width/2));
  if(target.kind==='ddc' && sourceKey && target.exp===exponent && target.gain===gainDB &&
     Math.abs(c-target.center)+w/2<=width/2+.5)return;
  sourceKey='ddc'+center+'/'+exponent+'/'+gainDB;
  target={kind:'ddc',center,exp:exponent,gain:gainDB};
}
// The wire format is quarter-dB. Average powers, never log levels.
const powerLUT=Float64Array.from({length:1025},(_,i)=>10**((i-896)/40));
const linear=db=>powerLUT[clamp(Math.round(db*4)+896,0,1024)];
const decibel=p=>10*Math.log10(Math.max(1e-22,p));
function columns(bins,first,count,width,hold=false){
  const out=new Float32Array(width),step=count/width;
  const peaks=new Float32Array(width);
  const last=bins.length-1;
  for(let x=0;x<width;x++){
    const a=first+x*step,b=a+step;
    if(step<=1){
      const mid=clamp((a+b)*.5,0,last),i=Math.floor(mid);
      out[x]=bins[i]+(mid-i)*(bins[Math.min(i+1,last)]-bins[i]);
      continue;
    }
    // Integrate each FFT bin's overlap with this screen column.
    const left=clamp(a+.5,0,last+.9999),right=clamp(b+.5,0,last+1);
    let sum=0,peak=-220;
    for(let i=Math.floor(left);i<right;i++){
      const f=Math.min(i+1,right)-Math.max(i,left);
      sum+=f*linear(bins[i]);
      if(i>=a&&i<b)peak=Math.max(peak,bins[i]);
    }
    out[x]=right>left?decibel(sum/(right-left)):bins[clamp(Math.round(a),0,last)];
    peaks[x]=peak;
  }
  if(step>1){
    const means=out.slice();
    for(let x=0;x<width;x++){
      // Blend back narrow peaks that stand clear of neighbouring power.
      const beside=(means[Math.max(0,x-2)]+means[Math.min(width-1,x+2)])*.5;
      const mix=hold?1:clamp((peaks[x]-beside-5)/6,0,1);
      out[x]+=Math.max(0,peaks[x]-means[x])*mix;
    }
  }
  return out;
}
class Plot {
  constructor(z) {
    this.z=z;
    const name=z?'窄带':'全景';
    const el=this.el=$('plotTemplate').content.firstElementChild.cloneNode(true);
    el.id=z?'zm':'wb';
    el.classList.add(z?'big':'mini');
    $('plots').append(el);
    const find=s=>el.querySelector(s);
    for(const field of ['spec','axis','wf','pass','marker','guide','empty','plotLabel']) this[field]=find('.'+field);
    this.ctx=this.spec.getContext('2d');
    this.water=this.wf.getContext('2d');
    this.spec.setAttribute('aria-label',name+'频谱');
    this.wf.setAttribute('aria-label',name+'瀑布图');
    this.history=[];
    this.auto=true;this.floor=z?-135:-115;this.range=45;
    this.zoom=0;this.center=fs/4;this.start=0;this.total=fs/2;
    this.mark();
    this.resize();
    const watcher=new ResizeObserver(()=>this.resize());
    watcher.observe(this.spec);watcher.observe(this.wf);
    for(const surface of [this.spec,this.wf]) {
      const position=e=>{
        const r=surface.getBoundingClientRect();
        return clamp((e.clientX-r.left)/r.width,0,1);
      };
      surface.onpointermove=e=>{
        const x=position(e),hz=Math.round(this.left+x*this.span);
        const row=surface===this.spec?this.line:this.history[0];
        const level=surface===this.spec&&this.rendered?
          this.rendered[clamp(Math.floor(x*this.w),0,this.w-1)]:
          row?.[clamp(Math.round((hz-this.start)/this.total*row.length),0,row.length-1)];
        const text=mhz(hz)+' MHz'+(Number.isFinite(level)?'   '+level.toFixed(1)+' dB':'');
        this.guide.hidden=false;
        this.guide.style.left=x*100+'%';
        const tip=this.guide.firstElementChild;
        tip.textContent=text;
        tip.style.transform=x>.5?'translateX(calc(-100% - 12px))':'none';
        $('cursor').textContent=this.z?((hz-this.center)>0?'+':'')+((hz-this.center)/1000).toFixed(3)+' kHz':'';
      };
      surface.onpointerleave=()=>{this.guide.hidden=true;$('cursor').textContent=''};
      gestures(surface,position);
    }
    this.axis.title='上下拖动调整频谱和瀑布图比例，双击恢复';
    this.axis.onpointerdown=e=>{
      if(this!==active) return;
      this.axis.setPointerCapture(e.pointerId);
    };
    this.axis.onpointermove=e=>{
      if(!this.axis.hasPointerCapture(e.pointerId)) return;
      const r=el.getBoundingClientRect();
      el.style.setProperty('--split',clamp((e.clientY-r.top-13)/r.height*100,20,72)+'%');
    };
    this.axis.ondblclick=()=>el.style.removeProperty('--split');
  }
  mark() {
    this.edges=passband(receiver);
    if(this.span && this.lastFreq!==receiver.freq && (receiver.freq<this.left||receiver.freq>this.left+this.span) && !paused)
      view(this.zoom,receiver.freq);
    if(this.lastFreq!==receiver.freq && this===active)schedule();
    this.lastFreq=receiver.freq;
    this.band();
  }
  band() {
    const tuned=receiver.freq;
    this.marker.hidden=tuned<this.left||tuned>this.left+this.span;
    this.marker.style.left=(tuned-this.left)/this.span*100+'%';
    const [lo,hi]=this.edges;
    if(document.getElementById('ftMark'))pinDX();
    this.pass.hidden=false;
    const small=(hi-lo)*this.spec.clientWidth/this.span<8;
    this.pass.firstElementChild.hidden=small||receiver.mode==='USB';
    this.pass.lastElementChild.hidden=small||receiver.mode==='LSB';
    this.pass.style.left=(tuned+lo-this.left)/this.span*100+'%';
    this.pass.style.width=(hi-lo)/this.span*100+'%';
  }
  layout() {
    const factor=2**this.zoom;
    this.span=fs/2/factor;
    this.center=clamp(this.center,this.span/2,fs/2-this.span/2);
    this.left=this.center-this.span/2;
    this.plotLabel.textContent=formatHz(this.span);
    const width=this.spec.clientWidth;
    const wanted=this.span/Math.max(2,Math.floor(width/(this.z?88:62)));
    const base=10**Math.floor(Math.log10(wanted));
    const step=base*[1,2,2.5,5,10].find(n=>n*base>=wanted);
    this.ticks=[];this.axis.replaceChildren();
    for(let f=Math.ceil(this.left/step)*step;f<=this.left+this.span;f+=step) {
      const x=(f-this.left)/this.span;
      this.ticks.push(x);
      const label=document.createElement('span');
      label.className='tick';
      label.textContent=(f/1e6).toFixed(clamp(Math.ceil(6-Math.log10(step))+1,1,6));
      label.style.left=x*100+'%';
      if(x*width<30) label.style.transform='translate(3px,-50%)';
      if((1-x)*width<30) label.style.transform='translate(calc(-100% - 3px),-50%)';
      this.axis.append(label);
    }
    this.band();
    if(this===active) $('span').textContent=formatHz(this.span)+' · '+Number(factor.toPrecision(4))+'×';
  }
  resize() {
    this.w=this.spec.clientWidth;this.h=this.spec.clientHeight;
    const dpr=Math.min(3,window.devicePixelRatio||1);
    this.spec.width=Math.round(this.w*dpr);this.spec.height=Math.round(this.h*dpr);
    this.ctx.setTransform(dpr,0,0,dpr,0,0);
    this.wf.width=Math.max(1,Math.round(this.w));this.wf.height=Math.max(1,Math.round(this.wf.clientHeight/2));
    this.row=this.water.createImageData(this.wf.width,1);
    this.layout();this.redraw();
  }
  scale(bins) {
    if(!this.auto) return;
    // Track median slowly to avoid pumping from strong stations. React immediately to gain jumps.
    if(!bins.length)return;
    const jumpSize=Math.max(1,Math.floor(bins.length/600));
    const sorted=Float32Array.from({length:Math.ceil(bins.length/jumpSize)},(_,i)=>bins[i*jumpSize]).sort();
    const median=sorted[sorted.length>>1];
    const jump=this.noise===null||Math.abs(this.noise-median)>8;
    this.noise=jump?median:.95*this.noise+.05*median;
    const bottom=Math.max(-160,Math.floor((this.noise-12)/2)*2);
    let peak=-200;for(const db of bins)if(db>peak)peak=db;
    if(jump||Math.abs(bottom-this.floor)>=4) this.floor=bottom;
    const wanted=clamp(Math.ceil((peak+5-this.floor)/5)*5,35,160);
    if(jump||wanted>this.range) {this.range=wanted;this.hold=0}
    else if(wanted<this.range && ++this.hold>36) {this.range-=5;this.hold=0}
    else if(wanted===this.range) this.hold=0;
    if(this===active) displayLevels();
  }
  draw() {
    const c=this.ctx,w=this.w,h=this.h;
    if(!w||!h) return;
    const top=this.floor+this.range;
    const y=db=>clamp((top-db)*h/this.range,-2,h+1);
    c.fillStyle='#070a10';c.fillRect(0,0,w,h);
    c.beginPath();c.lineWidth=1;c.strokeStyle='#273039';
    for(const t of this.ticks) {
      const x=Math.round(t*w)+.5;
      c.moveTo(x,0);c.lineTo(x,h);
    }
    const spacing=[5,10,15,20,30,40,60].find(n=>n*h/this.range>24)||60;
    const labels=[];
    for(let v=Math.floor(top/spacing)*spacing;v>this.floor;v-=spacing) {
      const pos=Math.round(y(v))+.5;
      if(pos<9||pos>h-8) continue;
      c.moveTo(0,pos);c.lineTo(w,pos);labels.push([v,pos]);
    }
    c.stroke();
    const trace=(bins,color,fill)=>{
      if(!bins) return;
      const offset=(this.left-this.start)/this.total*bins.length;
      const count=this.span/this.total*bins.length;
      c.beginPath();
      if(count>w){
        const row=columns(bins,offset,count,w,!fill);
        if(fill)this.rendered=row;
        for(let x=0;x<w;x++)c.lineTo(x+.5,y(row[x]));
      }else{
        if(fill)this.rendered=null;
        for(let i=Math.max(0,Math.floor(offset));i<=Math.min(bins.length-1,Math.ceil(offset+count));i++)
          c.lineTo((i-offset)/count*w,y(bins[i]));
      }
      c.lineJoin='round';c.strokeStyle=color;c.lineWidth=1.15;c.stroke();
      if(!fill) return;
      c.lineTo(w,h);c.lineTo(0,h);c.closePath();
      const gradient=c.createLinearGradient(0,0,0,h);
      gradient.addColorStop(0,'#8fd6fff0');gradient.addColorStop(.55,'#267bdaac');gradient.addColorStop(1,'#0e347688');
      c.fillStyle=gradient;c.fill();
    };
    if($('peak').checked) trace(this.peaks,'#e9b156',false);
    trace(this.line,'#cde9ff',true);
    c.font='11px Menlo,monospace';c.textBaseline='middle';
    for(const [db,v] of labels) {
      c.fillStyle='#090e16da';c.fillRect(3,v-7,33,14);
      c.fillStyle='#a8bbd1';c.fillText(db,6,v);
    }
  }
  paintRow(bins,y) {
    const data=this.row.data,offset=(this.left-this.start)/this.total*bins.length;
    const count=this.span/this.total*bins.length;
    const contrast=value('contrast')/100,brightness=value('brightness')/100;
    const range=this.auto?Math.min(46,this.range):this.range;
    const row=columns(bins,offset,count,this.wf.width);
    for(let x=0;x<row.length;x++) {
      const db=row[x];
      const t=((db-this.floor)/range-.32)*contrast+.24+brightness;
      const color=lut[clamp(Math.round(t*255),0,255)],j=x*4;
      data[j]=color[0];data[j+1]=color[1];data[j+2]=color[2];data[j+3]=255;
    }
    this.water.putImageData(this.row,0,y);
  }
  redraw() {
    this.draw();
    this.water.clearRect(0,0,this.wf.width,this.wf.height);
    for(let i=0;i<Math.min(this.wf.height,this.history.length);i++) this.paintRow(this.history[i],i);
  }
  push(bins) {
    if(paused||!bins?.length) return;
    this.empty.hidden=true;
    const data=bins;
    const i0=clamp(Math.floor((this.left-this.start)*data.length/this.total),0,data.length-1);
    this.scale(data.subarray(i0,i0+Math.ceil(this.span*data.length/this.total)+1));
    const now=performance.now(),smooth=value('smooth')/100;
    const dt=clamp((now-this.lastDraw)/1000,.005,1);
    const weight=smooth && this.line && Number.isFinite(dt)?Math.exp(-dt/(.14*smooth/(1-smooth))):0;
    this.lastDraw=now;
    if(this.line && this.line.length!==data.length){this.line=this.peaks=null;this.history=[]}
    if(!this.line){this.line=data.slice();this.power=Float64Array.from(data,linear)}
    if(!this.peaks)this.peaks=data.slice();
    for(let i=0;i<data.length;i++){
      const p=linear(data[i]);
      this.power[i]=this.power[i]*weight+p*(1-weight);
      this.line[i]=weight?decibel(this.power[i]):data[i];
      this.peaks[i]=Math.max(this.peaks[i],data[i]);
    }
    this.history.unshift(data);
    if(this.history.length>Math.min(500,this.wf.height+5)) this.history.length=Math.min(500,this.wf.height+5);
    this.draw();
    this.water.drawImage(this.wf,0,1);
    this.paintRow(data,0);
  }
}
const plots=[new Plot(true)];active=plots[0];
function displayLevels() {
  const p=active;
  $('auto').checked=p.auto;
  if(!$('range').matches(':active')) rangeValue('range',p.range);
  if(!$('floor').matches(':active')) rangeValue('floor',p.floor);
  $('limits').textContent=(p.auto?'自动 ':'')+p.floor+' … '+(p.floor+p.range)+' dB';
}
$('homeRx').onclick=()=>view(active.zoom,receiver.freq);
$('wideTab').onclick=()=>view(0,fs/4);
$('mw').onclick=()=>view(Math.log2(fs/2/1280000),1115000);
$('ddcGain').oninput=()=>rangeValue('ddcGain');
$('ddcGain').onchange=()=>{gainDB=value('ddcGain');sourceKey='';schedule()};
$('freeze').onclick=()=>{
  paused=!paused;pressed($('freeze'),paused);
  tool($('freeze'),paused?'play':'pause',paused?'恢复画面':'暂停画面');
  if(!paused) for(const p of plots) p.mark();
};
$('full').onclick=()=>{
  const on=document.body.classList.toggle('full');
  if(narrow.matches) side(false);
  tool($('full'),on?'shrink':'expand',on?'还原频谱':'展开频谱');
};
$('zoom').oninput=()=>view(value('zoom'),active.zoom<.001?receiver.freq:active.center);
$('plus').onclick=()=>view(active.zoom+.5,active.zoom?active.center:receiver.freq);
$('minus').onclick=()=>view(active.zoom-.5,active.center);
for(const id of ['contrast','brightness','smooth']) {
  rangeValue(id);
  $(id).oninput=()=>{
    rangeValue(id);
    if(id!=='smooth') for(const p of plots) p.redraw();
  };
}
for(const id of ['floor','range']) {
  $(id).oninput=()=>{
    active.auto=false;active[id]=value(id);rangeValue(id);displayLevels();active.redraw();
  };
}
$('auto').onchange=()=>{
  active.auto=$('auto').checked;
  active.noise=null;
  if(active.history.length) active.scale(active.history[0]);
  displayLevels();active.redraw();
};
$('peak').onchange=()=>{for(const p of plots) {p.peaks=null;p.draw()}};
$('reset').onclick=()=>{
  rangeValue('contrast',100);rangeValue('brightness',0);rangeValue('smooth',60);
  $('peak').checked=false;
  for(const p of plots) {
    p.auto=true;p.zoom=0;p.noise=null;p.peaks=null;p.el.style.removeProperty('--split');
    if(p.history.length) p.scale(p.history[0]);
    p.layout();p.redraw();
  }
  view(0,fs/4);displayLevels();
};
document.querySelectorAll('svg[data-icon]').forEach(svg=>icon(svg,svg.dataset.icon));
document.querySelectorAll('button[title]').forEach(b=>{if(!b.hasAttribute('aria-label')&&b.id!=='audioBtn') b.setAttribute('aria-label',b.title)});
rangeValue('ddcGain',6);rangeValue('zoom',0);displayLevels();
function clock() {$('utc').textContent=new Date().toISOString().slice(11,19)+' UTC'}
clock();setInterval(clock,1000);
volume(100);renderStations(false);syncUI();

function showHealth(h){
  const unavailable=!h||h.stale||!h.ready;
  const status=unavailable?'统计不可用':h.reader_idle?'读线程无数据':h.segment?'统计有中断':
    h.runtime_lost||h.reader_lost||h.fifo_resets?'有丢样或复位':'运行期未记录丢样';
  $('healthStatus').textContent=status;
  const m=unavailable||h.reader_idle?null:h.meter;
  const held=m?.meter_status==='hold';
  const ok=held||m?.meter_status==='ok';
  $('gainNow').textContent=unavailable?'':'DDC +'+h.gain_db.toFixed(1)+' dB';
  $('sTxt').textContent=ok?m.input_dbfs.toFixed(1)+' dBFS':'— dBFS';
  $('sbar').style.clipPath='inset(0 '+(ok?clamp((-30-m.input_dbfs)/1.2,0,100):100)+'% 0 0)';
  $('snrRead').textContent=ok&&m.snr_db!=null?m.snr_db.toFixed(1)+' dB':'—';
  $('noiseRead').textContent=ok?m.noise_dbfs.toFixed(1)+' dBFS':'—';
  $('meterNote').textContent=held?'增益变化 · 读数保持':ok?'等效带宽 '+Math.round(m.enbw_hz)+' Hz':
    ({clipped:'削波',warming:'测量中',changing:'增益调整中'})[m?.meter_status]||'读数不可用';
  $('notchRead').textContent=receiver.mode==='CW'?'CW 旁路':!receiver.anf?'':h?.notch_hz?h.notch_hz+' Hz':'未锁定';
  const box=$('healthRows');box.replaceChildren();
  if(unavailable){box.textContent=h?.error||'等待有效快照';return}
  const fmt=x=>x==null?'—':Number(x).toFixed(1);
  const rows=[['FPGA 固件','V4.5'],['启动丢样 / 对',h.startup_lost],['运行丢样 / 对',h.runtime_lost],
    ['ARM 队列丢样 / 对',h.reader_lost],['FIFO 异常复位',h.fifo_resets],
    ['硬件调谐跳过 / 对',h.totals.muted],['软件调谐丢弃 / 对',h.tune_discard],
    ['ADC 过载 / 点',h.totals.otr],['ADC ≥95% / 点',h.totals.near],
    ['NB 消隐 / 点',h.totals.blanked],['DDC 实际增益 / dB',h.gain_db],
    ['启动等待 / 对',h.wait_pairs],['等待期削波 / 对',h.clip_wait],
    ['调谐静默削波 / 对',h.clip_mute],['FIFO 接收削波 / 对',h.clip_sent],
    ['自动换档 / 次',h.totals.gain_changes],['运行期总削波 / 对',h.totals.clip],['FIFO / 队列峰值',h.fifo_high+' / '+h.queue_high],
    ['最长读取间隔',fmt(h.max_gap_us/1000)+' ms'],['统计中断',h.segment]];
  if(h.window_valid)rows.push(['窗口 ADC 最小 / 最大',h.adc_min+' / '+h.adc_max],
    ['ADC 直流 / 交流 RMS',fmt(h.adc_dc)+' / '+fmt(h.adc_ac_rms)],
    ['IQ 峰值 / RMS',fmt(h.iq_peak)+' / '+fmt(h.iq_rms)],
    ['增益前峰值',fmt(h.pre_peak)]);
  for(const [label,val] of rows){
    const row=document.createElement('div'),num=document.createElement('span');
    row.className='row';row.style.justifyContent='space-between';
    num.textContent=val;row.append(label,num);box.append(row);
  }
}
async function healthPoll(){
  if(!document.hidden){
    try{showHealth(await getJSON('/api/health'))}catch{showHealth(null)}
  }
  setTimeout(healthPoll,document.hidden?2000:500);
}
healthPoll();
let online=false,nextSync=0;
function statusLabel(text,warning) {
  $('status').textContent=text;$('status').classList.toggle('warn',warning);
}
let lastSeq=-1,source='',lastStats=performance.now(),frames=0;
async function poll(){
  let delay=0;
  try{
    if(!writing&&(needState||Date.now()>nextSync)){
      const id=version,d=await getJSON('/api/state');
      if(id===version){
        const oldFs=fs;
        fs=d.fs_mhz*1e6;iqRate=d.fs_iq;audioRate=d.fs_aud;
        if(fs!==oldFs){sourceKey='';active.layout();schedule()}
        if(!online){gainDB=d.spectrum.gain;rangeValue('ddcGain',gainDB)}
        const changed=d.freq_hz!==receiver.freq;
        readState(d);syncUI();needState=false;nextSync=Date.now()+2000;
        if(changed||!online)schedule();
        $('adc').textContent='ADC '+(fs/1e6).toFixed(2)+' MSPS';
        $('iq').textContent='IQ '+(iqRate/1000).toFixed(2)+' kSPS';
        $('pcm').textContent='PCM '+(audioRate/1000).toFixed(3)+' kHz';
      }
    }
    if(document.hidden||paused){delay=300;return}
    const t=target,k=t.kind;
    const idKey=k==='ddc'?k+t.center+'/'+t.exp+'/'+t.gain:k;
    const params=k==='ddc'?'&center='+t.center+'&exp='+t.exp+'&gain='+t.gain:'';
    const abort=new AbortController(),timer=setTimeout(()=>abort.abort(),3000);
    let raw;
    try{
      const r=await request('/api/line?kind='+k+'&after='+(idKey===source?lastSeq:-1)+params,{signal:abort.signal,cache:'no-store'});
      if(r.status===204){delay=15;return}
      if(!r.ok)throw Error(r.status);
      raw=await r.arrayBuffer();
    }finally{clearTimeout(timer)}
    if(target.kind!==k||paused)return;
    const u=new Uint32Array(raw,0,10),f=new Float32Array(raw,0,10);
    if(k==='ddc' && t!==target)return;
    source=idKey;lastSeq=u[0];
    if(k==='iq'&&Math.abs(f[2]-receiver.freq)>1){needState=true;return}
    const p=active,start=f[2]-f[3]/2;
    if(p.left<start-3||p.left+p.span>start+f[3]+3){return}
    const key=[k,f[2],f[3],u[1]].join('/');
    if(p.key!==key){
      if(p.key && p.key.split('/')[0]!==k)p.water.clearRect(0,0,p.wf.width,p.wf.height);
      p.key=key;p.start=start;p.total=f[3];p.peaks=p.line=p.noise=null;p.history.length=0;
    }
    const bins=new Float32Array(new Int16Array(raw,40));for(let i=0;i<bins.length;i++)bins[i]*=.25;
    p.push(bins);
    frames++;
    const now=performance.now();
    if(now-lastStats>1000){
      $('fps').textContent=(frames*1000/(now-lastStats)).toFixed(1)+' fps';
      frames=0;lastStats=now;
    }
    online=true;statusLabel(receiver.test?'内部自测 1 MHz':liveLabel,false);
    $('std').textContent='σ '+f[6].toFixed(2)+' LSB';

    $('alert').textContent=[u[8]?'软件丢样 '+u[8]:'',u[7]?'ADC 超量程':'',u[5]?'收听削波':'',k==='ddc'&&u[9]?'频谱削波':''].filter(Boolean).join(' · ');
    p.plotLabel.textContent=(f[3]/bins.length).toFixed(2)+' Hz / 格';
  }catch(e){
    online=false;needState=true;delay=800;
    statusLabel('重连中',true);
    active.empty.textContent='正在重新连接';active.empty.hidden=false;
  }finally{setTimeout(poll,delay)}
}
const regions={"2A":"英国","2B":"英国","2C":"英国","2D":"英国","2E":"英国","2F":"英国","2G":"英国","2H":"英国","2I":"英国","2J":"英国","2K":"英国","2L":"英国","2M":"英国","2N":"英国","2O":"英国","2P":"英国","2Q":"英国","2R":"英国","2S":"英国","2T":"英国","2U":"英国","2V":"英国","2W":"英国","2X":"英国","2Y":"英国","2Z":"英国","3A":"摩纳哥","3B":"毛里求斯","3C":"赤道几内亚","3E":"巴拿马","3F":"巴拿马","3G":"智利","3H":"中国","3I":"中国","3J":"中国","3K":"中国","3L":"中国","3M":"中国","3N":"中国","3O":"中国","3P":"中国","3Q":"中国","3R":"中国","3S":"中国","3T":"中国","3U":"中国","3V":"突尼斯","3W":"越南","3X":"几内亚","3Y":"挪威","3Z":"波兰","4A":"墨西哥","4B":"墨西哥","4C":"墨西哥","4D":"菲律宾","4E":"菲律宾","4F":"菲律宾","4G":"菲律宾","4H":"菲律宾","4I":"菲律宾","4J":"阿塞拜疆","4K":"阿塞拜疆","4L":"格鲁吉亚","4M":"委内瑞拉","4O":"黑山","4P":"斯里兰卡","4Q":"斯里兰卡","4R":"斯里兰卡","4S":"斯里兰卡","4T":"秘鲁","4U":"联合国","4V":"海地","4W":"东帝汶","4X":"以色列","4Y":"国际民航组织","4Z":"以色列","5A":"利比亚","5B":"塞浦路斯","5C":"摩洛哥","5D":"摩洛哥","5E":"摩洛哥","5F":"摩洛哥","5G":"摩洛哥","5H":"坦桑尼亚","5I":"坦桑尼亚","5J":"哥伦比亚","5K":"哥伦比亚","5L":"利比里亚","5M":"利比里亚","5N":"尼日利亚","5O":"尼日利亚","5P":"丹麦","5Q":"丹麦","5R":"马达加斯加","5S":"马达加斯加","5T":"毛里塔尼亚","5U":"尼日尔","5V":"多哥","5W":"萨摩亚","5X":"乌干达","5Y":"肯尼亚","5Z":"肯尼亚","6A":"埃及","6B":"埃及","6C":"叙利亚","6D":"墨西哥","6E":"墨西哥","6F":"墨西哥","6G":"墨西哥","6H":"墨西哥","6I":"墨西哥","6J":"墨西哥","6K":"韩国","6L":"韩国","6M":"韩国","6N":"韩国","6O":"索马里","6P":"巴基斯坦","6Q":"巴基斯坦","6R":"巴基斯坦","6S":"巴基斯坦","6T":"苏丹","6U":"苏丹","6V":"塞内加尔","6W":"塞内加尔","6X":"马达加斯加","6Y":"牙买加","6Z":"利比里亚","7A":"印度尼西亚","7B":"印度尼西亚","7C":"印度尼西亚","7D":"印度尼西亚","7E":"印度尼西亚","7F":"印度尼西亚","7G":"印度尼西亚","7H":"印度尼西亚","7I":"印度尼西亚","7J":"日本","7K":"日本","7L":"日本","7M":"日本","7N":"日本","7O":"也门","7P":"莱索托","7Q":"马拉维","7R":"阿尔及利亚","7S":"瑞典","7T":"阿尔及利亚","7U":"阿尔及利亚","7V":"阿尔及利亚","7W":"阿尔及利亚","7X":"阿尔及利亚","7Y":"阿尔及利亚","7Z":"沙特阿拉伯","8A":"印度尼西亚","8B":"印度尼西亚","8C":"印度尼西亚","8D":"印度尼西亚","8E":"印度尼西亚","8F":"印度尼西亚","8G":"印度尼西亚","8H":"印度尼西亚","8I":"印度尼西亚","8J":"日本","8K":"日本","8L":"日本","8M":"日本","8N":"日本","8O":"博茨瓦纳","8P":"巴巴多斯","8Q":"马尔代夫","8R":"圭亚那","8S":"瑞典","8T":"印度","8U":"印度","8V":"印度","8W":"印度","8X":"印度","8Y":"印度","8Z":"沙特阿拉伯","9A":"克罗地亚","9B":"伊朗","9C":"伊朗","9D":"伊朗","9E":"埃塞俄比亚","9F":"埃塞俄比亚","9G":"加纳","9H":"马耳他","9I":"赞比亚","9J":"赞比亚","9K":"科威特","9L":"塞拉利昂","9M":"马来西亚","9N":"尼泊尔","9O":"刚果（金）","9P":"刚果（金）","9Q":"刚果（金）","9R":"刚果（金）","9S":"刚果（金）","9T":"刚果（金）","9U":"布隆迪","9V":"新加坡","9W":"马来西亚","9X":"卢旺达","9Y":"特立尼达和多巴哥","9Z":"特立尼达和多巴哥","A2":"博茨瓦纳","A3":"汤加","A4":"阿曼","A5":"不丹","A6":"阿联酋","A7":"卡塔尔","A8":"利比里亚","A9":"巴林","AA":"美国","AB":"美国","AC":"美国","AD":"美国","AE":"美国","AF":"美国","AG":"美国","AH":"美国","AI":"美国","AJ":"美国","AK":"美国","AL":"美国","AM":"西班牙","AN":"西班牙","AO":"西班牙","AP":"巴基斯坦","AQ":"巴基斯坦","AR":"巴基斯坦","AS":"巴基斯坦","AT":"印度","AU":"印度","AV":"印度","AW":"印度","AX":"澳大利亚","AY":"阿根廷","AZ":"阿根廷","BA":"中国","BB":"中国","BC":"中国","BD":"中国","BE":"中国","BF":"中国","BG":"中国","BH":"中国","BI":"中国","BJ":"中国","BK":"中国","BL":"中国","BM":"中国","BN":"中国","BO":"中国","BP":"中国","BQ":"中国","BR":"中国","BS":"中国","BT":"中国","BU":"中国","BV":"中国","BW":"中国","BX":"中国","BY":"中国","BZ":"中国","C2":"瑙鲁","C3":"安道尔","C4":"塞浦路斯","C5":"冈比亚","C6":"巴哈马","C7":"世界气象组织","C8":"莫桑比克","C9":"莫桑比克","CA":"智利","CB":"智利","CC":"智利","CD":"智利","CE":"智利","CF":"加拿大","CG":"加拿大","CH":"加拿大","CI":"加拿大","CJ":"加拿大","CK":"加拿大","CL":"古巴","CM":"古巴","CN":"摩洛哥","CO":"古巴","CP":"玻利维亚","CQ":"葡萄牙","CR":"葡萄牙","CS":"葡萄牙","CT":"葡萄牙","CU":"葡萄牙","CV":"乌拉圭","CW":"乌拉圭","CX":"乌拉圭","CY":"加拿大","CZ":"加拿大","D2":"安哥拉","D3":"安哥拉","D4":"佛得角","D5":"利比里亚","D6":"科摩罗","D7":"韩国","D8":"韩国","D9":"韩国","DA":"德国","DB":"德国","DC":"德国","DD":"德国","DE":"德国","DF":"德国","DG":"德国","DH":"德国","DI":"德国","DJ":"德国","DK":"德国","DL":"德国","DM":"德国","DN":"德国","DO":"德国","DP":"德国","DQ":"德国","DR":"德国","DS":"韩国","DT":"韩国","DU":"菲律宾","DV":"菲律宾","DW":"菲律宾","DX":"菲律宾","DY":"菲律宾","DZ":"菲律宾","E2":"泰国","E3":"厄立特里亚","E4":"巴勒斯坦","E5":"库克群岛","E6":"纽埃","E7":"波黑","EA":"西班牙","EB":"西班牙","EC":"西班牙","ED":"西班牙","EE":"西班牙","EF":"西班牙","EG":"西班牙","EH":"西班牙","EI":"爱尔兰","EJ":"爱尔兰","EK":"亚美尼亚","EL":"利比里亚","EM":"乌克兰","EN":"乌克兰","EO":"乌克兰","EP":"伊朗","EQ":"伊朗","ER":"摩尔多瓦","ES":"爱沙尼亚","ET":"埃塞俄比亚","EU":"白俄罗斯","EV":"白俄罗斯","EW":"白俄罗斯","EX":"吉尔吉斯斯坦","EY":"塔吉克斯坦","EZ":"土库曼斯坦","FA":"法国","FB":"法国","FC":"法国","FD":"法国","FE":"法国","FF":"法国","FG":"法国","FH":"法国","FI":"法国","FJ":"法国","FK":"法国","FL":"法国","FM":"法国","FN":"法国","FO":"法国","FP":"法国","FQ":"法国","FR":"法国","FS":"法国","FT":"法国","FU":"法国","FV":"法国","FW":"法国","FX":"法国","FY":"法国","FZ":"法国","GA":"英国","GB":"英国","GC":"英国","GD":"英国","GE":"英国","GF":"英国","GG":"英国","GH":"英国","GI":"英国","GJ":"英国","GK":"英国","GL":"英国","GM":"英国","GN":"英国","GO":"英国","GP":"英国","GQ":"英国","GR":"英国","GS":"英国","GT":"英国","GU":"英国","GV":"英国","GW":"英国","GX":"英国","GY":"英国","GZ":"英国","H2":"塞浦路斯","H3":"巴拿马","H4":"所罗门群岛","H6":"尼加拉瓜","H7":"尼加拉瓜","H8":"巴拿马","H9":"巴拿马","HA":"匈牙利","HB":"瑞士","HC":"厄瓜多尔","HD":"厄瓜多尔","HE":"瑞士","HF":"波兰","HG":"匈牙利","HH":"海地","HI":"多米尼加","HJ":"哥伦比亚","HK":"哥伦比亚","HL":"韩国","HM":"朝鲜","HN":"伊拉克","HO":"巴拿马","HP":"巴拿马","HQ":"洪都拉斯","HR":"洪都拉斯","HS":"泰国","HT":"尼加拉瓜","HU":"萨尔瓦多","HV":"梵蒂冈","HW":"法国","HX":"法国","HY":"法国","HZ":"沙特阿拉伯","IA":"意大利","IB":"意大利","IC":"意大利","ID":"意大利","IE":"意大利","IF":"意大利","IG":"意大利","IH":"意大利","II":"意大利","IJ":"意大利","IK":"意大利","IL":"意大利","IM":"意大利","IN":"意大利","IO":"意大利","IP":"意大利","IQ":"意大利","IR":"意大利","IS":"意大利","IT":"意大利","IU":"意大利","IV":"意大利","IW":"意大利","IX":"意大利","IY":"意大利","IZ":"意大利","J2":"吉布提","J3":"格林纳达","J4":"希腊","J5":"几内亚比绍","J6":"圣卢西亚","J7":"多米尼克","J8":"圣文森特和格林纳丁斯","JA":"日本","JB":"日本","JC":"日本","JD":"日本","JE":"日本","JF":"日本","JG":"日本","JH":"日本","JI":"日本","JJ":"日本","JK":"日本","JL":"日本","JM":"日本","JN":"日本","JO":"日本","JP":"日本","JQ":"日本","JR":"日本","JS":"日本","JT":"蒙古","JU":"蒙古","JV":"蒙古","JW":"挪威","JX":"挪威","JY":"约旦","JZ":"印度尼西亚","KA":"美国","KB":"美国","KC":"美国","KD":"美国","KE":"美国","KF":"美国","KG":"美国","KH":"美国","KI":"美国","KJ":"美国","KK":"美国","KL":"美国","KM":"美国","KN":"美国","KO":"美国","KP":"美国","KQ":"美国","KR":"美国","KS":"美国","KT":"美国","KU":"美国","KV":"美国","KW":"美国","KX":"美国","KY":"美国","KZ":"美国","L2":"阿根廷","L3":"阿根廷","L4":"阿根廷","L5":"阿根廷","L6":"阿根廷","L7":"阿根廷","L8":"阿根廷","L9":"阿根廷","LA":"挪威","LB":"挪威","LC":"挪威","LD":"挪威","LE":"挪威","LF":"挪威","LG":"挪威","LH":"挪威","LI":"挪威","LJ":"挪威","LK":"挪威","LL":"挪威","LM":"挪威","LN":"挪威","LO":"阿根廷","LP":"阿根廷","LQ":"阿根廷","LR":"阿根廷","LS":"阿根廷","LT":"阿根廷","LU":"阿根廷","LV":"阿根廷","LW":"阿根廷","LX":"卢森堡","LY":"立陶宛","LZ":"保加利亚","MA":"英国","MB":"英国","MC":"英国","MD":"英国","ME":"英国","MF":"英国","MG":"英国","MH":"英国","MI":"英国","MJ":"英国","MK":"英国","ML":"英国","MM":"英国","MN":"英国","MO":"英国","MP":"英国","MQ":"英国","MR":"英国","MS":"英国","MT":"英国","MU":"英国","MV":"英国","MW":"英国","MX":"英国","MY":"英国","MZ":"英国","NA":"美国","NB":"美国","NC":"美国","ND":"美国","NE":"美国","NF":"美国","NG":"美国","NH":"美国","NI":"美国","NJ":"美国","NK":"美国","NL":"美国","NM":"美国","NN":"美国","NO":"美国","NP":"美国","NQ":"美国","NR":"美国","NS":"美国","NT":"美国","NU":"美国","NV":"美国","NW":"美国","NX":"美国","NY":"美国","NZ":"美国","OA":"秘鲁","OB":"秘鲁","OC":"秘鲁","OD":"黎巴嫩","OE":"奥地利","OF":"芬兰","OG":"芬兰","OH":"芬兰","OI":"芬兰","OJ":"芬兰","OK":"捷克","OL":"捷克","OM":"斯洛伐克","ON":"比利时","OO":"比利时","OP":"比利时","OQ":"比利时","OR":"比利时","OS":"比利时","OT":"比利时","OU":"丹麦","OV":"丹麦","OW":"丹麦","OX":"丹麦","OY":"丹麦","OZ":"丹麦","P2":"巴布亚新几内亚","P3":"塞浦路斯","P4":"荷兰","P5":"朝鲜","P6":"朝鲜","P7":"朝鲜","P8":"朝鲜","P9":"朝鲜","PA":"荷兰","PB":"荷兰","PC":"荷兰","PD":"荷兰","PE":"荷兰","PF":"荷兰","PG":"荷兰","PH":"荷兰","PI":"荷兰","PJ":"荷兰","PK":"印度尼西亚","PL":"印度尼西亚","PM":"印度尼西亚","PN":"印度尼西亚","PO":"印度尼西亚","PP":"巴西","PQ":"巴西","PR":"巴西","PS":"巴西","PT":"巴西","PU":"巴西","PV":"巴西","PW":"巴西","PX":"巴西","PY":"巴西","PZ":"苏里南","RA":"俄罗斯","RB":"俄罗斯","RC":"俄罗斯","RD":"俄罗斯","RE":"俄罗斯","RF":"俄罗斯","RG":"俄罗斯","RH":"俄罗斯","RI":"俄罗斯","RJ":"俄罗斯","RK":"俄罗斯","RL":"俄罗斯","RM":"俄罗斯","RN":"俄罗斯","RO":"俄罗斯","RP":"俄罗斯","RQ":"俄罗斯","RR":"俄罗斯","RS":"俄罗斯","RT":"俄罗斯","RU":"俄罗斯","RV":"俄罗斯","RW":"俄罗斯","RX":"俄罗斯","RY":"俄罗斯","RZ":"俄罗斯","S2":"孟加拉国","S3":"孟加拉国","S5":"斯洛文尼亚","S6":"新加坡","S7":"塞舌尔","S8":"南非","S9":"圣多美和普林西比","SA":"瑞典","SB":"瑞典","SC":"瑞典","SD":"瑞典","SE":"瑞典","SF":"瑞典","SG":"瑞典","SH":"瑞典","SI":"瑞典","SJ":"瑞典","SK":"瑞典","SL":"瑞典","SM":"瑞典","SN":"波兰","SO":"波兰","SP":"波兰","SQ":"波兰","SR":"波兰","ST":"苏丹","SU":"埃及","SV":"希腊","SW":"希腊","SX":"希腊","SY":"希腊","SZ":"希腊","T2":"图瓦卢","T3":"基里巴斯","T4":"古巴","T5":"索马里","T6":"阿富汗","T7":"圣马力诺","T8":"帕劳","TA":"土耳其","TB":"土耳其","TC":"土耳其","TD":"危地马拉","TE":"哥斯达黎加","TF":"冰岛","TG":"危地马拉","TH":"法国","TI":"哥斯达黎加","TJ":"喀麦隆","TK":"法国","TL":"中非","TM":"法国","TN":"刚果（布）","TO":"法国","TP":"法国","TQ":"法国","TR":"加蓬","TS":"突尼斯","TT":"乍得","TU":"科特迪瓦","TV":"法国","TW":"法国","TX":"法国","TY":"贝宁","TZ":"马里","UA":"俄罗斯","UB":"俄罗斯","UC":"俄罗斯","UD":"俄罗斯","UE":"俄罗斯","UF":"俄罗斯","UG":"俄罗斯","UH":"俄罗斯","UI":"俄罗斯","UJ":"乌兹别克斯坦","UK":"乌兹别克斯坦","UL":"乌兹别克斯坦","UM":"乌兹别克斯坦","UN":"哈萨克斯坦","UO":"哈萨克斯坦","UP":"哈萨克斯坦","UQ":"哈萨克斯坦","UR":"乌克兰","US":"乌克兰","UT":"乌克兰","UU":"乌克兰","UV":"乌克兰","UW":"乌克兰","UX":"乌克兰","UY":"乌克兰","UZ":"乌克兰","V2":"安提瓜和巴布达","V3":"伯利兹","V4":"圣基茨和尼维斯","V5":"纳米比亚","V6":"密克罗尼西亚","V7":"马绍尔群岛","V8":"文莱","VA":"加拿大","VB":"加拿大","VC":"加拿大","VD":"加拿大","VE":"加拿大","VF":"加拿大","VG":"加拿大","VH":"澳大利亚","VI":"澳大利亚","VJ":"澳大利亚","VK":"澳大利亚","VL":"澳大利亚","VM":"澳大利亚","VN":"澳大利亚","VO":"加拿大","VP":"英国","VQ":"英国","VR":"中国","VS":"英国","VT":"印度","VU":"印度","VV":"印度","VW":"印度","VX":"加拿大","VY":"加拿大","VZ":"澳大利亚","WA":"美国","WB":"美国","WC":"美国","WD":"美国","WE":"美国","WF":"美国","WG":"美国","WH":"美国","WI":"美国","WJ":"美国","WK":"美国","WL":"美国","WM":"美国","WN":"美国","WO":"美国","WP":"美国","WQ":"美国","WR":"美国","WS":"美国","WT":"美国","WU":"美国","WV":"美国","WW":"美国","WX":"美国","WY":"美国","WZ":"美国","XA":"墨西哥","XB":"墨西哥","XC":"墨西哥","XD":"墨西哥","XE":"墨西哥","XF":"墨西哥","XG":"墨西哥","XH":"墨西哥","XI":"墨西哥","XJ":"加拿大","XK":"加拿大","XL":"加拿大","XM":"加拿大","XN":"加拿大","XO":"加拿大","XP":"丹麦","XQ":"智利","XR":"智利","XS":"中国","XT":"布基纳法索","XU":"柬埔寨","XV":"越南","XW":"老挝","XX":"中国","XY":"缅甸","XZ":"缅甸","Y2":"德国","Y3":"德国","Y4":"德国","Y5":"德国","Y6":"德国","Y7":"德国","Y8":"德国","Y9":"德国","YA":"阿富汗","YB":"印度尼西亚","YC":"印度尼西亚","YD":"印度尼西亚","YE":"印度尼西亚","YF":"印度尼西亚","YG":"印度尼西亚","YH":"印度尼西亚","YI":"伊拉克","YJ":"瓦努阿图","YK":"叙利亚","YL":"拉脱维亚","YM":"土耳其","YN":"尼加拉瓜","YO":"罗马尼亚","YP":"罗马尼亚","YQ":"罗马尼亚","YR":"罗马尼亚","YS":"萨尔瓦多","YT":"塞尔维亚","YU":"塞尔维亚","YV":"委内瑞拉","YW":"委内瑞拉","YX":"委内瑞拉","YY":"委内瑞拉","Z2":"津巴布韦","Z3":"北马其顿","Z8":"南苏丹","ZA":"阿尔巴尼亚","ZB":"英国","ZC":"英国","ZD":"英国","ZE":"英国","ZF":"英国","ZG":"英国","ZH":"英国","ZI":"英国","ZJ":"英国","ZK":"新西兰","ZL":"新西兰","ZM":"新西兰","ZN":"英国","ZO":"英国","ZP":"巴拉圭","ZQ":"英国","ZR":"南非","ZS":"南非","ZT":"南非","ZU":"南非","ZV":"巴西","ZW":"巴西","ZX":"巴西","ZY":"巴西","ZZ":"巴西","B":"中国","F":"法国","G":"英国","I":"意大利","K":"美国","M":"英国","N":"美国","R":"俄罗斯","W":"美国"};
const worldPath="M482,680 481,682 479,684 471,683 462,684 457,682 457,682 455,681 464,681 472,682 475,680 478,679 482,680ZM83,678 75,679 70,677 68,676 68,675 65,674 65,674 68,673 75,674 79,675 82,676 83,678ZM539,672 544,674 546,676 547,678 547,680 540,681 534,682 526,683 518,684 509,684 503,683 504,681 513,680 516,678 519,677 520,675 523,674 525,672 525,672 527,672 533,671 539,672ZM235,654 240,655 245,654 243,655 239,656 234,656 230,655 230,655 230,653 235,654ZM218,654 224,655 222,655 216,655 211,654 211,654 214,653 218,654ZM324,648 328,648 333,648 335,650 332,650 327,650 322,650 317,650 313,649 311,648 311,648 313,647 318,647 324,648ZM446,644 447,646 446,647 445,649 440,649 436,650 430,650 432,648 428,649 423,649 420,648 420,647 424,645 424,645 427,645 432,645 433,643 433,641 433,638 435,636 439,636 441,637 442,638 444,640 445,642 446,644ZM486,617 484,617 481,617 478,617 475,618 472,619 470,620 469,622 470,623 472,625 469,626 465,626 463,627 460,629 458,630 457,632 459,633 461,635 464,636 467,637 469,638 470,640 471,642 473,643 474,644 474,648 476,650 476,651 477,653 477,655 474,656 472,658 467,658 465,660 463,661 457,663 451,663 446,664 441,665 438,667 431,667 424,667 418,667 411,667 412,668 418,669 423,670 425,672 421,673 414,672 408,674 408,675 408,677 413,678 413,680 419,681 427,682 434,683 440,684 447,685 457,686 467,687 474,688 481,690 485,691 487,693 492,691 499,690 506,689 514,688 521,687 531,687 541,687 549,688 551,687 557,685 567,685 575,684 582,684 591,683 600,682 606,681 603,680 601,679 601,677 594,677 585,678 577,678 576,676 577,673 579,672 584,672 591,671 596,669 601,668 604,667 610,666 615,665 618,665 624,665 630,664 635,664 640,663 644,662 650,661 653,659 657,658 658,656 654,655 656,654 658,653 662,652 667,651 671,650 674,648 676,646 679,645 684,645 686,647 690,647 690,645 693,644 697,644 698,646 703,646 708,645 713,645 717,645 719,647 723,645 728,645 732,644 737,643 741,642 745,642 749,641 751,640 754,641 758,640 761,642 763,643 768,643 770,641 774,640 779,640 781,642 784,640 788,640 793,639 797,640 802,640 806,640 808,642 810,643 815,642 819,642 824,642 828,642 832,641 837,641 840,640 844,639 848,639 851,638 853,635 855,634 860,635 861,636 865,637 869,637 872,638 875,639 879,638 880,636 884,636 888,634 892,634 896,633 900,632 903,631 906,630 910,631 913,629 916,628 920,628 923,628 924,626 927,625 930,624 934,624 938,623 942,624 945,624 949,625 949,627 953,628 955,629 960,630 962,631 966,632 970,632 973,631 976,630 980,630 984,631 988,631 992,632 996,632 999,636 999,637 998,639 994,640 991,641 992,643 996,643 996,644 994,646 992,647 995,649 999,649 1004,648 1006,647 1008,645 1010,644 1012,643 1013,641 1015,639 1018,639 1023,639 1027,638 1031,638 1033,636 1034,635 1036,633 1040,632 1044,632 1046,630 1048,629 1051,629 1055,629 1059,629 1063,628 1067,629 1070,628 1072,625 1073,626 1075,628 1079,629 1083,629 1086,628 1090,629 1094,629 1097,628 1100,629 1103,630 1107,629 1111,629 1115,628 1119,629 1122,628 1124,626 1126,625 1131,622 1134,623 1137,624 1140,625 1145,628 1149,628 1152,628 1157,627 1161,627 1164,626 1167,625 1171,624 1174,624 1178,624 1180,626 1182,627 1187,627 1190,628 1194,629 1199,629 1203,629 1207,628 1209,626 1213,626 1216,626 1221,627 1224,626 1228,626 1232,627 1235,627 1239,626 1243,626 1247,626 1252,626 1255,625 1259,625 1260,623 1260,621 1263,622 1263,624 1265,626 1266,627 1270,628 1274,628 1280,628 1283,627 1288,627 1292,627 1297,627 1302,628 1305,629 1304,630 1307,632 1311,633 1315,634 1321,634 1326,635 1330,635 1335,636 1337,634 1341,635 1344,637 1347,638 1352,638 1357,638 1359,640 1363,641 1366,642 1371,643 1375,643 1380,643 1384,643 1389,643 1394,644 1398,645 1402,646 1405,647 1404,648 1402,650 1400,652 1399,653 1397,655 1392,655 1390,657 1384,658 1383,659 1380,661 1377,662 1375,663 1374,665 1374,667 1374,668 1376,670 1377,671 1379,673 1386,673 1388,675 1381,676 1375,676 1367,677 1364,679 1363,681 1361,682 1359,684 1364,685 1367,687 1370,688 1375,690 1380,691 1386,692 1396,693 1398,695 1409,696 1410,696 1413,698 1424,697 1433,698 1440,699 1440,720 0,720 0,699 0,699 4,697 11,698 11,698 13,697 14,697 15,697 16,696 16,696 17,696 22,698 28,696 28,696 40,696 44,696 46,697 52,698 63,699 72,701 88,701 99,700 116,701 126,702 136,701 148,700 148,698 133,698 120,697 116,696 106,695 106,693 108,691 109,690 109,688 102,687 99,686 93,684 102,685 112,684 117,685 125,684 131,683 134,681 133,680 128,679 122,677 114,677 106,677 99,676 96,675 91,674 88,672 87,668 88,668 92,669 99,669 105,668 108,670 115,670 120,669 125,668 130,666 136,666 135,664 134,663 135,662 140,661 143,662 149,661 153,660 159,660 165,660 170,659 174,658 179,657 182,657 185,658 191,657 196,658 202,658 207,657 212,658 218,658 224,658 230,658 236,658 241,658 245,657 250,656 255,657 260,656 264,655 267,656 268,658 271,659 275,658 280,659 285,660 290,661 295,661 300,660 307,660 312,661 317,661 320,659 317,658 315,657 310,656 308,655 307,653 305,650 308,651 314,651 319,651 323,652 328,653 329,654 335,654 340,654 345,653 350,653 354,654 360,653 363,650 366,652 371,653 376,652 379,654 384,654 389,655 394,655 397,654 399,653 403,654 408,654 412,655 415,656 420,655 425,655 429,654 434,653 439,653 444,652 448,651 451,650 451,648 451,647 450,645 448,643 447,642 446,640 446,639 446,637 448,636 450,634 450,633 450,631 449,629 451,628 453,626 456,625 459,624 462,622 463,621 465,620 468,619 472,618 474,617 477,616 480,616 483,615 486,614 489,613 491,614 490,615 486,617ZM449,575 454,578 460,579 458,581 454,581 452,580 451,581 447,582 443,582 440,581 436,580 431,578 427,576 421,571 425,572 430,575 436,576 438,574 439,572 443,570 445,571 445,571 447,572 449,575ZM486,564 489,566 488,568 482,569 481,567 477,569 475,567 480,565 483,566 486,564ZM1001,559 995,559 995,557 995,555 996,554 998,556 1002,556 1002,557 1001,559ZM1302,523 1305,525 1308,524 1311,523 1313,524 1313,528 1312,530 1312,533 1310,532 1307,535 1307,534 1304,534 1302,531 1301,528 1299,525 1299,523 1302,523ZM1412,524 1413,525 1416,524 1417,525 1417,527 1416,529 1413,532 1411,533 1412,535 1409,535 1406,537 1405,540 1402,544 1399,545 1397,547 1394,546 1391,545 1387,545 1386,543 1388,540 1393,536 1396,536 1399,534 1402,532 1405,530 1406,527 1408,526 1408,524 1411,522 1412,524ZM1418,505 1421,509 1421,506 1423,507 1424,510 1427,512 1430,512 1432,510 1434,511 1433,514 1432,517 1429,517 1428,518 1428,520 1428,520 1426,522 1424,525 1421,527 1420,526 1419,525 1421,522 1420,520 1415,518 1415,517 1418,515 1419,512 1419,510 1417,507 1417,506 1415,504 1412,501 1411,498 1412,498 1414,500 1417,501 1418,505ZM1388,449 1387,450 1385,449 1382,447 1379,445 1377,442 1376,440 1378,440 1380,442 1382,443 1383,444 1386,447 1388,449ZM1433,429 1435,431 1434,433 1432,433 1430,433 1429,431 1431,430 1433,430 1433,429ZM1437,427 1435,428 1434,427 1436,426 1438,426 1440,424 1440,426 1437,427ZM0,426 0,426 0,424 1,424 0,426ZM1391,426 1390,426 1389,425 1389,424 1391,426ZM1388,420 1389,423 1388,422 1387,423 1387,422 1387,419 1388,420ZM920,414 921,419 922,421 922,423 921,424 919,422 919,423 919,426 919,428 918,428 918,432 916,436 914,442 912,450 910,455 908,460 905,461 902,462 899,461 896,460 895,458 895,454 893,451 893,448 894,445 896,445 896,443 897,440 898,438 897,436 896,433 896,430 897,427 898,425 900,425 902,424 903,423 905,423 908,421 911,418 912,416 911,415 913,415 915,412 915,410 917,408 918,410 919,412 920,414ZM1294,415 1296,418 1298,417 1300,418 1301,420 1301,422 1302,425 1303,427 1304,428 1305,431 1304,433 1306,436 1310,438 1313,440 1315,442 1315,443 1317,445 1319,449 1320,448 1322,450 1323,450 1324,454 1326,456 1328,458 1331,461 1333,464 1333,467 1332,469 1334,472 1334,476 1333,478 1332,481 1332,484 1332,487 1330,490 1327,492 1325,495 1324,497 1323,501 1321,503 1320,506 1320,508 1320,510 1318,511 1313,511 1310,513 1308,514 1305,516 1302,514 1300,514 1300,512 1298,512 1294,515 1291,514 1289,514 1286,513 1283,512 1280,510 1279,507 1278,505 1276,503 1272,502 1274,501 1273,498 1271,500 1267,501 1269,499 1270,497 1272,495 1271,492 1268,495 1265,496 1264,500 1261,498 1261,496 1258,493 1256,491 1257,490 1252,488 1249,488 1245,486 1238,486 1233,488 1228,489 1225,489 1220,491 1217,492 1216,494 1215,496 1211,496 1209,496 1205,495 1202,496 1200,496 1197,498 1196,498 1194,499 1192,500 1189,500 1187,500 1182,498 1180,497 1180,494 1182,494 1183,493 1183,492 1183,489 1183,486 1181,482 1180,480 1180,478 1179,475 1178,474 1177,472 1176,469 1174,466 1173,464 1175,466 1174,462 1176,464 1177,465 1177,463 1175,460 1175,459 1174,458 1174,455 1175,454 1175,452 1175,450 1177,447 1177,450 1179,447 1182,446 1184,444 1187,443 1189,442 1190,443 1193,441 1195,441 1196,440 1197,440 1199,440 1203,439 1206,437 1207,435 1209,433 1209,431 1209,429 1212,426 1214,429 1215,428 1214,426 1215,424 1217,425 1218,422 1220,420 1221,419 1223,418 1223,417 1225,417 1225,416 1226,416 1228,415 1231,417 1233,419 1236,420 1238,420 1238,418 1240,414 1241,413 1241,412 1242,410 1245,409 1247,409 1250,408 1250,406 1247,405 1249,405 1252,406 1254,407 1258,408 1259,408 1261,409 1264,408 1265,408 1266,407 1268,409 1267,412 1265,413 1264,413 1264,415 1263,417 1262,419 1262,420 1265,422 1268,423 1270,425 1273,427 1274,427 1276,428 1277,429 1281,431 1284,429 1284,427 1285,426 1286,423 1287,420 1286,418 1287,417 1286,415 1287,412 1287,411 1287,410 1288,408 1288,405 1289,404 1290,403 1291,405 1291,407 1292,408 1293,409 1294,411 1294,414 1294,415ZM1368,402 1370,403 1367,403 1365,401 1368,402 1368,402ZM1203,401 1201,401 1196,398 1200,397 1202,399 1203,400 1203,401ZM1363,399 1362,400 1359,399 1359,399 1359,397 1361,398 1363,398 1363,399ZM1367,398 1366,399 1363,396 1362,393 1364,393 1365,396 1367,398ZM1218,401 1214,401 1214,401 1214,400 1216,397 1220,396 1220,395 1224,394 1227,394 1228,393 1229,394 1228,395 1224,396 1220,398 1218,401ZM1192,392 1193,393 1196,393 1197,395 1192,396 1189,396 1187,396 1188,394 1191,394 1192,392ZM1212,392 1211,395 1205,396 1200,395 1200,394 1203,393 1205,394 1208,394 1212,392ZM1360,393 1360,394 1357,392 1354,391 1353,390 1353,389 1355,390 1359,392 1360,393ZM1350,389 1349,390 1348,389 1346,387 1346,386 1349,388 1350,389ZM1154,387 1162,388 1163,386 1170,388 1172,390 1178,391 1183,393 1178,395 1174,393 1170,394 1166,393 1162,392 1158,391 1155,391 1153,391 1146,389 1145,388 1141,387 1144,384 1149,384 1152,385 1154,386 1154,387ZM1259,385 1257,388 1256,385 1257,383 1258,382 1259,383 1259,385ZM1344,387 1342,388 1341,386 1339,384 1338,381 1339,380 1339,381 1340,382 1342,385 1344,386 1344,387ZM1328,382 1326,382 1325,383 1323,384 1321,385 1319,385 1316,384 1313,383 1314,382 1317,382 1319,382 1320,380 1321,380 1321,382 1323,382 1324,380 1327,379 1326,377 1329,377 1329,377 1329,379 1328,382ZM1229,374 1227,375 1225,374 1224,373 1228,373 1229,374ZM1242,372 1243,375 1240,374 1237,373 1234,374 1232,374 1233,371 1237,371 1242,372ZM1333,378 1331,379 1331,377 1330,375 1328,374 1326,372 1323,371 1324,370 1326,371 1327,372 1329,373 1331,375 1332,376 1333,378ZM1257,365 1258,371 1262,373 1265,369 1270,367 1273,367 1277,368 1280,370 1284,370 1291,373 1298,375 1301,377 1303,380 1304,382 1311,384 1312,386 1308,387 1309,390 1312,392 1315,396 1317,396 1317,398 1320,399 1319,399 1323,401 1323,402 1320,403 1319,402 1316,401 1312,401 1309,398 1306,396 1304,392 1299,391 1296,392 1293,393 1294,396 1291,397 1288,397 1284,396 1281,393 1277,392 1276,394 1270,394 1272,390 1275,389 1274,385 1272,382 1264,378 1261,378 1255,374 1253,376 1252,376 1251,375 1251,373 1248,371 1252,370 1255,370 1255,369 1249,369 1247,366 1244,366 1242,364 1247,363 1250,361 1256,363 1257,365ZM1221,354 1218,358 1215,359 1211,358 1204,358 1201,359 1200,362 1204,366 1206,364 1213,362 1213,364 1211,364 1210,366 1206,368 1210,373 1209,374 1213,379 1213,381 1211,383 1209,381 1211,378 1207,379 1206,378 1206,377 1204,374 1204,371 1201,372 1202,376 1202,382 1199,383 1197,382 1199,378 1198,374 1196,374 1195,371 1197,369 1197,365 1199,359 1200,358 1204,355 1207,356 1212,356 1216,356 1220,353 1221,354ZM1235,355 1235,359 1232,359 1232,361 1234,363 1232,364 1231,361 1230,356 1230,353 1232,351 1232,353 1234,354 1235,355ZM1143,383 1139,383 1135,380 1130,377 1129,374 1126,371 1124,368 1121,363 1117,359 1116,356 1114,353 1111,350 1109,347 1106,345 1102,340 1101,338 1104,338 1110,339 1113,343 1117,346 1119,347 1123,352 1127,352 1130,354 1132,358 1135,360 1134,363 1136,364 1137,364 1138,367 1140,369 1142,370 1144,372 1143,377 1143,383ZM1192,353 1196,356 1191,357 1190,360 1190,363 1186,366 1186,370 1185,376 1184,375 1179,376 1178,374 1175,374 1173,372 1168,374 1167,372 1164,372 1161,372 1160,366 1158,365 1156,362 1156,358 1156,355 1159,352 1162,353 1165,353 1165,349 1167,348 1172,348 1175,344 1177,342 1178,340 1182,338 1185,335 1187,332 1189,332 1191,334 1191,336 1193,337 1197,338 1196,340 1194,340 1194,342 1192,343 1189,347 1192,351 1192,353ZM1226,326 1226,329 1226,331 1225,335 1223,331 1221,333 1223,336 1222,338 1217,335 1216,332 1217,331 1214,329 1213,330 1211,330 1208,332 1208,331 1209,328 1212,327 1214,325 1215,327 1218,326 1219,324 1222,324 1222,321 1225,323 1225,325 1226,326ZM1045,335 1041,336 1039,333 1039,327 1041,321 1043,323 1045,326 1047,330 1047,334 1045,335ZM476,320 473,320 472,320 473,319 473,317 476,316 476,317 476,320ZM1216,319 1214,320 1213,323 1212,324 1210,321 1210,320 1211,319 1212,316 1214,316 1213,319 1216,315 1216,319ZM1194,323 1189,327 1191,324 1194,321 1196,318 1198,315 1199,318 1196,320 1194,323ZM1208,312 1210,314 1212,314 1212,315 1211,317 1208,318 1208,316 1208,314 1208,312ZM1222,311 1223,316 1220,315 1220,316 1221,319 1219,319 1219,317 1218,316 1217,314 1220,314 1220,313 1217,310 1221,310 1222,311ZM1206,308 1205,311 1203,309 1201,306 1205,306 1206,308ZM1205,286 1208,287 1209,286 1209,287 1209,289 1210,292 1209,295 1207,296 1206,300 1207,303 1209,303 1211,303 1216,305 1215,307 1217,308 1216,310 1213,308 1212,306 1211,307 1208,305 1205,305 1203,305 1203,303 1204,302 1203,301 1202,302 1200,300 1200,298 1200,295 1201,296 1202,290 1203,286 1205,286ZM458,287 457,288 454,288 451,288 451,287 452,286 455,286 457,286 458,287ZM412,289 411,289 409,289 407,287 407,286 409,286 410,286 412,286 415,287 415,288 412,289ZM430,281 433,281 434,280 437,280 439,282 440,281 441,283 443,283 443,284 445,284 447,286 445,287 443,286 442,286 440,286 439,287 438,287 437,286 436,287 434,290 433,289 433,288 431,287 429,287 426,287 424,288 422,287 423,285 426,286 429,286 431,285 429,284 429,282 426,281 427,280 430,281ZM1161,285 1158,287 1155,286 1155,283 1156,281 1161,280 1163,280 1164,281 1162,283 1161,285ZM98,284 97,284 96,284 96,283 96,281 96,281 97,280 96,279 97,279 97,279 98,280 99,280 100,281 101,282 101,282 99,283 98,284ZM96,277 94,278 94,277 93,277 93,276 94,276 95,276 96,277 96,277ZM93,275 93,276 91,276 91,275 93,275ZM89,275 89,275 89,275 87,275 87,274 87,274 88,273 88,273 89,275ZM83,272 82,272 81,272 81,271 82,271 83,271 83,272ZM401,269 403,270 407,270 408,271 411,273 414,275 415,275 418,276 417,277 420,277 423,279 423,280 420,280 417,281 415,280 409,281 412,278 410,277 407,277 406,276 405,274 403,274 399,273 398,272 393,271 391,270 393,269 389,269 386,271 384,271 384,272 382,273 380,272 382,271 383,270 385,269 387,268 390,268 391,267 394,268 398,268 401,269ZM410,265 409,265 408,263 406,262 407,259 408,259 410,263 410,265ZM1205,269 1203,272 1201,269 1200,266 1203,262 1206,259 1208,260 1207,262 1205,269ZM409,254 404,254 404,253 406,253 409,253 409,254ZM412,254 411,256 411,256 411,254 409,252 409,252 412,254ZM1259,223 1259,225 1257,227 1255,226 1253,227 1252,229 1249,228 1249,226 1252,224 1254,224 1256,223 1259,223ZM858,217 856,219 856,220 856,220 852,222 850,221 849,220 851,219 851,219 852,218 855,219 858,217ZM815,217 817,219 820,218 823,219 823,219 825,219 825,220 819,220 819,220 814,219 815,217ZM782,207 781,210 781,211 780,214 777,212 775,212 770,210 770,207 775,208 779,207 782,207ZM757,195 759,198 759,203 757,203 755,204 754,203 754,198 753,196 755,196 757,195ZM1284,211 1282,215 1283,217 1281,219 1276,221 1269,222 1263,226 1260,225 1260,222 1253,222 1249,224 1244,224 1248,227 1245,234 1243,236 1241,234 1242,231 1239,230 1238,227 1241,226 1244,223 1248,221 1250,218 1258,217 1263,218 1267,211 1270,213 1275,209 1278,207 1280,202 1280,198 1281,195 1285,194 1288,200 1288,203 1284,207 1284,211ZM758,191 757,194 755,194 754,191 755,189 758,188 758,191ZM1296,183 1298,184 1301,182 1302,187 1296,188 1293,192 1286,189 1284,194 1280,194 1279,190 1281,187 1286,186 1287,181 1288,178 1293,182 1296,183ZM465,174 468,174 472,174 470,176 469,176 463,174 462,173 464,172 465,174ZM473,164 471,164 466,162 462,161 463,160 469,161 473,163 473,164ZM226,166 224,167 217,165 216,163 213,162 212,161 208,160 206,158 207,157 211,158 213,158 217,159 218,160 220,162 224,164 226,166ZM495,157 493,161 495,159 498,160 497,162 500,163 502,162 506,163 505,166 508,165 508,167 509,170 508,173 506,174 503,173 504,169 503,169 498,172 496,172 499,170 495,169 491,170 483,170 482,168 485,167 483,166 486,163 491,157 493,155 497,153 498,154 498,155 495,157ZM189,144 189,144 189,144 189,144 193,144 192,148 195,151 194,151 191,149 190,148 188,146 187,145 187,143 189,144ZM1295,157 1299,164 1293,163 1290,169 1294,173 1294,175 1291,173 1288,176 1288,173 1288,169 1288,165 1289,162 1289,156 1286,152 1287,147 1290,145 1289,143 1291,143 1292,145 1293,149 1293,153 1295,157ZM693,151 686,153 680,153 683,149 681,144 687,141 690,139 693,139 697,142 695,145 696,147 693,151ZM771,138 768,141 764,139 764,137 769,136 771,138ZM108,132 104,133 102,132 101,130 105,129 107,128 110,128 111,130 108,132ZM708,125 704,130 708,129 712,129 711,133 708,136 712,136 716,142 718,142 721,147 722,148 727,149 726,152 724,153 726,155 722,157 717,157 710,158 708,157 706,159 702,159 699,160 697,159 703,155 706,154 700,154 699,152 703,151 701,149 702,146 708,146 708,144 705,142 701,141 700,140 701,138 700,137 698,139 697,135 695,133 697,129 700,125 703,126 708,125ZM58,120 55,121 53,120 50,119 54,118 57,119 58,120ZM403,111 401,113 400,113 399,112 399,112 400,110 402,111 403,111ZM392,109 388,111 385,111 384,110 387,108 392,108 392,109ZM33,105 36,106 38,105 41,106 45,107 45,107 42,108 39,107 37,106 34,107 33,106 33,105ZM379,97 380,99 382,99 384,100 389,101 393,102 394,104 397,104 400,105 396,106 390,105 388,104 384,106 378,108 377,105 371,106 375,104 375,101 376,97 379,97ZM662,94 661,97 666,99 660,103 649,105 645,106 640,105 629,104 633,102 624,100 631,100 631,98 623,98 625,95 631,94 638,97 644,95 649,96 655,94 662,94ZM417,91 412,92 411,90 413,87 416,87 420,88 420,90 419,90 417,91ZM20,94 23,95 22,92 33,92 40,96 36,98 30,98 30,102 28,103 24,103 21,101 16,100 15,99 11,98 7,98 4,97 5,96 0,97 2,98 0,100 0,84 10,87 20,91 20,94ZM337,84 335,85 330,84 326,84 321,82 324,81 327,79 331,81 334,81 335,82 337,84ZM1440,77 1436,77 1435,76 1440,74 1440,77ZM5,76 0,77 0,74 1,74 4,74 10,75 9,75 5,76ZM358,82 358,86 363,83 368,86 367,89 371,91 375,88 378,85 378,80 384,81 390,81 395,83 395,85 392,87 395,90 394,92 387,94 381,95 377,94 376,96 372,99 371,101 366,104 360,104 357,106 357,108 352,109 347,112 343,116 341,120 341,124 347,125 349,129 351,132 356,131 364,133 368,134 371,136 376,137 380,139 387,139 391,139 390,143 392,147 394,151 400,155 403,154 406,150 404,143 401,141 407,139 412,137 414,134 414,131 411,128 406,125 411,121 409,117 408,111 410,110 417,111 421,111 425,110 428,112 433,114 435,115 442,116 442,119 443,124 447,125 449,127 455,125 459,121 462,119 465,122 470,127 474,132 473,135 478,137 482,139 488,140 491,141 492,145 495,145 497,147 497,151 494,153 491,154 485,156 480,159 473,160 465,159 459,159 454,159 451,162 446,164 440,169 436,173 439,172 445,167 454,163 460,163 463,165 460,168 461,172 462,175 467,177 474,176 478,172 478,175 481,176 476,179 467,181 463,183 459,186 456,186 455,182 462,179 456,179 451,179 452,181 448,183 444,184 440,185 437,188 437,189 437,191 438,193 440,193 439,191 440,192 440,193 437,194 436,194 433,195 431,195 428,195 425,196 431,196 432,196 427,197 424,197 424,197 423,198 424,198 423,201 420,204 420,203 419,203 418,202 419,204 420,205 420,206 418,208 416,211 416,211 417,208 415,207 415,203 414,205 415,208 412,207 415,208 415,212 416,212 417,214 417,218 415,221 410,222 408,224 406,225 404,226 403,227 399,230 397,232 395,234 394,237 395,240 396,243 398,246 398,248 400,252 400,255 399,257 398,259 397,260 395,259 395,257 393,257 391,253 389,250 389,248 389,246 388,244 385,240 384,240 380,241 379,241 377,239 374,238 370,239 366,238 363,239 362,239 362,240 362,242 363,243 362,243 361,243 359,244 356,243 353,241 350,242 347,241 345,241 341,242 338,245 334,247 331,249 331,250 330,253 331,255 331,257 331,257 331,257 330,260 329,263 329,268 329,270 329,272 330,274 331,277 334,280 335,283 336,285 341,286 342,287 346,286 349,286 352,285 354,284 357,283 358,281 358,277 359,276 362,275 366,274 369,274 372,274 373,275 373,277 370,279 370,281 370,282 370,284 369,287 368,286 367,286 367,287 368,287 368,288 367,289 367,290 367,291 367,292 367,294 366,295 365,295 364,296 366,297 366,297 367,297 368,297 368,297 370,296 370,297 371,297 372,297 374,297 376,296 376,296 377,296 378,296 379,296 380,296 382,297 383,297 384,297 385,298 386,299 387,300 387,300 387,301 387,303 386,304 386,306 386,307 386,309 386,310 385,311 385,312 385,313 385,315 385,316 385,316 386,318 388,320 390,322 391,323 391,324 393,324 393,324 394,325 396,325 398,324 400,323 402,322 404,322 404,322 406,322 408,323 409,324 411,325 413,325 416,323 417,322 417,321 418,318 420,316 423,316 423,315 426,315 429,313 431,312 433,310 434,310 435,312 435,313 435,314 432,314 434,316 433,318 432,321 433,324 435,323 436,321 435,319 434,316 439,314 439,313 440,311 442,314 444,314 447,316 447,318 451,318 455,317 457,319 460,320 463,318 463,317 468,317 472,317 469,318 470,320 474,321 477,322 477,326 479,326 481,327 484,328 486,331 486,333 488,333 490,335 491,336 496,337 497,336 500,336 504,337 506,337 508,338 513,342 513,343 515,343 516,345 518,352 520,353 520,356 517,359 518,360 526,361 526,365 529,362 534,364 540,366 542,369 542,371 546,370 554,372 560,371 566,375 571,379 574,380 578,381 579,382 580,387 581,389 579,396 577,399 572,404 569,409 566,412 565,412 564,415 564,423 563,429 563,431 562,433 561,438 557,444 556,448 553,449 552,452 548,452 541,453 539,455 534,456 529,460 526,464 525,466 526,469 525,473 524,475 522,477 517,484 514,487 511,489 509,493 507,495 505,498 500,500 497,499 495,499 491,498 489,498 486,496 486,498 491,501 491,504 493,506 493,508 489,513 483,515 475,516 471,515 471,518 471,521 471,523 469,524 465,525 461,523 460,524 460,528 463,529 465,528 466,530 462,531 459,534 459,538 458,540 454,540 451,542 450,545 454,548 457,549 456,553 451,555 449,559 445,561 443,563 445,567 447,569 446,569 442,569 440,570 437,572 436,575 434,575 430,574 425,571 420,569 419,567 420,564 418,562 418,555 419,551 423,548 417,547 421,543 423,536 427,538 429,530 426,528 425,533 423,533 424,527 425,520 427,517 426,513 426,509 427,508 430,502 433,496 434,490 433,484 435,480 434,475 436,471 437,463 438,455 440,446 439,439 439,433 434,431 434,429 426,425 419,421 416,419 414,415 415,414 412,409 408,402 404,394 402,392 401,389 398,386 395,385 396,383 394,379 396,376 399,374 401,371 400,369 399,371 396,369 397,368 396,364 398,364 398,361 400,359 400,357 402,356 405,354 404,353 406,353 405,351 406,349 408,349 410,347 411,345 410,344 411,341 410,338 411,337 410,333 408,331 407,330 406,328 407,327 406,326 406,325 404,324 402,324 401,326 399,327 398,327 398,328 400,330 399,330 398,331 396,331 396,329 395,329 394,329 393,328 391,327 390,327 389,327 389,328 388,327 386,326 385,325 386,325 385,324 384,323 383,322 381,322 381,320 380,320 380,321 380,322 379,321 377,320 377,319 377,318 377,317 376,316 377,316 376,314 374,313 373,311 371,310 369,308 370,308 370,308 371,308 370,307 369,306 368,307 366,307 365,307 363,306 361,306 360,305 358,304 355,304 353,303 351,302 347,298 344,296 341,295 339,295 336,297 334,297 331,296 328,296 324,294 321,293 317,291 313,289 312,288 310,288 306,287 304,285 300,283 298,280 297,278 298,278 298,277 299,276 299,274 298,273 297,271 296,269 292,265 288,262 286,259 283,258 282,257 283,254 281,253 278,251 277,249 275,248 273,246 271,244 271,243 269,240 267,237 267,235 265,234 263,234 261,233 260,234 261,236 261,239 263,241 266,244 266,245 267,245 267,246 268,246 269,249 270,250 271,251 274,253 275,257 276,259 277,261 277,263 279,263 281,265 282,267 282,267 281,269 280,269 279,266 276,264 273,262 271,261 271,258 271,256 269,255 266,253 266,253 265,252 262,251 260,249 260,249 262,249 263,248 263,246 260,243 258,242 256,239 255,237 253,233 251,230 251,228 248,226 246,225 246,224 244,224 242,223 239,222 238,222 237,219 233,215 230,210 230,209 228,208 225,204 225,201 222,199 223,195 223,192 222,189 223,185 224,178 224,173 222,169 221,167 222,166 228,168 230,172 231,171 230,167 229,164 228,164 220,160 218,158 210,157 208,153 209,151 203,149 203,146 198,143 198,141 196,139 192,138 191,135 186,131 184,128 180,127 173,127 169,126 161,122 157,121 150,120 144,120 136,118 132,116 127,117 128,120 126,120 121,121 118,123 113,123 113,121 114,117 119,116 118,115 112,117 110,120 104,123 107,125 103,127 99,129 95,130 94,132 88,134 86,136 82,138 79,137 75,139 71,140 68,141 61,142 60,142 65,140 69,139 73,136 78,136 80,134 85,132 86,131 89,130 90,127 92,124 87,126 86,125 84,126 81,124 80,126 79,124 75,125 72,125 72,123 73,121 70,120 65,121 61,119 59,118 59,116 56,114 57,112 60,109 62,107 65,107 68,108 71,106 74,106 77,105 76,103 74,102 77,101 74,101 70,102 69,103 66,102 60,102 54,101 53,100 48,97 53,96 62,94 65,94 65,96 73,96 70,93 65,92 62,90 58,88 53,87 55,84 62,84 67,83 68,81 72,79 76,78 84,76 88,77 94,75 100,75 103,77 104,76 111,77 111,78 117,78 121,78 130,79 137,80 140,80 146,79 152,81 156,81 164,82 170,84 174,84 177,83 182,81 188,82 194,80 201,79 204,81 207,80 207,78 210,78 217,82 222,79 223,82 228,82 229,81 234,81 240,82 250,84 255,85 259,84 264,86 259,88 266,89 277,89 280,88 284,90 289,88 285,87 287,85 292,85 295,85 299,86 303,88 307,88 314,89 320,89 326,89 326,86 329,86 336,87 335,91 338,88 341,88 343,84 339,81 334,80 334,75 339,72 344,73 348,75 354,79 350,81 358,82ZM263,68 261,69 270,68 276,70 280,68 284,69 287,73 289,72 286,68 290,67 294,68 298,69 301,73 302,76 309,78 316,80 316,82 309,82 312,84 310,85 303,84 296,83 292,84 284,85 272,86 267,86 265,84 259,83 256,83 251,80 253,80 259,79 265,79 270,79 263,78 254,78 248,78 246,76 256,75 249,75 242,74 246,71 249,69 259,67 263,68ZM302,66 298,69 292,66 294,66 299,65 302,66ZM415,68 415,69 411,69 406,68 402,69 401,69 396,67 397,65 399,65 408,65 415,68ZM374,67 377,70 381,67 391,65 398,69 397,72 405,71 409,69 418,71 423,73 424,75 431,74 435,76 445,78 448,80 452,83 445,85 454,88 461,89 466,92 473,93 471,95 464,100 459,98 453,94 448,95 447,97 452,100 457,101 459,102 461,106 460,109 455,108 445,105 451,108 455,111 455,112 444,111 436,108 431,106 432,105 426,103 421,101 421,102 409,103 406,102 408,99 416,99 424,98 423,97 424,95 429,91 428,89 427,88 421,86 413,84 415,83 411,81 407,81 404,79 402,81 395,81 380,80 372,79 365,78 362,77 366,75 360,75 359,71 362,67 366,66 377,65 374,67ZM319,65 323,65 330,65 332,66 328,68 334,70 333,73 327,75 323,75 320,73 310,70 310,69 318,69 314,67 319,65ZM1294,67 1288,67 1280,67 1279,67 1283,65 1288,65 1294,66 1294,67ZM347,69 343,72 338,72 336,68 336,66 338,65 342,63 350,64 358,65 352,68 347,69ZM238,74 228,76 226,75 216,73 218,71 221,68 224,65 220,63 234,62 240,63 250,63 254,64 258,66 253,67 243,70 238,73 238,74ZM1323,60 1318,61 1312,61 1304,59 1305,58 1313,59 1323,60ZM346,60 343,62 338,61 333,60 335,58 341,57 344,59 346,60ZM1300,58 1297,61 1282,61 1276,62 1268,59 1270,56 1275,55 1286,56 1300,58ZM326,53 329,55 329,57 327,60 321,60 316,60 317,57 310,58 310,55 314,55 320,53 326,54 326,53ZM287,55 289,57 292,56 296,56 297,58 295,60 281,61 271,62 265,62 265,61 273,59 255,60 249,59 255,55 258,54 270,55 277,58 284,58 278,54 282,53 286,53 287,55ZM950,77 948,77 935,77 934,75 926,74 926,72 930,71 930,69 938,65 934,65 944,61 943,60 951,58 965,55 978,54 985,53 993,52 995,54 993,55 979,57 966,59 954,63 948,67 942,71 942,74 950,77ZM341,52 346,53 354,53 357,54 356,56 361,57 363,58 369,58 374,58 381,57 389,57 395,57 400,59 401,60 398,61 392,62 387,62 376,62 367,62 361,62 350,61 349,58 348,56 344,55 336,54 332,53 333,51 341,52ZM255,49 255,52 252,54 248,54 240,56 234,56 229,56 229,56 235,53 244,50 250,50 255,49ZM1148,52 1149,54 1153,53 1164,53 1173,55 1177,57 1176,59 1171,60 1161,62 1158,63 1163,64 1168,65 1172,64 1174,67 1176,66 1182,65 1195,66 1196,68 1213,68 1213,65 1222,66 1228,66 1234,68 1236,70 1234,72 1239,75 1245,77 1249,73 1255,74 1262,73 1270,75 1273,73 1279,74 1277,70 1282,69 1318,71 1321,74 1332,77 1348,76 1356,77 1359,78 1359,81 1364,82 1369,81 1376,81 1384,82 1391,82 1398,85 1403,84 1400,81 1402,80 1415,81 1423,80 1434,82 1440,84 1440,100 1440,100 1435,102 1430,102 1433,104 1436,107 1437,108 1438,110 1437,111 1429,110 1418,113 1415,113 1409,116 1403,119 1401,120 1396,118 1385,121 1383,119 1380,121 1374,121 1373,123 1368,127 1368,129 1373,130 1372,135 1369,136 1367,139 1368,141 1361,143 1360,147 1354,148 1353,152 1347,156 1346,153 1344,147 1342,138 1344,133 1347,131 1347,129 1353,128 1361,123 1367,119 1375,115 1378,110 1373,110 1371,113 1360,118 1357,113 1347,114 1337,121 1340,123 1331,124 1325,125 1325,122 1319,121 1314,123 1302,123 1289,124 1276,132 1261,141 1267,142 1269,144 1273,145 1275,143 1280,143 1285,148 1286,151 1282,155 1282,160 1280,166 1274,172 1273,175 1267,179 1262,184 1259,186 1254,189 1252,189 1249,187 1244,190 1243,191 1242,191 1240,192 1239,194 1239,196 1237,197 1236,198 1235,199 1232,200 1230,201 1230,203 1230,203 1231,204 1233,206 1237,210 1238,213 1238,217 1236,220 1233,220 1230,222 1226,222 1225,220 1226,217 1224,213 1227,212 1225,209 1223,208 1222,209 1221,209 1221,209 1220,208 1219,208 1220,206 1221,205 1221,205 1222,202 1221,202 1219,201 1217,200 1211,201 1209,203 1204,204 1206,203 1206,201 1209,198 1207,196 1203,198 1199,200 1196,203 1192,203 1190,205 1192,208 1196,208 1196,210 1199,211 1203,209 1207,210 1209,210 1210,212 1204,213 1203,216 1199,218 1197,220 1201,223 1202,226 1205,230 1208,233 1208,236 1205,237 1206,239 1208,241 1208,244 1207,247 1205,247 1202,252 1198,257 1195,262 1189,266 1184,269 1179,269 1177,271 1175,270 1173,272 1167,274 1163,274 1162,279 1160,279 1159,276 1159,274 1154,273 1152,274 1147,277 1144,281 1143,284 1146,288 1149,293 1153,296 1156,299 1157,306 1157,313 1153,316 1149,319 1146,322 1141,326 1139,323 1140,320 1137,318 1134,317 1132,315 1130,311 1127,309 1123,309 1124,306 1120,306 1120,311 1118,317 1117,320 1117,323 1119,323 1121,327 1122,330 1124,333 1126,333 1129,335 1129,335 1132,338 1134,341 1134,343 1133,345 1134,346 1134,349 1135,350 1137,353 1137,355 1134,355 1130,352 1126,349 1125,347 1123,344 1122,341 1121,339 1121,336 1120,334 1119,333 1118,331 1116,328 1114,326 1113,329 1113,327 1113,324 1114,320 1114,317 1115,314 1114,312 1114,308 1112,305 1111,301 1110,296 1109,292 1106,294 1101,297 1099,297 1097,296 1098,291 1097,287 1094,283 1095,281 1092,281 1089,277 1088,275 1088,273 1087,271 1086,269 1082,269 1082,270 1081,273 1079,272 1079,273 1078,272 1076,272 1076,273 1073,273 1068,274 1068,277 1066,279 1060,282 1056,287 1053,289 1049,292 1049,294 1047,295 1043,296 1041,296 1040,299 1041,305 1041,308 1039,312 1039,319 1037,319 1036,322 1037,323 1033,324 1032,327 1030,328 1026,324 1025,319 1023,315 1022,313 1019,309 1018,304 1018,302 1014,296 1012,288 1011,283 1011,278 1011,275 1005,277 1002,276 997,272 999,270 997,269 993,265 990,264 989,261 985,258 978,259 972,259 966,260 958,258 954,258 950,257 948,252 946,251 943,252 939,254 934,253 930,250 926,249 923,245 920,239 918,240 916,239 914,240 912,240 913,242 912,243 914,246 915,249 917,250 918,252 921,253 921,255 920,256 921,258 922,259 923,260 923,261 923,258 924,256 925,256 926,257 926,259 926,261 926,263 927,263 927,264 930,263 934,263 936,264 939,261 942,258 944,256 945,254 946,255 946,256 945,257 946,260 947,263 950,264 953,265 955,266 957,268 958,269 959,270 959,271 958,273 957,274 955,276 954,278 952,278 951,279 951,281 951,284 951,284 949,284 946,286 946,288 945,288 943,288 941,289 941,291 939,292 937,292 934,293 932,293 930,294 929,296 929,298 925,299 918,301 915,304 913,304 912,304 909,306 907,306 904,307 903,307 902,308 901,308 900,309 898,309 897,310 894,309 893,307 893,305 892,304 892,301 890,299 891,299 891,297 891,296 891,295 891,293 889,292 889,290 887,289 885,285 884,282 881,279 879,279 877,275 876,272 876,270 874,265 872,264 870,263 869,261 869,260 868,258 867,257 865,254 863,250 861,248 859,248 859,246 859,244 860,243 860,242 859,244 858,247 857,249 856,249 854,248 853,246 850,241 849,241 851,245 853,249 856,255 858,258 859,260 863,264 862,265 862,268 867,271 867,272 869,276 868,277 868,281 870,286 871,287 874,288 876,293 877,296 879,298 885,302 887,304 889,307 890,308 892,309 893,310 893,312 891,313 893,314 894,315 895,317 896,318 898,318 902,317 907,317 910,315 912,315 914,314 916,314 917,314 919,314 921,313 923,312 924,312 925,313 924,315 924,317 923,319 922,323 920,328 918,333 914,339 911,343 906,349 902,352 896,356 893,359 888,364 887,366 886,367 884,368 883,370 881,370 880,373 879,375 878,377 877,379 875,384 875,386 878,387 878,388 877,391 877,392 877,394 878,396 880,400 881,401 882,403 882,407 882,411 882,417 883,419 882,422 880,424 878,427 874,428 870,430 865,435 864,435 861,438 859,439 859,442 861,445 861,447 862,449 862,448 862,452 861,454 862,455 862,456 860,458 857,459 852,461 850,463 851,465 852,465 851,467 850,470 850,473 849,475 846,477 845,478 844,480 842,482 840,485 836,489 833,491 830,493 826,494 824,495 823,496 821,495 819,496 814,495 812,496 810,495 806,497 803,498 800,499 798,499 797,498 795,498 794,496 794,497 793,495 793,493 792,490 793,490 793,487 790,483 788,480 788,480 785,474 782,471 781,468 780,464 779,462 778,455 778,451 777,448 775,447 773,443 771,439 770,436 767,432 767,429 767,427 767,423 768,420 769,418 770,414 771,413 773,410 775,408 775,405 775,403 774,401 772,399 772,397 772,396 773,394 772,390 771,388 769,385 769,384 769,383 768,380 764,376 760,372 758,369 755,364 755,363 756,362 757,359 758,356 757,355 759,351 759,348 758,345 756,344 755,343 754,342 754,341 750,342 748,342 747,343 744,343 741,340 740,338 737,335 734,335 731,335 727,335 724,336 718,339 716,340 712,341 709,340 707,340 704,339 701,339 697,340 694,341 690,343 689,343 688,343 684,341 680,338 677,335 674,333 673,333 670,331 668,329 668,327 667,324 665,322 664,320 663,320 662,319 661,317 661,316 659,316 657,314 656,314 655,313 655,312 654,311 653,310 653,307 653,306 651,303 650,301 651,300 653,298 654,295 654,293 655,291 655,288 655,284 654,282 655,280 654,278 652,276 652,274 652,272 654,271 655,269 655,268 656,265 658,263 660,262 661,260 661,257 662,255 665,254 667,249 670,248 673,247 676,245 678,244 682,240 681,235 682,232 683,230 685,227 689,225 692,224 695,219 696,217 699,217 702,219 705,218 710,219 711,219 715,217 719,216 722,215 726,214 733,213 739,213 741,213 745,212 749,212 751,212 754,212 758,211 761,211 761,213 764,212 764,212 762,214 762,216 764,217 763,221 761,223 761,225 763,225 764,227 766,227 771,229 772,228 776,229 781,231 783,234 786,235 792,237 796,239 798,238 800,236 799,233 801,231 803,229 806,229 812,229 813,231 814,231 816,232 820,232 821,234 826,234 830,235 834,236 836,237 839,235 840,234 844,234 847,234 848,236 849,235 852,236 855,236 857,235 858,234 858,234 859,232 860,229 860,228 861,228 862,224 864,222 864,221 864,218 865,217 863,215 865,213 862,214 859,213 856,215 850,216 847,213 842,213 842,215 839,215 835,213 831,213 828,209 825,207 827,204 825,202 829,198 835,198 837,195 845,196 849,193 854,192 861,192 868,195 873,196 878,196 881,196 886,194 887,192 886,189 884,188 881,187 880,186 875,183 870,181 867,179 870,178 873,175 871,173 877,172 876,171 873,172 870,172 867,173 863,173 860,175 860,177 862,178 866,178 865,180 861,180 856,183 853,182 854,180 850,179 851,178 854,177 853,176 847,175 847,173 843,174 842,176 838,179 839,180 837,181 835,180 834,185 832,187 831,190 832,192 832,194 836,195 835,196 830,196 829,197 825,199 824,198 824,197 822,197 820,196 815,197 818,199 816,200 813,200 811,198 811,199 811,201 813,203 812,204 814,206 816,207 816,209 812,208 814,210 811,211 813,214 810,214 807,213 805,209 804,207 803,205 801,203 801,201 800,201 800,200 798,199 797,197 798,194 798,193 797,192 797,192 796,191 794,190 790,189 788,187 784,186 781,183 782,183 780,181 780,180 777,179 776,181 775,179 775,178 775,178 776,178 773,177 769,178 770,180 769,182 770,184 774,186 776,189 781,192 784,192 785,193 784,194 787,195 790,196 794,199 794,199 793,201 791,199 787,198 786,201 789,202 788,204 787,205 784,208 783,208 783,207 784,205 784,204 783,202 782,200 780,199 779,198 776,197 775,195 772,195 768,193 765,191 762,188 761,184 759,184 756,183 754,183 751,185 750,185 746,187 738,186 732,188 732,190 732,192 728,195 723,196 723,197 720,200 719,203 720,205 718,207 717,209 714,210 711,213 706,213 703,213 700,215 698,216 697,216 695,215 694,212 690,212 689,213 686,212 684,213 685,209 685,207 683,207 682,205 682,202 684,201 684,199 685,197 685,195 684,194 684,192 684,190 682,188 688,185 693,186 698,186 703,186 706,186 712,186 714,184 715,176 711,172 708,170 702,168 702,165 707,164 714,165 712,161 716,163 725,159 727,156 730,155 733,155 735,154 739,148 744,146 748,146 748,145 752,145 752,146 755,144 754,142 754,140 752,138 752,134 753,133 754,132 758,131 759,130 762,129 762,131 761,132 761,134 764,134 763,136 761,135 759,138 760,140 760,142 764,143 764,144 768,143 770,142 775,144 776,145 779,144 785,142 790,141 794,141 795,142 799,142 800,141 805,139 804,136 804,133 806,130 810,129 813,132 816,132 817,129 818,126 816,127 814,126 813,123 818,122 823,122 828,122 832,122 836,120 832,118 825,118 818,120 811,121 809,118 805,117 806,113 804,110 806,107 810,105 819,100 822,100 821,98 816,96 809,97 805,100 805,102 799,106 791,109 788,115 791,117 795,120 791,124 787,125 786,132 784,136 779,135 776,138 772,139 771,135 767,130 764,125 761,122 754,127 748,128 743,126 741,121 740,112 744,110 754,106 762,102 769,96 779,89 786,86 797,81 806,79 812,79 818,76 825,76 833,75 845,78 840,79 844,82 849,80 855,83 866,84 881,88 884,90 885,93 880,95 874,96 856,93 853,93 859,96 860,102 865,104 868,105 869,103 866,101 869,99 878,102 882,101 879,98 888,94 892,94 896,96 898,93 895,91 897,88 894,86 905,87 907,89 902,90 902,92 905,93 912,92 913,90 921,88 935,85 938,85 934,87 939,88 942,86 949,86 955,84 960,87 964,84 960,82 962,81 974,82 980,83 994,88 997,86 993,83 993,83 988,82 989,80 987,77 987,76 994,72 997,69 1000,68 1010,69 1011,71 1007,74 1010,76 1011,78 1010,84 1015,86 1013,89 1005,95 1010,95 1011,94 1016,93 1017,91 1020,89 1018,87 1020,84 1015,84 1014,81 1018,77 1012,74 1020,72 1019,69 1021,69 1023,71 1021,75 1025,75 1024,73 1030,71 1039,71 1046,73 1042,70 1042,65 1049,65 1059,65 1067,64 1064,62 1069,60 1073,59 1081,57 1092,57 1093,56 1103,55 1107,56 1116,54 1123,54 1124,53 1128,51 1137,49 1144,51 1139,51 1148,52ZM916,195 918,198 920,198 922,199 918,199 918,202 917,204 915,205 916,207 917,210 921,211 923,213 929,213 935,212 936,211 935,208 936,204 932,203 933,200 931,200 932,196 935,197 939,196 936,194 935,192 932,193 931,195 930,193 930,192 931,190 930,189 925,187 924,184 921,183 921,182 925,182 925,179 929,178 932,179 933,175 932,173 928,173 925,172 920,174 916,174 915,177 911,177 907,182 910,185 910,188 914,193 916,195ZM345,50 343,50 335,50 334,49 342,49 345,49 345,50ZM279,49 272,50 266,49 269,48 275,47 281,48 279,49ZM819,49 810,50 803,49 806,48 803,47 812,46 813,48 819,49ZM281,46 276,46 270,46 270,46 274,45 276,45 281,46ZM337,48 331,49 328,48 326,46 325,45 331,45 333,45 338,46 337,48ZM320,47 321,48 315,48 308,47 299,46 303,45 298,44 298,43 306,43 317,45 320,47ZM1140,47 1118,48 1125,43 1128,43 1131,43 1141,45 1140,47ZM793,41 806,44 796,46 794,49 790,49 788,53 784,53 775,50 779,49 773,48 765,45 762,41 773,40 775,41 781,41 782,40 788,40 793,41ZM822,38 830,40 824,42 812,42 800,42 800,41 794,41 789,39 802,38 808,39 812,37 822,38ZM925,38 919,38 916,39 915,39 910,40 906,39 908,38 899,38 907,37 913,37 914,38 916,37 920,36 926,37 925,38ZM1120,44 1111,45 1100,44 1093,42 1090,39 1085,39 1095,36 1104,35 1112,37 1121,41 1120,44ZM372,41 377,43 371,44 364,47 357,47 348,47 344,45 344,44 347,42 340,43 336,41 333,39 336,38 339,36 343,36 341,35 350,35 355,37 362,38 369,39 372,41ZM446,28 457,28 465,28 473,29 472,31 463,32 453,33 449,34 458,34 449,36 442,38 435,41 427,41 424,42 412,43 418,43 415,44 418,46 415,47 408,48 407,50 401,51 402,52 408,52 408,53 398,55 387,54 376,55 370,54 362,54 362,52 369,51 367,48 369,48 380,50 375,47 368,47 371,45 378,44 380,43 374,41 372,39 383,39 386,40 393,38 384,38 370,38 363,37 359,35 355,34 354,32 360,32 364,32 372,31 378,29 383,30 387,31 390,29 396,28 403,27 415,27 417,28 429,27 437,27 446,28ZM612,26 637,29 629,31 614,31 592,31 594,32 609,31 621,33 628,32 632,33 627,35 638,34 657,32 669,33 671,35 655,38 653,39 640,39 649,39 644,42 641,45 641,49 646,52 640,52 633,53 641,56 642,59 637,59 643,63 634,63 638,65 637,66 631,67 626,67 631,69 631,71 623,70 621,71 626,72 631,74 633,77 626,78 623,77 618,74 619,77 615,79 625,79 631,79 620,83 609,86 597,87 593,88 589,89 583,93 575,96 572,96 566,97 561,98 557,101 557,103 555,106 549,109 550,112 549,116 546,120 541,120 535,117 527,117 523,114 520,110 513,105 511,103 511,99 505,96 507,93 504,91 508,87 514,85 516,83 517,80 512,82 510,82 506,83 501,82 501,79 503,77 506,77 514,78 508,75 504,74 500,74 497,73 501,70 499,68 496,65 491,61 486,60 486,58 475,56 466,55 456,55 446,56 441,54 434,52 445,51 453,50 436,49 427,48 427,46 443,44 457,42 459,41 448,40 451,38 465,35 471,35 469,33 479,32 491,31 503,31 508,32 518,30 528,32 534,32 542,33 532,31 533,29 546,27 560,27 566,26 580,25 612,26Z";
const dxBands=[['当前频率',0],['80 m',3573000],['40 m',7074000],['30 m',10136000],['20 m',14074000],['17 m',18100000],['15 m',21074000],['12 m',24915000],['10 m',28074000]];
for(const [name,f] of dxBands)$('ftBand').add(new Option(name+(f?' · '+(f/1e6).toFixed(3):''),f));
const dxUTC=t=>new Date(t*1000).toISOString().slice(11,19);
const dxDate=t=>new Date(t*1000).toISOString().slice(0,10);
const dxFmt=(v,d=0)=>Number.isFinite(v)?(v>0?'+':'')+v.toFixed(d):'—';
const dxCall=s=>typeof s==="string"&&/^(?=.*\d)(?=.*[A-Z])[A-Z0-9/]{3,14}$/.test(s||'')&&!/^(RR73|R73|73)$/.test(s);
const dxGrid=s=>typeof s==='string'&&/^[A-R]{2}\d{2}([A-X]{2})?$/.test(s)&&s!=='RR73';
function locationFor(s){
 if(!dxGrid(s))return null;
 const c=i=>s.charCodeAt(i)-65;
 return [(c(0)*20+Number(s[2])*2-180)+(s.length===6?(c(4)+.5)/12:1),
 (c(1)*10+Number(s[3])-90)+(s.length===6?(c(5)+.5)/24:.5)];
}
function pathFor(a,b){
 if(!a||!b)return {};
 const rad=Math.PI/180,dl=(b[0]-a[0])*rad,x=a[1]*rad,y=b[1]*rad;
 const km=Math.round(6371*Math.acos(clamp(Math.sin(x)*Math.sin(y)+Math.cos(x)*Math.cos(y)*Math.cos(dl),-1,1)));
 const az=Math.round(Math.atan2(Math.sin(dl)*Math.cos(y),Math.cos(x)*Math.sin(y)-Math.sin(x)*Math.cos(y)*Math.cos(dl))/rad+360)%360;
 return {km,az:km?az:null};
}
function dxParse(row){
 const parts=row.text.toUpperCase().replace(/[<>]/g,'').trim().split(/\s+/);
 const cq=parts[0]==='CQ',i=cq&&!dxCall(parts[1])?2:1;
 const tx=(cq||dxCall(parts[0])||parts[0]==='QRZ'||parts[0]==='DE'||parts[0]==='...')&&dxCall(parts[i])?parts[i]:'';
 const grid=tx&&parts.length>i+1&&dxGrid(parts.at(-1))?parts.at(-1):'';
 const call=tx.split('/').sort((a,b)=>b.length-a.length)[0];
 const area=/^B[MU-VX]/.test(call)?'中国台湾':/^VR2/.test(call)?'中国香港':/^XX9/.test(call)?'中国澳门':
   regions[call.slice(0,2)]||regions[call[0]]||'';
 return {...row,tx,grid,area,cq,id:[row.utc,row.freq,row.hz,row.text].join('|')};
}
let dxLive=[],dxLog=[],dxView=[],dxTab='live',dxPick=null,dxTimer=0,dxEpoch=0,dxStamp='',dxSince=0,dxLast=null,dxBusy=0;
let dxHome=loadSetting('rxLocator',''),dxFav=new Set(loadSetting('dxStars',[]));
$('ftHome').value=dxHome;
const dxPin=document.createElement('div');dxPin.id='ftMark';dxPin.hidden=true;
dxPin.append(document.createElement('span'));active.el.append(dxPin);
function pinDX(){
 if(!dxPick||$('ftPanel').hidden||Math.abs(receiver.freq-dxPick.freq)>1){dxPin.hidden=true;return}
 const x=(dxPick.freq+dxPick.hz-active.left)/active.span;
 dxPin.hidden=x<0||x>1;
 dxPin.style.left=x*100+'%';dxPin.style.width=50/active.span*100+'%';
 dxPin.firstChild.textContent=(dxPick.tx||'FT8')+'  '+dxPick.hz+' Hz';
 dxPin.firstChild.style.right=x>.65?'0':'auto';
}
function openFT(on){
 $('ftPanel').hidden=!on;pressed($('ftOpen'),on);saveSetting('ftOpen',on);
 if(!on)$('scope').classList.remove('dxMax');
 $('ftSize').textContent=$('scope').classList.contains('dxMax')?'还原':'展开';
 clearTimeout(dxTimer);dxEpoch++;pinDX();
 if(on){renderDX();readFT(dxEpoch);if(dxTab!=='live')loadDX()}
}
function nodeDX(tag,txt,cl){
 const n=document.createElement(tag);if(txt!=null)n.textContent=txt;if(cl)n.className=cl;return n;
}
function pointDX(r,zoom){
 dxPick=r;
 if(zoom && receiver.freq===r.freq){
   $('scope').classList.remove('dxMax');$('ftSize').textContent='展开';
   view(Math.log2(fs/2/4000),r.freq+1500);
 }
 pinDX();renderDX(true);
}
function detailsDX(){
 const a=$('dxInfo');a.replaceChildren();
 const r=dxPick;
 if(!r){
    a.append(nodeDX('strong',new Set(dxView.map(r=>r.tx).filter(Boolean)).size+' 个呼号'),
      nodeDX('div','点击报文定位信号'),nodeDX('div',dxHome?'本站 '+dxHome:'填写本站网格可算距离和方位'));
    return;
 }
 const btn=(label,fn)=>{const el=nodeDX('button',label);el.onclick=fn;a.append(el)};
 a.append(nodeDX('strong',r.tx||'未识别发射台'),nodeDX('div',' '+[r.area,r.grid].filter(Boolean).join(' · ')),
 nodeDX('div',mhz(r.freq+r.hz)+' MHz · '+dxUTC(r.utc)),
 nodeDX('div','同步 '+r.sync+' · DT '+dxFmt(r.dt,2)+' s'));
 if(r.km!=null)a.append(nodeDX('div',r.km+' km · '+(r.az==null?'同网格':r.az+'°')));
 if(r.tx)btn(dxFav.has(r.tx)?'★ 已关注':'☆ 关注',()=>{dxFav.has(r.tx)?dxFav.delete(r.tx):dxFav.add(r.tx);saveSetting('dxStars',[...dxFav]);renderDX(true)});
 btn(receiver.freq===r.freq?'定位':'切台定位',()=>{
   if(receiver.freq!==r.freq)tune({freq:r.freq,mode:'USB',bw:3300});
   pointDX(r,true);
 });
 btn('取消',()=>{dxPick=null;pinDX();renderDX(true)});
}
function mapDX(){
 const g=$('routes');g.replaceChildren();
 const xy=([x,y])=>[(180+x)*4,(90-y)*4];
 const svg=(tag,attr)=>{const e=document.createElementNS('http://www.w3.org/2000/svg',tag);for(const k in attr)e.setAttribute(k,attr[k]);g.append(e);return e};
 const home=locationFor(dxHome);
 const points=new Map();
 for(const r of dxView)if(r.grid&&!points.has(r.grid))points.set(r.grid,r);
 if(dxPick?.grid&&dxView.some(r=>r.id===dxPick.id))points.set(dxPick.grid,dxPick);
 const rows=[...points.values()];
 if(home){
   const [x,y]=xy(home);
   for(const r of rows){
     const [u,v]=xy(locationFor(r.grid)),shift=Math.abs(u-x)>720?(x>u?1440:-1440):0;
     for(const off of shift?[0,-shift]:[0])svg('line',{x1:x+off,y1:y,x2:u+shift+off,y2:v,stroke:r.id===dxPick?.id?'#ffcb73':'#51c8ee','stroke-width':2,opacity:.65});
   }
   svg('circle',{cx:x,cy:y,r:11,fill:'#ffbf56'});
 }
 for(const r of rows){
    const [cx,cy]=xy(locationFor(r.grid));
    const point=svg('circle',{cx,cy,r:r.id===dxPick?.id?12:8,fill:r.id===dxPick?.id?'#fff2ac':'#56f2ce'});
    const title=document.createElementNS(point.namespaceURI,'title');title.textContent=r.tx+' '+r.grid;point.append(title);
    point.onclick=()=>pointDX(r,false);
 }
 $('mapNote').textContent=rows.length+' 个发射网格 · '+(home?'橙色为本站':'输入本站网格显示连线')+' · Natural Earth';
}
$('coast').setAttribute('d',worldPath);
function renderDX(keep=false){
 const list=$('ftList'),scroll=keep?list.scrollTop:0;
 const home=locationFor(dxHome),term=$('ftSearch').value.trim().toUpperCase();
 const on=id=>$(id).getAttribute('aria-pressed')==='true';
 const all=dxTab==='live'?dxLive.filter(r=>r.utc>dxSince):dxLog;
 const grids=new Map();
 for(const r of all)if(r.tx&&r.grid&&!grids.has(r.tx))grids.set(r.tx,r.grid);
 const seen=new Set();
 dxView=[];
 for(const row of all){
   const grid=row.grid||grids.get(row.tx)||'';
   const r={...row,grid,inferred:!row.grid&&!!grid,...pathFor(home,locationFor(grid))};
   if(on('onlyCQ')&&!r.cq||on('onlyFav')&&!dxFav.has(r.tx))continue;
   if(term&&!(r.text+' '+grid+' '+r.area+' '+mhz(r.freq)).toUpperCase().includes(term))continue;
   if(on('unique')&&r.tx&&seen.has(r.tx))continue;
   if(r.tx)seen.add(r.tx);dxView.push(r);
 }
 const sort=$('sortFT').value;
 if(sort!=='recent')dxView.sort((a,b)=>sort==='hz'?a.hz-b.hz:(b[sort]??-999)-(a[sort]??-999));
 if(dxPick)dxPick=dxView.find(r=>r.id===dxPick.id)||null;
 pinDX();
 document.querySelectorAll('[data-tab]').forEach(b=>pressed(b,b.dataset.tab===dxTab));
 $('ftClear').hidden=dxTab!=='live';
 $('ftCopy').disabled=$('csvFT').disabled=!dxView.length;
 $('ftStats').textContent=dxView.length+' 条 · '+seen.size+' 台 · '+new Set(dxView.map(r=>r.area).filter(Boolean)).size+' 地区';
 detailsDX();
 list.hidden=dxTab==='map';$('mapFT').hidden=!list.hidden;
 if(list.hidden){mapDX();return}
 list.replaceChildren();
 const table=nodeDX('table'),head=table.createTHead().insertRow();
 for(const label of ['UTC','MHz','SNR','DT','Hz','报文','地区','网格','km','方位']){
   const th=nodeDX('th',label);th.title=({SNR:'本机估算 dB，参考带宽 2500 Hz',DT:'相对标准起始的时间差估计，秒',MHz:'拨盘频率',Hz:'音频偏移',地区:'按发射呼号前缀推断',网格:'* 表示采用同一呼号最近报告的网格'})[label]||label;head.append(th);
 }
 const body=table.createTBody();let n=0;
 function more(){
   const limit=Math.min(n+150,dxView.length);
   while(n<limit){
     const r=dxView[n++],tr=body.insertRow();
     tr.className=(r.cq?'cq ':'')+(dxPick?.id===r.id?'picked':'');
     tr.title=dxDate(r.utc)+' UTC · '+(r.tx||'—')+' · 同步 '+r.sync+(r.inferred?' · 使用最近网格':'');
     tr.tabIndex=0;
     tr.onclick=()=>pointDX(r,true);
     tr.onkeydown=e=>{if(e.key==='Enter'){e.preventDefault();tr.click()}};
     const vals=[dxUTC(r.utc),(r.freq/1e6).toFixed(3),dxFmt(r.snr),dxFmt(r.dt,2),r.hz,
       (dxFav.has(r.tx)?'★ ':'')+r.text,r.area||'—',(r.grid||'—')+(r.inferred?'*':''),r.km??'—',r.az==null?'—':r.az+'°'];
     for(const v of vals)tr.insertCell().textContent=v;
     if(dxFav.has(r.tx))tr.cells[5].className='starred';
   }
 }
 more();list.append(table);
 list.onscroll=()=>{if(list.scrollHeight-list.scrollTop-list.clientHeight<160&&n<dxView.length)more()};
 if(!n)list.append(nodeDX('div',all.length?'没有匹配的报文':'等待有效报文 · 保持同一频率至少一个完整时隙','dxEmpty'));
 while(n<dxView.length&&list.scrollHeight<scroll+list.clientHeight)more();
 list.scrollTop=scroll;
}
async function loadDX(){
 const id=++dxBusy,buf=[];
 try{
   while(buf.length<5000){
     const rows=await getJSON('/api/ft8log?offset='+buf.length);
     if(id!==dxBusy||dxTab==='live')return;
     buf.push(...rows);
     if(rows.length<250)break;
   }
   dxLog=buf.map(dxParse);renderDX(true);
 }catch{notify('日志读取失败')}
}
async function readFT(epoch){
 try{
  const s=await getJSON('/api/ft8');
  if(document.activeElement!==$('ftDepth'))$('ftDepth').value=s.deep?'1':'0';
  if(epoch!==dxEpoch)return;
  const left=15-s.now%15;
  $('ftClock').textContent=dxUTC(s.now)+' UTC · '+Math.ceil(left)+'s';
  $('ftBar').firstElementChild.style.width=(100-left/15*100)+'%';
  const r=s.last;
  $('ftState').textContent=s.phase==='missing'?'解码器未就绪':s.phase==='usb'?'选择频段后点「接收 USB」 · 请关闭内部自测':
    (s.freq/1e6).toFixed(4)+' MHz · '+(s.phase==='waiting'?'等待下个时隙':'接收中')+
    (r.utc?' · '+dxUTC(r.utc)+(r.error?' 失败':' 解出 '+r.count+' 条 · '+r.ms+' ms · '+(r.deep?'弱信号':'标准')+
      (r.attempts!=null?' · 尝试 '+r.attempts+'/'+r.found+' · 补解 '+r.extra+(r.limited?' · 达时限':''):'')):' · 每 15 秒解码')+(s.log_error?' · 存盘异常':'');
  const stamp=JSON.stringify(s.rows);
  if(stamp!==dxStamp){
    dxStamp=stamp;dxLive=s.rows.map(dxParse);
    if(dxTab==='live')renderDX(true);else loadDX();
  }
 }catch{if(epoch===dxEpoch)$('ftState').textContent='等待板卡连接'}
 finally{if(epoch===dxEpoch)dxTimer=setTimeout(()=>readFT(epoch),1000)}
}
$('ftOpen').onclick=()=>openFT($('ftPanel').hidden);
$('ftClose').onclick=()=>openFT(false);
$('ftSize').onclick=()=>{$('ftSize').textContent=$('scope').classList.toggle('dxMax')?'还原':'展开'};
$('ftTune').onclick=()=>{
 const freq=Number($('ftBand').value)||receiver.freq;
 dxPick=null;pinDX();tune({freq,mode:'USB',bw:3300});
 view(Math.log2(fs/2/5000),freq+1500);
 $('scope').classList.remove('dxMax');$('ftSize').textContent='展开';
};
document.querySelectorAll('[data-tab]').forEach(b=>b.onclick=()=>{
 dxTab=b.dataset.tab;dxBusy++;renderDX();if(dxTab!=='live')loadDX();
});
for(const k of ['onlyCQ','unique','onlyFav'])$(k).onclick=()=>{
 pressed($(k),$(k).getAttribute('aria-pressed')!=='true');renderDX();
};
$('ftSearch').oninput=()=>renderDX();
$('sortFT').onchange=()=>renderDX();
$('ftHome').onkeydown=e=>{if(e.key==='Enter')e.target.blur()};
$('ftHome').onchange=e=>{
 const s=e.target.value.trim().toUpperCase();e.target.value=s;
 const valid=!s||dxGrid(s);
 e.target.setAttribute('aria-invalid',String(!valid));
 if(!valid){notify('网格格式示例 FN42 或 FN42AB');return}
 dxHome=s;saveSetting('rxLocator',s);renderDX(true);
};
$('ftClear').onclick=()=>{dxSince=dxLive[0]?.utc||dxSince;renderDX()};
function dxExport(){
 return dxView.map(r=>[dxDate(r.utc),dxUTC(r.utc),r.freq,r.hz,r.snr,r.dt,r.sync,r.tx,r.area,r.grid,r.inferred?'recent':'',r.km,r.az,r.text]);
}
$('csvFT').onclick=()=>{
 const escape=v=>{let s=String(v??'');if(typeof v==='string'&&/^[=+@-]/.test(s))s="'"+s;return '"'+s.replaceAll('"','""')+'"'};
 const text='\ufeffDate,UTC,Dial_Hz,Audio_Hz,SNR_dB_est,DT_s,Sync,TX,Region,Grid,GridSource,Distance_km,Bearing_deg,Message\r\n'+dxExport().map(r=>r.map(escape).join(',')).join('\r\n');
 const a=nodeDX('a');a.href=URL.createObjectURL(new Blob([text],{type:'text/csv;charset=utf-8'}));a.download='FT8-'+dxDate(Date.now()/1000)+'.csv';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),5000);
};
$('ftCopy').onclick=async()=>{
 const text=dxExport().map(r=>r.join('\t')).join('\n');
 try{
  if(navigator.clipboard)await navigator.clipboard.writeText(text);
  else{const area=nodeDX('textarea');area.value=text;document.body.append(area);area.select();const ok=document.execCommand('copy');area.remove();if(!ok)throw Error()}
  notify('已复制 '+dxView.length+' 条');
 }catch{notify('无法自动复制，请使用 CSV 导出')}
};
const handle=$('ftHandle');
handle.onpointerdown=e=>handle.setPointerCapture(e.pointerId);
handle.onpointermove=e=>{
 if(!handle.hasPointerCapture(e.pointerId))return;
 const r=$('scope').getBoundingClientRect();
 $('ftPanel').style.setProperty('--ftHeight',clamp(r.bottom-e.clientY,Math.min(215,r.height*.58),r.height*.8)+'px');
};
handle.ondblclick=()=>$('ftPanel').style.removeProperty('--ftHeight');
openFT(loadSetting("ftOpen",true));

poll();
</script>
</body>
</html>"""


# ----------------------------------------------------------------------
# 7. HTTP Server Handler
# ----------------------------------------------------------------------
class WebSDRHandler(BaseHTTPRequestHandler):
    protocol_version="HTTP/1.1"
    disable_nagle_algorithm = True
    timeout=10
    def log_message(self, fmt, *args):
        pass

    def _send_json(self, obj):
        body = json.dumps(obj).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        parsed = urlparse(self.path)
        path = parsed.path

        if path == "/api/health":
            health = monitor.status()
            with state_lock:
                health["meter"] = state["meter"]
                health["notch_hz"] = state["notch_hz"]
            if health["stale"] or health["reader_idle"]:
                health.update(meter=empty_meter("unavailable"),notch_hz=None)
            self._send_json(health)
            return
        if path == "/api/ft8log":
            try: offset=int(parse_qs(parsed.query).get("offset",["0"])[0])
            except ValueError:
                self.send_error(400)
                return
            self._send_json(ft8.page(max(0,min(5000,offset))))
            return
        if path == "/api/ft8":
            self._send_json(ft8.status())
            return
        if path == "/api/line":
            q=parse_qs(parsed.query)
            k=q.get("kind",["rf"])[0]
            if k not in ("rf","iq","ddc"):
                self.send_error(400)
                return
            after=q.get("after",[""])[0]
            with line_cv:
                if k=="ddc" and "center" in q:
                    try:
                        center,exp,g=[int(q[name][0]) for name in ("center","exp","gain")]
                        if not (3<=exp<=7 and 0<=g<=10 and 0<=center<=math.ceil(clock_hz()/2)): raise ValueError()
                    except (KeyError,ValueError):
                        self.send_error(400)
                        return
                    k=(center,exp,g)
                    if k not in windows and len(windows)>=8:
                        old=windows.popitem(last=False)[0]
                        lines.pop(old,None)
                    windows[k]=time.monotonic()+.40
                else:
                    demand[k]=time.monotonic()+.6
                    if k=="ddc":demand["legacy"]=time.monotonic()+.8
                line_cv.wait_for(lambda: k in lines and str(lines[k][0])!=after,timeout=.65)
                item=lines.get(k)
            if item is None or str(item[0])==after:
                self.send_response(204)
                self.end_headers()
                return
            seq,rev,center,width,clip,buf=item
            with state_lock:
                s=dict(state)
            with wb_lock:
                wb=latest_wb
            header=struct.pack("<IIfffIfIII",seq,rev,center,width,s["s_db"],s["clip"],wb.get("std",0),wb.get("otr",0),s.get("reader_lost",0),clip)
            self.send_response(200)
            self.send_header("Content-Type","application/octet-stream")
            self.send_header("Cache-Control","no-store")
            self.send_header("Content-Length",str(len(header)+len(buf)))
            self.end_headers()
            self.wfile.write(header+buf)
            return
        if path == "/api/frame":
            demand["legacy"]=time.monotonic()+.8
            with wb_lock:
                wb_d = latest_wb
            with zoom_lock:
                zm_d = latest_zoom
            frame = {"wb": wb_d, "zm": zm_d}
            if scan_available and "ddc" in parse_qs(parsed.query):
                with scan_lock:
                    frame["scan"] = scan_last
                    frame["scan_config"] = dict(scan_config)
            if "compact" in parse_qs(parsed.query):
                for key in ("wb","zm","scan"):
                    if key in frame and frame[key].get("bins"):
                        bins = np.rint(np.asarray(frame[key]["bins"])*10).astype(np.int16)
                        frame[key] = dict(frame[key], bins=bins.tolist())
            self._send_json(frame)

        elif path == "/api/spectrum":
            try:
                self._send_json(scan_update(parse_qs(parsed.query)))
            except (ValueError, OverflowError):
                self.send_error(400, "Invalid spectrum parameters")

        elif path == "/api/state":
            with state_lock:
                out = dict(state)
            health = monitor.status()
            if health["stale"] or health["reader_idle"]:
                out.update(meter=empty_meter("unavailable"),notch_hz=None)
            out["health"] = health
            out["iq_lost"] = health.get("runtime_lost") if health["ready"] and not health["stale"] else None
            out["reader_lost"] = health.get("reader_lost")
            out["spectrum"] = scan_update({})
            out["fs_mhz"] = clock_hz() / 1e6
            out["fs_iq"] = clock_hz() / CIC_DECIM
            out["fs_aud"] = round(FS_AUD, 2)
            self._send_json(out)

        elif path == "/api/tune":
            qs = parse_qs(parsed.query,keep_blank_values=True)
            if (("ft_deep" in qs and qs["ft_deep"] not in (["0"],["1"]))
                    or ("nr" in qs and qs["nr"] not in (["0"],["1"],["2"]))
                    or ("anf" in qs and qs["anf"] not in (["0"],["1"]))):
                self.send_error(400, "Invalid audio controls")
                return
            qs = parse_qs(parsed.query)
            if (any(k in qs and qs[k] not in (["0"],["1"]) for k in ("nb","auto_gain","deep","nb_wide"))
                    or ("nb_sens" in qs and qs["nb_sens"] not in (["0"],["1"],["2"],["3"]))):
                self.send_error(400, "Invalid receiver options")
                return
            rebuild_fir = False
            re_hw = False
            try:
                ppm = parse_ppm(qs["ppm"][0]) if "ppm" in qs else None
            except ValueError:
                self.send_error(400, "Invalid ppm")
                return
            with state_lock:
                if ppm is not None and ppm != state["ppm"]:
                    try:
                        save_ppm(ppm)
                    except OSError:
                        self.send_error(500, "Unable to save calibration")
                        return
                    state["ppm"] = ppm
                    re_hw = True
                if "ft_deep" in qs:
                    ft8.deep = qs["ft_deep"][0]=="1"
                for option in ("nr","anf"):
                    if option in qs:
                        state[option] = int(qs[option][0])
                        state["notch_hz"] = None
                if "nb_sens" in qs:
                    state["nb_sens"] = int(qs["nb_sens"][0])
                    re_hw = True
                for option in ("test","bypass","nb","auto_gain","nb_wide","deep"):
                    if option in qs and qs[option][0] in ("0","1"):
                        state[option] = int(qs[option][0])
                        re_hw = True
                if "freq" in qs:
                    state["freq_hz"] = max(10000.0, min(clock_hz() * 0.499, float(qs["freq"][0])))
                    re_hw = True
                if "mode" in qs:
                    m = qs["mode"][0].upper()
                    if m in MODE_DEFAULTS:
                        state["mode"] = m
                        if "bw" not in qs:
                            state["bw"] = MODE_DEFAULTS[m]["bw"]
                        rebuild_fir = True
                if "bw" in qs:
                    state["bw"] = max(200.0, min(FS_IQ * 0.11, float(qs["bw"][0])))
                    rebuild_fir = True
                if "gain" in qs:
                    state["ddc_gain"] = max(1, min(12, int(qs["gain"][0])))
                    re_hw = True
                if "squelch" in qs:
                    state["squelch"] = float(qs["squelch"][0])
                if re_hw or rebuild_fir:
                    state.update(meter=empty_meter(),notch_hz=None)
                out = dict(state)

            if re_hw:
                apply_hardware_tune()
                scan_update({})
            if rebuild_fir:
                new_h = design_complex_fir(out["mode"], out["bw"], FS_IQ)
                with fir_lock:
                    global fir_taps_rev
                    fir_taps_rev = new_h
            self._send_json(out)

        elif path == "/api/audio":
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.send_header("X-Audio-Rate", f"{FS_AUD:.2f}")
            self.end_headers()
            q = queue.Queue(maxsize=24)
            with clients_lock:
                audio_clients.append(q)
            try:
                while True:
                    pcm = q.get(timeout=5.0)
                    self.wfile.write(pcm)
                    self.wfile.flush()
            except Exception:
                pass
            finally:
                with clients_lock:
                    if q in audio_clients:
                        audio_clients.remove(q)

        else:
            body = HTML.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)


threading.Thread(target=dsp_worker, daemon=True).start()
threading.Thread(target=wb_worker, daemon=True).start()
if scan_available:
    threading.Thread(target=spectrum_worker, daemon=True).start()
print("[4/4] Full WebSDR ready -> Open http://<board-ip>:8080 in your browser!")
ThreadedHTTPServer(("0.0.0.0", 8080), WebSDRHandler).serve_forever()
