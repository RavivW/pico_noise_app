#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
PicoScope noise-measurement application
=======================================
Scope : PicoScope 4262 / 4264 class (2 ch, 16 bit, 5 MHz)  - driver ps4000 or ps4000a
Stage 1: amplifier gain-vs-frequency calibration (sine sweep, CH1 = after amp, CH2 = direct)
Stage 2: noise density measurement (auto range + offset, 10 consecutive measurements)
Stage 3: analysis (display, average / gain, band noise with excluded frequencies)

Requirements:  pip install numpy scipy matplotlib picosdk
Run         :  python pico_noise_app.py            (GUI)
               python pico_noise_app.py --selftest (headless simulation test)

The signal source is a pluggable "generator".  Today: the scope's built-in generator
(limited to 20 kHz on a 4262).  Later: add a class derived from GeneratorBase
(e.g. an AD9833 / DDS card on a serial port) and select it in the GUI.
"""
import os
import sys
import math
import time
import glob
import queue
import ctypes
import datetime
import threading
import importlib
from dataclasses import dataclass, field, asdict

import numpy as np
import scipy.signal as sps
import scipy.fft as spfft

# ----------------------------------------------------------------------------------
# Constants / helpers
# ----------------------------------------------------------------------------------
RANGES_V = [0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0]   # enum index == driver range code
CAL_FILE = "calibration_gain.txt"
AVG_FILE = "noise_average_input_referred.txt"
AVG_GND_FILE = "noise_average_input_referred_minus_GND.txt"
KIND_SIGNAL = "Signal noise"
KIND_GND = "GND NOISE (input shorted)"
GND_NONE = "(none)"


def range_label(i):
    v = RANGES_V[i]
    return f"+-{v*1000:g} mV" if v < 1 else f"+-{v:g} V"


def pick_range(peak, fill=0.9):
    """smallest range index whose fill*range >= peak"""
    for i, r in enumerate(RANGES_V):
        if peak <= fill * r:
            return i
    return len(RANGES_V) - 1


class StopRequested(Exception):
    pass


class ScopeError(Exception):
    pass


class CalibrationAbort(Exception):
    """Calibration stopped because the data can no longer be trusted."""


@dataclass
class Capture:
    dt: float
    data: dict                      # ch -> float32 volts (input referred, offset removed)
    clipped: dict                   # ch -> bool

    @property
    def fs(self):
        return 1.0 / self.dt


# ----------------------------------------------------------------------------------
# Generators (pluggable)
# ----------------------------------------------------------------------------------
class GeneratorBase:
    """set_sine() returns the frequency actually produced (a DDS cannot hit every frequency);
    limits(f) -> (min, max) achievable peak-to-peak amplitude at the point where CH2/amplifier are fed;
    snap(f, pp) -> nearest achievable amplitude;  min_settle_s -> settling time needed after a change."""
    name = "base"
    f_min = 0.1
    f_max = 20e3
    min_settle_s = 0.0

    def set_sine(self, f, pp_v):
        raise NotImplementedError

    def off(self):
        raise NotImplementedError

    def limits(self, f):
        return 0.0, float("inf")

    def snap(self, f, pp_v):
        return pp_v

    def close(self):
        pass


class SerialDDSGenerator(GeneratorBase):
    """AD9833 + MCP41010 card behind an ESP32/RP2040 USB-serial bridge (see ad9833_card.ino).

    Amplitude model: AD9833 ~v_full Vpp -> coupling capacitor + 10 kOhm pot path (high-pass fc_hp)
    -> MCP41010 wiper (code/256).  Only the *shape* of the model matters: the calibration measures
    the real level from CH2.  The card runs at 3.3 V; v_full is approximate."""
    name = "AD9833 + MCP41010 card (serial)"
    f_min = 0.09
    f_max = 1e6
    min_settle_s = 5.0            # 10 kOhm * 100 uF = 1 s time constant -> 5 tau

    def __init__(self, port="COM3", baud=115200, v_full=0.6, fc_hp=0.16, serial_obj=None):
        self.v_full, self.fc_hp = v_full, fc_hp
        if serial_obj is None:
            import serial                      # pip install pyserial
            serial_obj = serial.Serial(port, baud, timeout=3)
            time.sleep(1.5)                    # ESP32/RP2040 may reset when the port opens
            serial_obj.reset_input_buffer()
        self.ser = serial_obj
        idn = self._cmd("*IDN?")
        if "AD9833" not in idn:
            raise ScopeError(f"Unexpected reply from card: {idn!r}")
        self.idn = idn
        self.f_actual = None
        self.code = 0

    def _cmd(self, text):
        self.ser.write((text + "\n").encode())
        line = self.ser.readline().decode(errors="replace").strip()
        if not line:
            raise ScopeError(f"No reply from card to '{text}'")
        if line.startswith("ERR"):
            raise ScopeError(f"Card error for '{text}': {line}")
        return line

    def vfull(self, f):
        return self.v_full / math.sqrt(1.0 + (self.fc_hp / max(f, 1e-6)) ** 2)

    def _code(self, f, pp_v):
        return int(np.clip(round(256.0 * pp_v / self.vfull(f)), 1, 255))

    def limits(self, f):
        v = self.vfull(f)
        return v / 256.0, v * 255.0 / 256.0

    def snap(self, f, pp_v):
        return self._code(f, pp_v) * self.vfull(f) / 256.0

    def set_sine(self, f, pp_v):
        code = self._code(f, pp_v)
        parts = self._cmd(f"SET {f:.6f} {code}").split()      # "OK <f_actual> <code>"
        self.f_actual, self.code = float(parts[1]), int(parts[2])
        return self.f_actual

    def off(self):
        self._cmd("OFF")

    def close(self):
        try:
            self.off()
            self.ser.close()
        except Exception:
            pass


class AD9850Generator(GeneratorBase):
    """AD9850 DDS module (125 MHz clock) behind an ESP32/RP2040 USB-serial bridge (see ad9850_card.ino).

    The amplitude cannot be changed: the level at the split point (CH2 / amplifier input) is fixed by the
    module output and the external attenuator that the user chooses for each amplifier.  v_fixed is that
    level (Vpp) and is only used to pick the first input ranges - the calibration measures the true level on CH2."""
    name = "AD9850 module (serial, fixed amplitude)"
    f_min = 0.03
    f_max = 5e6
    min_settle_s = 0.5

    def __init__(self, port="COM3", baud=115200, v_fixed=0.001, serial_obj=None):
        self.v_fixed = float(v_fixed)
        if serial_obj is None:
            import serial                      # pip install pyserial
            serial_obj = serial.Serial(port, baud, timeout=3)
            time.sleep(1.5)
            serial_obj.reset_input_buffer()
        self.ser = serial_obj
        idn = self._cmd("*IDN?")
        if "AD9850" not in idn:
            raise ScopeError(f"Unexpected reply from module: {idn!r}")
        self.idn = idn
        self.f_actual = None

    def _cmd(self, text):
        self.ser.write((text + "\n").encode())
        line = self.ser.readline().decode(errors="replace").strip()
        if not line:
            raise ScopeError(f"No reply from module to '{text}'")
        if line.startswith("ERR"):
            raise ScopeError(f"Module error for '{text}': {line}")
        return line

    def limits(self, f):
        return self.v_fixed, self.v_fixed

    def snap(self, f, pp_v):
        return self.v_fixed

    def set_sine(self, f, pp_v):
        self.f_actual = float(self._cmd(f"SET {f:.6f}").split()[1])      # "OK <f_actual>"
        return self.f_actual

    def off(self):
        self._cmd("OFF")

    def close(self):
        try:
            self.off()
            self.ser.close()
        except Exception:
            pass


# ----------------------------------------------------------------------------------
# Scope drivers
# ----------------------------------------------------------------------------------
class ScopeBase:
    is_sim = False
    has_offset = False
    fs_max = 10e6
    max_adc = 32767
    fam = "base"

    def open(self): ...
    def close(self): ...
    def capture(self, chans, fs, n, stop=None) -> Capture: ...
    def max_n(self, chans, fs) -> int: ...
    def offset_limits(self, r): return (0.0, 0.0)
    def generator(self) -> GeneratorBase: ...


class ScopeSigGen(GeneratorBase):
    """The scope's built-in generator (sine)."""
    def __init__(self, scope, f_max):
        self.scope = scope
        self.f_max = f_max
        self.name = f"Scope built-in generator (max {f_max/1e3:g} kHz)"

    def set_sine(self, f, pp_v):
        self.scope.siggen(f, pp_v)
        return f

    def off(self):
        self.scope.siggen(1000.0, 0.0)


class PicoScope(ScopeBase):
    """ps4000 (PicoScope 4262) and ps4000a families through picosdk wrappers."""

    def __init__(self, family="auto"):
        self.family_req = family
        self.p = None          # "ps4000" / "ps4000a"
        self.ps = None
        self.h = ctypes.c_int16(0)
        self._tb = {}
        self.model = "?"

    # ---- low level
    def _fn(self, name):
        return getattr(self.ps, self.p + name)

    def _chk(self, st, what):
        if st != 0:
            raise ScopeError(f"{self.p}{what} failed, status 0x{st:X}")

    def open(self):
        fams = ["ps4000", "ps4000a"] if self.family_req == "auto" else [self.family_req]
        errs = []
        for fam in fams:
            try:
                mod = importlib.import_module("picosdk." + fam)
                ps = getattr(mod, fam)
                h = ctypes.c_int16(0)
                if fam == "ps4000a":
                    st = ps.ps4000aOpenUnit(ctypes.byref(h), None)
                    if st in (0x11A, 0x11E):          # power supply not connected / USB3 port
                        st = ps.ps4000aChangePowerSource(h, st)
                else:
                    st = ps.ps4000OpenUnit(ctypes.byref(h))
                if st != 0 or h.value <= 0:
                    errs.append(f"{fam}: OpenUnit status 0x{st:X}, handle {h.value}")
                    continue
                self.p, self.ps, self.h = fam, ps, h
                break
            except Exception as e:      # noqa
                errs.append(f"{fam}: {e}")
        if self.p is None:
            raise ScopeError("Cannot open scope:\n  " + "\n  ".join(errs))
        self.fam = self.p
        self.has_offset = (self.p == "ps4000a")
        self.max_adc = 32767
        if self.p == "ps4000a":
            v = ctypes.c_int16()
            if self._fn("MaximumValue")(self.h, ctypes.byref(v)) == 0:
                self.max_adc = v.value
        # fastest valid timebase -> fs_max
        self._set_channels({0: (6, 0.0)})
        for tb in range(0, 64):
            info = self._tb_info(tb, 1000)
            if info:
                self.fs_max = 1.0 / info[0]
                break
        # generator limit (4262: 20 kHz per ps4000Api.h MAX_SIG_GEN_FREQ_4262)
        self.sg_fmax = 20e3 if self.p == "ps4000" else 1e6

    def close(self):
        try:
            self.siggen(1000.0, 0.0)
        except Exception:
            pass
        try:
            self._fn("Stop")(self.h)
            self._fn("CloseUnit")(self.h)
        except Exception:
            pass

    def generator(self):
        return ScopeSigGen(self, self.sg_fmax)

    # ---- generator
    def siggen(self, f, pp_v):
        off_uv, pp_uv = 0, int(round(pp_v * 1e6))
        if self.p == "ps4000a" and hasattr(self.ps, "ps4000aSetSigGenBuiltInV2"):
            fn = self.ps.ps4000aSetSigGenBuiltInV2
        else:
            fn = self._fn("SetSigGenBuiltIn")
        # waveType 0 = sine, sweepType 0 = up, operation 0 = off, shots/sweeps 0 = continuous, no trigger
        st = fn(self.h, off_uv, pp_uv, 0, float(f), float(f), 0.0, 0.0, 0, 0, 0, 0, 0, 0, 0)
        self._chk(st, "SetSigGenBuiltIn")

    # ---- channels / timebase
    def _set_channels(self, chans):
        for ch in (0, 1):
            if ch in chans:
                r, off = chans[ch]
                if self.p == "ps4000a":
                    st = self._fn("SetChannel")(self.h, ch, 1, 1, int(r), ctypes.c_float(off))
                else:
                    st = self._fn("SetChannel")(self.h, ch, 1, 1, int(r))     # DC coupling
            else:
                if self.p == "ps4000a":
                    st = self._fn("SetChannel")(self.h, ch, 0, 1, 6, ctypes.c_float(0.0))
                else:
                    st = self._fn("SetChannel")(self.h, ch, 0, 1, 6)
            self._chk(st, "SetChannel")

    def offset_limits(self, r):
        if self.p != "ps4000a":
            return (0.0, 0.0)
        mx, mn = ctypes.c_float(), ctypes.c_float()
        if self._fn("GetAnalogueOffset")(self.h, int(r), 1, ctypes.byref(mx), ctypes.byref(mn)) != 0:
            return (0.0, 0.0)
        return (mn.value, mx.value)

    def _tb_info(self, tb, n):
        dt, mx = ctypes.c_float(), ctypes.c_int32()
        if self.p == "ps4000a":
            st = self._fn("GetTimebase2")(self.h, tb, n, ctypes.byref(dt), ctypes.byref(mx), 0)
        else:
            st = self._fn("GetTimebase2")(self.h, tb, n, ctypes.byref(dt), 0, ctypes.byref(mx), 0)
        if st != 0:
            return None
        return dt.value * 1e-9, mx.value

    def _find_tb(self, fs):
        """largest sample interval <= 1/fs (i.e. sample rate >= fs, nearest)"""
        key = round(fs)
        if key in self._tb:
            return self._tb[key]
        dt_t = 1.0 / fs
        first = None
        for tb in range(0, 64):
            info = self._tb_info(tb, 1000)
            if info:
                first = tb
                break
        if first is None:
            raise ScopeError("no valid timebase")
        lo, dt_lo = first, self._tb_info(first, 1000)[0]
        if dt_lo > dt_t:
            res = (lo, dt_lo)
        else:
            hi, step = lo + 1, 1
            while True:
                info = self._tb_info(hi, 1000)
                if info is None or info[0] > dt_t:
                    break
                lo, dt_lo = hi, info[0]
                step *= 2
                hi = lo + step
                if hi > 2 ** 31:
                    break
            while hi - lo > 1:
                mid = (lo + hi) // 2
                info = self._tb_info(mid, 1000)
                if info is not None and info[0] <= dt_t:
                    lo, dt_lo = mid, info[0]
                else:
                    hi = mid
            res = (lo, dt_lo)
        self._tb[key] = res
        return res

    def max_n(self, chans, fs):
        self._set_channels(chans)
        tb, dt = self._find_tb(fs)
        info = self._tb_info(tb, 1000)
        return info[1] if info else 0

    # ---- capture
    def capture(self, chans, fs, n, stop=None):
        self._set_channels(chans)
        tb, dt = self._find_tb(fs)
        mx = self._tb_info(tb, 1000)[1]
        if n > mx:
            raise ScopeError(f"Requested {n} samples > scope memory {mx} at this rate")
        tid = ctypes.c_int32()
        if self.p == "ps4000a":
            st = self._fn("RunBlock")(self.h, 0, n, tb, ctypes.byref(tid), 0, None, None)
        else:
            st = self._fn("RunBlock")(self.h, 0, n, tb, 0, ctypes.byref(tid), 0, None, None)
        self._chk(st, "RunBlock")
        ready = ctypes.c_int16(0)
        t0 = time.time()
        limit = n * dt + 10.0
        while not ready.value:
            self._fn("IsReady")(self.h, ctypes.byref(ready))
            if stop is not None and stop.is_set():
                self._fn("Stop")(self.h)
                raise StopRequested()
            if time.time() - t0 > limit:
                self._fn("Stop")(self.h)
                raise ScopeError("Capture timeout")
            time.sleep(0.005 if n * dt < 1 else 0.05)
        bufs = {}
        for ch in chans:
            b = (ctypes.c_int16 * n)()
            bufs[ch] = b
            if self.p == "ps4000a":
                st = self._fn("SetDataBuffer")(self.h, ch, ctypes.byref(b), n, 0, 0)
            else:
                st = self._fn("SetDataBuffer")(self.h, ch, ctypes.byref(b), n)
            self._chk(st, "SetDataBuffer")
        got = ctypes.c_uint32(n)
        ovf = ctypes.c_int16(0)
        st = self._fn("GetValues")(self.h, 0, ctypes.byref(got), 1, 0, 0, ctypes.byref(ovf))
        self._chk(st, "GetValues")
        self._fn("Stop")(self.h)
        data, clipped = {}, {}
        for ch, (r, off) in chans.items():
            adc = np.frombuffer(bufs[ch], dtype=np.int16)[:got.value]
            v = adc.astype(np.float32) * np.float32(RANGES_V[r] / self.max_adc) - np.float32(off)
            data[ch] = v
            clipped[ch] = bool(ovf.value & (1 << ch)) or int(np.abs(adc).max()) >= int(0.998 * self.max_adc)
        return Capture(dt, data, clipped)


# ----------------------------------------------------------------------------------
# Simulation (for testing without hardware)
# ----------------------------------------------------------------------------------
class SimGenerator(GeneratorBase):
    name = "Simulated generator"
    f_max = 1e6

    def __init__(self, sim):
        self.sim = sim

    def set_sine(self, f, pp_v):
        self.sim.gen_f, self.sim.gen_pp = f, pp_v
        return f

    def off(self):
        self.sim.gen_pp = 0.0


class SimScope(ScopeBase):
    """Fake scope + amplifier (gain 3000, BW 1 MHz, en = 5 nV/rtHz, 1/f corner 20 Hz, 50 Hz hum)."""
    is_sim = True
    fam = "simulation"

    def __init__(self, offset_capable=True):
        self.has_offset = offset_capable
        self.G0, self.fbw = 3000.0, 1e6
        self.en_w, self.f_c = 5e-9, 20.0
        self.hum_in = 0.3e-6
        self.dc_out = 0.040
        self.scope_asd = 30e-9
        self.gen_f, self.gen_pp = 1000.0, 0.0
        self.att = 1.0                     # external divider between generator and the split point
        self.shorted = False               # True = input shorted (GND NOISE): only the amplifier's own noise remains
        self.setup_en = 0.0                # extra noise of the set-up (V/rtHz at the input) present in every measurement
        self.rng = np.random.default_rng(1)
        self.mem = 16_000_000

    def open(self): pass
    def close(self): pass
    def generator(self): return SimGenerator(self)

    def H(self, f):
        return self.G0 / (1 + 1j * np.asarray(f) / self.fbw)

    def true_input_asd(self, f):
        f = np.asarray(f, float)
        return self.en_w * np.sqrt(1 + self.f_c / np.maximum(f, 1e-9))

    def _dt(self, fs):
        return max(1e-7, math.floor(1.0 / fs / 1e-8) * 1e-8)

    def offset_limits(self, r):
        return (-1.0, 1.0) if self.has_offset else (0.0, 0.0)

    def max_n(self, chans, fs):
        return self.mem // (1 if len(chans) == 1 else 2)

    def _synth(self, n, fs, psd_fn):
        f = np.fft.rfftfreq(n, 1.0 / fs)
        S = psd_fn(f)
        S[0] = 0.0
        sc = np.sqrt(S * fs * n / 4.0).astype(np.float32)
        X = (self.rng.standard_normal(len(f), dtype=np.float32) +
             1j * self.rng.standard_normal(len(f), dtype=np.float32)) * sc
        return spfft.irfft(X, n=n, workers=-1).astype(np.float32)

    def capture(self, chans, fs, n, stop=None):
        dt = self._dt(fs)
        fs = 1.0 / dt
        if n > self.max_n(chans, fs):
            raise ScopeError("Requested samples exceed (simulated) scope memory")
        cal_mode = self.gen_pp > 0
        t = None
        data, clipped = {}, {}
        for ch, (r, off) in chans.items():
            if ch == 0:                                   # CH1: through the amplifier
                def psd(f):
                    return ((self.true_input_asd(f) ** 2 * (1.0 if not self.shorted else 0.0) + self.setup_en ** 2)
                            * np.abs(self.H(f)) ** 2 + self.scope_asd ** 2)
                v = self._synth(n, fs, psd)
                if cal_mode:
                    t = np.arange(n) * dt
                    h = self.H(self.gen_f)
                    v += (0.5 * self.gen_pp / self.att * abs(h) * np.sin(2 * np.pi * self.gen_f * t + np.angle(h) + 0.3)).astype(np.float32)
                elif not self.shorted:
                    t = np.arange(n) * dt
                    for k in (1, 3):
                        v += (self.hum_in * self.G0 * np.sin(2 * np.pi * 50 * k * t + 0.7)).astype(np.float32)
                v += np.float32(self.dc_out)
            else:                                         # CH2: direct
                v = self._synth(n, fs, lambda f: np.full_like(f, self.scope_asd ** 2))
                if cal_mode:
                    t = np.arange(n) * dt
                    v += (0.5 * self.gen_pp / self.att * np.sin(2 * np.pi * self.gen_f * t + 0.3)).astype(np.float32)
            rng_v = RANGES_V[r]
            x = v + np.float32(off)
            clip = bool(np.any(np.abs(x) >= rng_v))
            lsb = rng_v / 32767.0
            xq = np.round(np.clip(x, -rng_v, rng_v) / lsb) * lsb
            data[ch] = (xq - off).astype(np.float32)
            clipped[ch] = clip
        return Capture(dt, data, clipped)


class FakeCardSerial:
    """Emulates the ad9833_card.ino firmware and drives a SimScope (use port 'SIM' in the GUI)."""
    MCLK = 25e6

    def __init__(self, sim, v_full=0.6, fc_hp=0.16):
        self.sim, self.v_full, self.fc_hp = sim, v_full, fc_hp
        self._out = b""

    def write(self, b):
        t = b.decode().split()
        if not t:
            return
        if t[0] == "*IDN?":
            r = f"AD9833_POT_CARD,1.0,{int(self.MCLK)}"
        elif t[0] == "SET" and len(t) == 3:
            f, code = float(t[1]), int(t[2])
            word = int(round(f * 2 ** 28 / self.MCLK))
            fa = word * self.MCLK / 2 ** 28
            hp = 1.0 / math.sqrt(1.0 + (self.fc_hp / max(fa, 1e-9)) ** 2)
            self.sim.gen_f, self.sim.gen_pp = fa, self.v_full * hp * code / 256.0
            r = f"OK {fa:.9f} {code}"
        elif t[0] == "OFF":
            self.sim.gen_pp = 0.0
            r = "OK"
        else:
            r = "ERR unknown command"
        self._out = (r + "\n").encode()

    def readline(self):
        o, self._out = self._out, b""
        return o

    def reset_input_buffer(self): pass
    def close(self): pass


class FakeAD9850Serial:
    """Emulates ad9850_card.ino and drives a SimScope (port 'SIM'). v_out = module output (Vpp) before the divider."""
    MCLK = 125e6

    def __init__(self, sim, v_out=0.7):
        self.sim, self.v_out, self._out = sim, v_out, b""

    def write(self, b):
        t = b.decode().split()
        if not t:
            return
        if t[0] == "*IDN?":
            r = f"AD9850_MODULE,1.0,{int(self.MCLK)}"
        elif t[0] == "SET" and len(t) == 2:
            word = int(round(float(t[1]) * 2 ** 32 / self.MCLK))
            fa = word * self.MCLK / 2 ** 32
            self.sim.gen_f, self.sim.gen_pp = fa, self.v_out
            r = f"OK {fa:.9f}"
        elif t[0] == "OFF":
            self.sim.gen_pp = 0.0
            r = "OK"
        else:
            r = "ERR unknown command"
        self._out = (r + "\n").encode()

    def readline(self):
        o, self._out = self._out, b""
        return o

    def reset_input_buffer(self): pass
    def close(self): pass


# ----------------------------------------------------------------------------------
# Parameters
# ----------------------------------------------------------------------------------
@dataclass
class CalParams:
    f_start: float = 0.1
    f_stop: float = 20e3
    ppd: int = 10                    # points per decade
    target_pk: float = 1.0           # wanted CH1 (amplifier output) peak amplitude [V]
    gen_pp_min: float = 0.010        # generator limits, peak-to-peak [V]
    gen_pp_max: float = 2.0
    n_avg: int = 3                   # captures averaged per frequency point (f >= f_avg_low)
    n_avg_low: int = 3               # captures averaged per point below f_avg_low (long periods)
    f_avg_low: float = 1.0
    settle_s: float = 0.5            # wait after changing frequency/amplitude (amplifier AC-coupling transient)
    exp_gain: float = 3000.0
    max_point_time: float = 5.0      # [s] target time per point (min 3 cycles)
    min_samples: int = 20000
    n_max: int = 1_000_000
    max_resid: float = 0.15          # abort if sine-fit residual / amplitude exceeds this (saturation / distortion)
    continue_on_noise: bool = True   # noise-only points are kept and flagged instead of aborting the calibration
    f_trust: float = 2.0             # below this frequency: 1 average, 2+ cycles, no abort for weak/noisy signal (low confidence)


@dataclass
class NoiseParams:
    n_meas: int = 10
    channel: int = 0
    headroom: float = 0.6            # fraction of range allowed for peak excursion
    low_window_s: float = 10.0       # 0.1 Hz resolution
    low_capture_s: float = 10.6
    low_fs: float = 1.5e6
    low_out_fs: float = 2000.0
    f_split: float = 100.0
    high_fs: float = 5e6
    high_df: float = 1.0
    high_records: int = 3
    f_max: float = 1e6


# ----------------------------------------------------------------------------------
# Stage 1: calibration
# ----------------------------------------------------------------------------------
def make_freqs(p: CalParams):
    n = int(round(p.ppd * math.log10(p.f_stop / p.f_start))) + 1
    return np.logspace(math.log10(p.f_start), math.log10(p.f_stop), max(n, 2))


def fit_sine(y, dt, f, discard):
    y = np.asarray(y[discard:], dtype=np.float64)
    n = len(y)
    t = np.arange(n) * dt
    w = 2 * np.pi * f
    A = np.column_stack([np.sin(w * t), np.cos(w * t), np.ones(n), t - t.mean()])
    coef, *_ = np.linalg.lstsq(A, y, rcond=None)
    res = y - A @ coef
    phasor = coef[1] - 1j * coef[0]
    return phasor, float(np.sqrt(np.mean(res ** 2)))


def harm_fraction(y, dt, f, kmax=5, nmax=200000):
    """share of the fit-residual power that sits at the harmonics 2f..kmax*f (about 0 for noise, large for distortion)"""
    y = np.asarray(y[:nmax], dtype=np.float64)
    n = len(y)
    if n < 100 or dt * f * n < 1.5:
        return 0.0
    t = np.arange(n) * dt
    tc = t - t.mean()
    cols = [np.ones(n), tc]
    for k in range(1, kmax + 1):
        cols += [np.sin(2 * np.pi * k * f * t), np.cos(2 * np.pi * k * f * t)]
    A = np.column_stack(cols)
    c1, *_ = np.linalg.lstsq(A[:, :4], y, rcond=None)
    r1 = float(np.sum((y - A[:, :4] @ c1) ** 2))
    ch, *_ = np.linalg.lstsq(A, y, rcond=None)
    rh = float(np.sum((y - A @ ch) ** 2))
    return float(np.clip(1.0 - rh / r1, 0.0, 1.0)) if r1 > 0 else 0.0


def n_avg_for(p: CalParams, f):
    if f < p.f_trust:
        return 1
    return max(1, p.n_avg if f >= p.f_avg_low else p.n_avg_low)


def _plan(scope, f, p: CalParams):
    cmin = 3 if f >= p.f_trust else 2
    cyc = int(np.clip(round(p.max_point_time * f), cmin, 100))
    fs = min(scope.fs_max, max(50 * f, p.min_samples * f / cyc))
    spc = fs / f
    cyc = max(cyc, int(math.ceil(p.min_samples / spc)))
    cyc = max(cmin, min(cyc, int(p.n_max / spc) - 1))
    n = int(math.ceil(cyc * spc))                              # whole cycles; settling is done by waiting
    n_q = int(min(n, max(math.ceil(1.2 * spc), 2000)))        # short capture for adaptation
    return fs, n, n_q


def quick_amp(y, dt, f):
    """sine amplitude, residual rms and DC of a (short) record - DC independent"""
    y = np.asarray(y, dtype=np.float64)
    t = np.arange(len(y)) * dt
    w = 2 * np.pi * f
    A = np.column_stack([np.sin(w * t), np.cos(w * t), np.ones(len(y))])
    coef, *_ = np.linalg.lstsq(A, y, rcond=None)
    res = y - A @ coef
    return float(math.hypot(coef[0], coef[1])), float(np.sqrt(np.mean(res ** 2))), float(coef[2])


def adapt_point(scope, gen, f, p: CalParams, st, stop, log):
    """Adjust generator amplitude and input ranges until CH1 (amplifier output) shows a sine of about
    p.target_pk.  The level is taken from a sine fit (DC and noise do not fool it)."""
    fs, n, n_q = _plan(scope, f, p)
    lo, hi = p.gen_pp_min, p.gen_pp_max
    glo, ghi = gen.limits(f)
    lo, hi = max(lo, glo), min(hi, ghi)
    if lo > hi:
        lo = hi
    settle = max(p.settle_s, gen.min_settle_s)
    amp = float(gen.snap(f, np.clip(st["amp"], lo, hi)))
    r1, r2 = st["r1"], st["r2"]
    if r1 is None:
        r1 = pick_range(p.target_pk * 1.2, 0.9)
        r2 = pick_range(0.5 * amp * 1.2, 0.9)
    top = len(RANGES_V) - 1
    limited = ""
    a1 = e1 = 0.0
    for it in range(12):
        if stop.is_set():
            raise StopRequested()
        fa = gen.set_sine(f, amp) or f
        st["fa"] = fa
        if not scope.is_sim:
            if stop.wait(settle):                  # interruptible by the Stop button
                raise StopRequested()
        # n_avg short captures are averaged already when deciding the generator level
        m = n_avg_for(p, f) if f >= p.f_avg_low else 1
        pk1 = pk2 = 0.0
        c1 = c2 = False
        v = np.zeros((m, 6))
        for k in range(m):
            if stop.is_set():
                raise StopRequested()
            cap = scope.capture({0: (r1, 0.0), 1: (r2, 0.0)}, fs, n_q, stop)
            pk1 = max(pk1, float(np.max(np.abs(cap.data[0]))))
            pk2 = max(pk2, float(np.max(np.abs(cap.data[1]))))
            c1 |= cap.clipped[0]
            c2 |= cap.clipped[1]
            v[k] = (*quick_amp(cap.data[0], cap.dt, fa), *quick_amp(cap.data[1], cap.dt, fa))
        a1, e1, dc1, a2, e2, dc2 = v.mean(axis=0)
        log(f"  [adapt f={f:g} Hz, avg {m}] gen={amp*1e3:.3g} mVpp  CH1: sine {a1*1e3:.3g} mV, noise {e1*1e3:.3g} mV, "
            f"DC {dc1*1e3:.3g} mV, peak {pk1*1e3:.3g} mV ({range_label(r1)})  |  CH2: sine {a2*1e3:.3g} mV, "
            f"noise {e2*1e3:.3g} mV ({range_label(r2)})")
        clip1 = c1 or pk1 > 0.95 * RANGES_V[r1]
        clip2 = c2 or pk2 > 0.95 * RANGES_V[r2]
        if clip1 and r1 < top:
            r1 += 1
            continue
        if clip2 and r2 < top:
            r2 += 1
            continue
        if clip1:
            new_amp, a1_eff = amp * 0.5, None
        else:
            ratio = p.target_pk / max(a1, 0.05 * p.target_pk)
            ratio = float(np.clip(ratio, 0.05, 20.0))
            new_amp = amp * ratio if (ratio < 0.7 or ratio > 1.4) else amp
            a1_eff = a1
        new_c = float(gen.snap(f, np.clip(new_amp, lo, hi)))
        limited = ""
        if new_c != new_amp and new_amp < lo:
            if a1_eff is None or a1_eff > 5 * p.target_pk:
                raise CalibrationAbort(
                    f"At f={f:g} Hz the amplifier output ({0 if a1_eff is None else a1_eff:.3g} V peak) is far above "
                    f"the {p.target_pk:g} V target even at the generator minimum ({lo*1e3:g} mVpp) and may saturate the "
                    f"amplifier. Add a divider (or increase the attenuation) between the generator and the amplifier input.")
            limited = "generator at minimum, CH1 above target"
        elif new_c != new_amp and new_amp > hi:
            limited = "generator at maximum, CH1 below target"
        scale = new_c / amp
        pk1n = (pk1 - abs(dc1)) * scale + abs(dc1)          # DC does not scale with the generator
        pk2n = (pk2 - abs(dc2)) * scale + abs(dc2)
        r1n = pick_range(max(pk1n, 1e-6) * 1.25, 0.9)
        r2n = pick_range(max(pk2n, 1e-6) * 1.25, 0.9)
        changed = abs(scale - 1) > 0.03 or r1n != r1 or r2n != r2
        amp, r1, r2 = new_c, r1n, r2n
        if not changed:
            break
    if "maximum" in limited and a1 < 3 * e1:
        msg = (f"No usable signal at CH1 for f={f:g} Hz even at the generator maximum ({hi*1e3:g} mVpp): "
               f"sine {a1*1e3:.3g} mV vs noise {e1*1e3:.3g} mV. Check the wiring (generator -> amplifier -> CH1), "
               f"the divider ratio (reduce the attenuation if it is fixed), or that the generator really outputs this level.")
        if p.continue_on_noise or f < p.f_trust:
            log("  WARNING: " + msg + " Continuing with the data available (point flagged as noise).")
        else:
            raise CalibrationAbort(msg)
    st.update(amp=amp, r1=r1, r2=r2, limited=limited)


def measure_gain_point(scope, gen, f, p: CalParams, st, stop, log):
    """st: dict(amp, r1, r2) carried between points."""
    fs, n, n_q = _plan(scope, f, p)
    top = len(RANGES_V) - 1
    adapt_point(scope, gen, f, p, st, stop, log)
    amp, r1, r2, limited = st["amp"], st["r1"], st["r2"], st.get("limited", "")
    fa = gen.set_sine(f, amp) or f
    if not scope.is_sim:
        if stop.wait(max(p.settle_s, gen.min_settle_s)):
            raise StopRequested()
    # --- averaged measurement
    G, A1, A2, E1, E2 = [], [], [], [], []
    fs_act = None
    for k in range(n_avg_for(p, f)):
        if stop.is_set():
            raise StopRequested()
        for retry in range(4):
            cap = scope.capture({0: (r1, 0.0), 1: (r2, 0.0)}, fs, n, stop)
            bump = False
            for ch, r, name in ((0, r1, "CH1 (amplifier output)"), (1, r2, "CH2 (direct)")):
                pk = float(np.max(np.abs(cap.data[ch])))
                if cap.clipped[ch] or pk > 0.95 * RANGES_V[r]:
                    if r < top:
                        bump = True
                        if ch == 0:
                            r1 += 1
                        else:
                            r2 += 1
                    else:
                        raise CalibrationAbort(
                            f"Saturation at f={f:g} Hz: {name} exceeds the largest scope range (peak {pk:.3g} V). "
                            f"Calibration stopped - results beyond this point cannot be trusted.")
            if not bump:
                break
        else:
            raise CalibrationAbort(f"Cannot find a stable input range at f={f:g} Hz. Calibration stopped.")
        st.update(r1=r1, r2=r2)
        discard = 0
        P1, e1 = fit_sine(cap.data[0], cap.dt, fa, discard)
        P2, e2 = fit_sine(cap.data[1], cap.dt, fa, discard)
        G.append(P1 / P2)
        A1.append(abs(P1)); A2.append(abs(P2)); E1.append(e1 / abs(P1)); E2.append(e2 / abs(P2))
        fs_act, nn = cap.fs, len(cap.data[0]) - discard
    G = np.array(G)
    g = complex(np.mean(G))
    stderr = float(np.std(np.abs(G), ddof=1) / math.sqrt(len(G)) / abs(g)) if len(G) > 1 else float("nan")
    res1, res2 = float(np.mean(E1)), float(np.mean(E2))
    weak = bool(limited) and "maximum" in limited
    trusted = f >= p.f_trust
    noisy = res1 > p.max_resid or res1 > 1.0 / 3.0
    flag = ""
    if res1 > p.max_resid:
        dfrac = harm_fraction(cap.data[0], cap.dt, fa)
        if dfrac > 0.5 and not weak and trusted:
            raise CalibrationAbort(
                f"CH1 waveform at f={f:g} Hz is distorted (fit residual {res1*100:.1f}% > {p.max_resid*100:.0f}%, "
                f"{dfrac*100:.0f}% of it at harmonics) - possible amplifier saturation / slew-rate limit. "
                f"Calibration stopped; this point was NOT saved.")
        if not p.continue_on_noise and not weak and trusted:
            raise CalibrationAbort(
                f"CH1 signal at f={f:g} Hz is too noisy (fit residual {res1*100:.1f}% > {p.max_resid*100:.0f}%). "
                f"Calibration stopped; this point was NOT saved.")
        flag = f" [NOISE: fit residual {res1*100:.0f}% - gain uncertain]"
    elif noisy:
        flag = f" [NOISE: fit residual {res1*100:.0f}% - gain uncertain]"
    unc = math.hypot(res1, res2) * math.sqrt(2.0 / max(nn, 1))       # statistical uncertainty of the gain from the noise
    if unc > 0.05:
        noisy = True
        if not flag:
            flag = f" [NOISE: gain uncertainty ~{unc*100:.0f}%]"
    trusted = trusted and not noisy
    note = flag
    if limited:
        note = " [" + limited + "]"
    if res2 > 0.2:
        note += f" [CH2 noisy {res2*100:.0f}% - averaged]"
    if f < p.f_trust:
        note += " [low confidence: below trusted frequency]"
    return dict(f=fa, f_req=f, gain=abs(g), gain_db=20 * math.log10(abs(g)), phase=math.degrees(np.angle(g)),
                a1=float(np.mean(A1)), a2=float(np.mean(A2)), fs=fs_act, n=nn, resid=res1, res2=res2,
                stderr=stderr, gen_pp=amp, r1=r1, r2=r2, note=note, trusted=trusted)


def estimate_time(scope, p: CalParams, freqs):
    tot = 0.0
    for f in freqs:
        fs, n, n_q = _plan(scope, f, p)
        m = n_avg_for(p, f) if f >= p.f_avg_low else 1
        tot += 2 * p.settle_s + m * n_q / fs + n_avg_for(p, f) * n / fs
    return tot


def run_calibration(scope, gen, p: CalParams, session, log, prog, point_cb, stop):
    freqs = make_freqs(p)
    f_ok = [f for f in freqs if gen.f_min * 0.999 <= f <= gen.f_max * 1.001]
    if len(f_ok) < len(freqs):
        log(f"Generator limited to {gen.f_min:g}..{gen.f_max:g} Hz; {len(freqs)-len(f_ok)} points skipped")
    rows = []
    st = dict(amp=2 * p.target_pk / p.exp_gain, r1=None, r2=None)
    log(f"Estimated duration (capture time only): {estimate_time(scope, p, f_ok)/60:.1f} min for {len(f_ok)} points")
    f_ref = min(max(1000.0, f_ok[0]), f_ok[-1])
    if f_ok[0] < f_ref:
        log(f"Setting generator level at reference frequency {f_ref:g} Hz ...")
        adapt_point(scope, gen, f_ref, p, st, stop, log)
    try:
        for i, f in enumerate(f_ok):
            if stop.is_set():
                raise StopRequested()
            row = measure_gain_point(scope, gen, f, p, st, stop, log)
            rows.append(row)
            log(f"f={f:10.4g} Hz  gain={row['gain']:9.2f} ({row['gain_db']:6.2f} dB)  "
                f"phase={row['phase']:7.2f} deg  fs={row['fs']/1e3:9.1f} kHz  N={row['n']}  "
                f"fit={row['resid']*100:.3f}%  err={row['stderr']*100:.3f}%  gen={row['gen_pp']*1e3:.3g} mVpp  "
                f"CH1 {range_label(row['r1'])} CH2 {range_label(row['r2'])}{row['note']}")
            point_cb(rows)
            prog((i + 1) / len(f_ok))
    finally:
        try:
            gen.off()
        except Exception:
            pass
        if rows:
            save_cal(os.path.join(session, CAL_FILE), rows, p)
            log(f"Saved {os.path.join(session, CAL_FILE)} ({len(rows)} points)")
    return rows


def save_cal(path, rows, p):
    hdr = (f"PicoScope amplifier calibration\n{datetime.datetime.now().isoformat(timespec='seconds')}\n"
           f"gain = CH1/CH2, {p.n_avg} averages per point ({p.n_avg_low} below {p.f_avg_low:g} Hz), generator amplitude adapted automatically\n"
           "freq_Hz\tgain_VperV\tgain_dB\tphase_deg\tch1_amp_V\tch2_amp_V\tgen_Vpp\tgain_rel_stderr\ttrusted")
    arr = np.array([[r["f"], r["gain"], r["gain_db"], r["phase"], r["a1"], r["a2"], r["gen_pp"], r["stderr"], 1.0 if r.get("trusted", True) else 0.0] for r in rows])
    np.savetxt(path, arr, delimiter="\t", header=hdr, fmt=["%.6g", "%.6g", "%.5g", "%.4g", "%.6g", "%.6g", "%.4g", "%.3g", "%d"])


def load_cal(path):
    a = np.loadtxt(path, ndmin=2)
    return a[:, 0], a[:, 1], a[:, 2], a[:, 3]


def load_flags(path):
    """(freq, trusted) arrays from a calibration file; trusted all True if the file has no such column"""
    a = np.loadtxt(path, ndmin=2)
    ok = a[:, 8] > 0.5 if a.shape[1] >= 9 else np.ones(len(a), bool)
    return a[:, 0], ok


SET_PATTERNS = ["calibration_gain*.txt", "noise_[0-9][0-9].txt", "noise_average*.txt", "gnd_*.txt", "band_noise_summary.txt"]


def copy_set(session, dst, log=print, patterns=None):
    """copy a complete measurement set (calibration, noise files, averages, GND NOISE, band summary) to dst"""
    import shutil
    os.makedirs(dst, exist_ok=True)
    names = set()
    for pat in (patterns or SET_PATTERNS):
        names.update(os.path.basename(x) for x in glob.glob(os.path.join(session, pat)))
    for n in sorted(names):
        shutil.copy2(os.path.join(session, n), os.path.join(dst, n))
    log(f"Saved {len(names)} files to {dst}")
    return sorted(names)


def load_trust(path):
    """lowest calibration frequency flagged as trusted (None if the file has no such column / all trusted from the start)"""
    try:
        a = np.loadtxt(path, ndmin=2)
        if a.shape[1] < 9:
            return None
        ok = a[:, 8] > 0.5
        if ok.all() or not ok.any():
            return None
        return float(a[ok, 0].min())
    except Exception:
        return None


def interp_gain(fcal, gcal, f):
    f = np.maximum(np.asarray(f, float), 1e-12)
    return np.exp(np.interp(np.log(f), np.log(fcal), np.log(gcal)))


# ----------------------------------------------------------------------------------
# Stage 2: noise
# ----------------------------------------------------------------------------------
def prepare_noise_range(scope, gen, p: NoiseParams, log, stop, start=None):
    gen.off()
    ch = p.channel
    r = start if start is not None else len(RANGES_V) - 1
    off = 0.0
    for it in range(10):
        if stop.is_set():
            raise StopRequested()
        cap = scope.capture({ch: (r, off)}, min(p.low_fs, 2e6), 500000, stop)   # full-bandwidth peaks
        x = cap.data[ch].astype(np.float64)
        m = float(x.mean())
        dev = float(max(x.max() - m, m - x.min()))
        if cap.clipped[ch] and r < len(RANGES_V) - 1:
            r += 1
            continue
        best = None
        for cand in range(len(RANGES_V)):
            if scope.has_offset:
                lo, hi = scope.offset_limits(cand)
                oc = float(np.clip(-m, lo, hi))
            else:
                oc = 0.0
            need = dev + abs(m + oc)
            if need <= p.headroom * RANGES_V[cand]:
                best = (cand, oc)
                break
        if best is None:
            best = (len(RANGES_V) - 1, 0.0)
        if best[0] == r and abs(best[1] - off) < 1e-4:
            break
        r, off = best
    log(f"Noise input range: {range_label(r)}, analog offset {off*1000:.2f} mV "
        f"(mean {m*1000:.2f} mV, peak dev {dev*1000:.2f} mV)")
    return r, off


def psd_low(x, fs, p: NoiseParams):
    x = x.astype(np.float64) if len(x) < 2_000_000 else x
    x = x - np.float64(np.mean(x, dtype=np.float64)).astype(x.dtype)
    q = max(1, int(fs // p.low_out_fs))
    if q > 1:
        y = sps.resample_poly(x, 1, q, window=("kaiser", 8.0))
        fs_o = fs / q
    else:
        y, fs_o = x, fs
    trim = int(0.05 * fs_o)
    y = np.asarray(y[trim:-trim], dtype=np.float64)
    nper = int(round(fs_o / (1.0 / p.low_window_s)))
    if len(y) < nper:
        nper = len(y)
    f, pxx = sps.welch(y, fs_o, window="hann", nperseg=nper, noverlap=nper // 2,
                       detrend="linear", scaling="density")
    return f, pxx, nper, fs_o


def psd_high(recs, fs, df):
    nper = int(round(fs / df))
    acc = None
    for x in recs:
        xx = np.asarray(x[:nper], dtype=np.float64)
        f, pxx = sps.periodogram(xx, fs, window="hann", detrend="constant", scaling="density")
        acc = pxx if acc is None else acc + pxx
    return f, acc / len(recs)


def measure_noise_once(scope, p: NoiseParams, r, off, stop, log):
    ch = p.channel
    chans = {ch: (r, off)}
    clipped = False
    # --- low band
    fs_t = p.low_fs
    n = int(math.ceil(p.low_capture_s * fs_t))
    mx = scope.max_n(chans, fs_t)
    if n > mx:
        fs_t = mx * 0.98 / p.low_capture_s
        n = int(math.ceil(p.low_capture_s * fs_t))
        log(f"  low-band rate reduced to {fs_t/1e6:.3f} MS/s (scope memory)")
    cap = scope.capture(chans, fs_t, n, stop)
    clipped |= cap.clipped[ch]
    fl, pl, nper, fs_o = psd_low(cap.data[ch], cap.fs, p)
    if nper < p.low_window_s * fs_o * 0.99:
        log("  WARNING: low-band record shorter than window -> coarser resolution")
    del cap
    # --- high band
    recs = []
    fs_h = p.high_fs
    n_h = int(math.ceil(1.05 * fs_h / p.high_df))
    fs_act = None
    for k in range(p.high_records):
        if stop.is_set():
            raise StopRequested()
        c = scope.capture(chans, fs_h, n_h, stop)
        clipped |= c.clipped[ch]
        recs.append(c.data[ch])
        fs_act = c.fs
    fh, ph = psd_high(recs, fs_act, p.high_df)
    ml = (fl >= 0.999 / p.low_window_s) & (fl < p.f_split)
    mh = (fh >= p.f_split) & (fh <= p.f_max)
    f = np.concatenate([fl[ml], fh[mh]])
    psd = np.concatenate([pl[ml], ph[mh]])
    return f, psd, clipped


def save_noise(path, f, psd, meta):
    hdr = (f"PicoScope noise density (at scope input, i.e. after the amplifier)\n{meta}\n"
           "freq_Hz\tASD_V_per_rtHz\tPSD_V2_per_Hz")
    arr = np.column_stack([f, np.sqrt(psd), psd])
    np.savetxt(path, arr, delimiter="\t", header=hdr, fmt=["%.7g", "%.6g", "%.6g"])


def safe_name(text, default="GND_NOISE"):
    t = "".join(c if (c.isalnum() or c in "-_") else "_" for c in str(text).strip())
    return t or default


def noise_prefix(kind, gnd_name="GND_NOISE"):
    """file name prefix of a measurement series: 'noise' (signal) or 'gnd_<name>' (input shorted)"""
    return "noise" if kind == "signal" else "gnd_" + safe_name(gnd_name)


def series_files(session, prefix):
    return sorted(glob.glob(os.path.join(session, prefix + "_[0-9][0-9].txt")))


def archive_old_noise(session, log, prefix="noise"):
    """Move the previous series (<prefix>_XX.txt and its average file) into a time-stamped sub-folder,
    so a new series never mixes with (or silently overwrites) an older one."""
    import shutil
    old = series_files(session, prefix)
    avg = os.path.join(session, AVG_FILE if prefix == "noise" else prefix + "_average.txt")
    for extra in ([avg, os.path.join(session, AVG_GND_FILE)] if prefix == "noise" else [avg]):
        if os.path.exists(extra):
            old.append(extra)
    if not old:
        return
    dst = os.path.join(session, "previous_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(dst, exist_ok=True)
    for fn in old:
        shutil.move(fn, os.path.join(dst, os.path.basename(fn)))
    log(f"Previous files ({len(old)}) moved to {dst}")


def countdown(delay_s, tick, stop, log):
    """wait delay_s seconds, calling tick(seconds_left); Stop aborts the wait"""
    if delay_s <= 0:
        return
    log(f"Waiting {delay_s/60:.1f} min before the first measurement (input untouched, generator off) ...")
    t_end = time.time() + delay_s
    while True:
        left = t_end - time.time()
        if tick:
            tick(max(left, 0.0))
        if left <= 0:
            return
        if stop.is_set():
            raise StopRequested()
        time.sleep(min(0.25, left))


def run_noise(scope, gen, p: NoiseParams, session, log, prog, spec_cb, stop,
              start_delay_s=0.0, tick=None, kind="signal", gnd_name="GND_NOISE"):
    prefix = noise_prefix(kind, gnd_name)
    if gen is not None:
        try:
            gen.off()                      # generator silent (and, if possible, powered down) during the wait
        except Exception:
            pass
    countdown(start_delay_s, tick, stop, log)          # only before the first measurement of the series
    archive_old_noise(session, log, prefix)
    r, off = prepare_noise_range(scope, gen, p, log, stop)
    label = "signal noise" if kind == "signal" else f"GND NOISE '{safe_name(gnd_name)}' (input shorted)"
    k = 0
    retries = 0
    while k < p.n_meas:
        if stop.is_set():
            raise StopRequested()
        log(f"{label}: measurement {k+1}/{p.n_meas} ...")
        t0 = time.time()
        f, psd, clipped = measure_noise_once(scope, p, r, off, stop, log)
        if clipped and retries < 3:
            retries += 1
            log("  clipping detected -> re-ranging and repeating this measurement")
            r, off = prepare_noise_range(scope, gen, p, log, stop, start=min(r + 1, len(RANGES_V) - 1))
            continue
        retries = 0
        meta = (f"{datetime.datetime.now().isoformat(timespec='seconds')}; range {range_label(r)}; "
                f"offset {off:.6g} V; measurement {k+1}/{p.n_meas}; kind {kind}")
        path = os.path.join(session, f"{prefix}_{k+1:02d}.txt")
        save_noise(path, f, psd, meta)
        log(f"  saved {path}  ({len(f)} points, {time.time()-t0:.1f} s)")
        spec_cb(k, f, psd)
        k += 1
        prog(k / p.n_meas)
    if kind != "signal":
        files = series_files(session, prefix)
        f0, acc = load_noise(files[0])
        for fn in files[1:]:
            _, pp = load_noise(fn)
            acc = acc + pp
        avg_path = os.path.join(session, prefix + "_average.txt")
        save_noise(avg_path, f0, acc / len(files),
                   f"average of {len(files)} GND NOISE measurements (input shorted), output referred; "
                   f"{datetime.datetime.now().isoformat(timespec='seconds')}")
        log(f"GND NOISE average saved: {avg_path}")


# ----------------------------------------------------------------------------------
# Stage 3: analysis
# ----------------------------------------------------------------------------------
def load_noise(path):
    a = np.loadtxt(path, usecols=(0, 2), ndmin=2)
    return a[:, 0], a[:, 1]


def gnd_files(session):
    """GND NOISE averages in a session folder (output referred, input shorted)"""
    return [os.path.basename(x) for x in sorted(glob.glob(os.path.join(session, "gnd_*_average.txt")))]


def subtract_gnd(f, psd, gnd_path):
    """power subtraction: psd - GND NOISE psd (interpolated in log f).  Bins where the difference would be
    below 0.1 % of the measurement are clamped (statistical scatter); returns (net psd, share of clamped bins)."""
    fg, pg = load_noise(gnd_path)
    pgi = np.exp(np.interp(np.log(np.maximum(f, 1e-12)), np.log(np.maximum(fg, 1e-12)), np.log(np.maximum(pg, 1e-300))))
    floor = 1e-3 * psd
    net = psd - pgi
    bad = float(np.mean(net < floor)) if len(net) else 0.0
    return np.maximum(net, floor), bad


def compute_average(session, log=print, gnd_path=None):
    files = sorted(glob.glob(os.path.join(session, "noise_[0-9][0-9].txt")))
    if not files:
        raise ValueError("No noise_XX.txt files in session folder")
    cal = os.path.join(session, CAL_FILE)
    if not os.path.exists(cal):
        raise ValueError(f"{CAL_FILE} not found in session folder")
    f0, p0 = load_noise(files[0])
    acc = p0.copy()
    for fn in files[1:]:
        f, pp = load_noise(fn)
        if len(f) != len(f0):
            raise ValueError(f"{os.path.basename(fn)} has a different frequency grid")
        acc += pp
    pm = acc / len(files)
    fc, gc, _, _ = load_cal(cal)
    g = interp_gain(fc, gc, f0)
    if f0.min() < fc.min() or f0.max() > fc.max():
        log(f"NOTE: noise band {f0.min():g}..{f0.max():g} Hz exceeds calibration range "
            f"{fc.min():g}..{fc.max():g} Hz; gain held constant outside it")
    ft = load_trust(cal)
    if ft and f0.min() < ft:
        log(f"NOTE: calibration below {ft:g} Hz is low confidence - input-referred density there is not reliable")
    psd_in = pm / g ** 2
    if gnd_path:
        pnet, bad = subtract_gnd(f0, pm, gnd_path)
        pin_net = pnet / g ** 2
        outg = os.path.join(session, AVG_GND_FILE)
        np.savetxt(outg, np.column_stack([f0, np.sqrt(pin_net), pin_net, np.sqrt(pnet), g]), delimiter="\t",
                   header=(f"Average of {len(files)} noise files minus GND NOISE ({os.path.basename(gnd_path)}), "
                           f"power subtraction, divided by amplifier gain (input referred)\n"
                           f"{datetime.datetime.now().isoformat(timespec='seconds')}\n"
                           "freq_Hz\tASD_in_V_per_rtHz\tPSD_in_V2_per_Hz\tASD_out_V_per_rtHz\tgain_VperV"),
                   fmt=["%.7g", "%.6g", "%.6g", "%.6g", "%.6g"])
        log(f"Saved {outg} (GND NOISE subtracted; {bad*100:.1f} % of bins were clamped - difference below 0.1 % of the signal)")
    out = os.path.join(session, AVG_FILE)
    hdr = (f"Average of {len(files)} noise files divided by amplifier gain (input referred)\n"
           f"{datetime.datetime.now().isoformat(timespec='seconds')}\n"
           "freq_Hz\tASD_in_V_per_rtHz\tPSD_in_V2_per_Hz\tASD_out_V_per_rtHz\tgain_VperV")
    np.savetxt(out, np.column_stack([f0, np.sqrt(psd_in), psd_in, np.sqrt(pm), g]),
               delimiter="\t", header=hdr, fmt=["%.7g", "%.6g", "%.6g", "%.6g", "%.6g"])
    log(f"Saved {out} (from {len(files)} files)")
    return f0, psd_in


def parse_exclusions(text):
    out = []
    for tok in text.replace(";", ",").split(","):
        tok = tok.strip()
        if not tok:
            continue
        if "-" in tok:
            a, b = tok.split("-", 1)
            out.append((float(a), float(b)))
        else:
            v = float(tok)
            out.append((v - 0.5, v + 0.5))
    return out


def band_noise(f, psd, f1, f2, excl, mains=None):
    """returns (Vrms, mean ASD, effective bandwidth).  mains=(base, width, count) adds harmonics."""
    ex = list(excl)
    if mains:
        base, w, cnt = mains
        ex += [(base * k - w, base * k + w) for k in range(1, int(cnt) + 1)]
    m = (f >= f1) & (f <= f2)
    for a, b in ex:
        m &= ~((f >= a) & (f <= b))
    df = np.gradient(f)
    bw = float(np.sum(df[m]))
    v2 = float(np.sum(psd[m] * df[m]))
    return math.sqrt(v2), (math.sqrt(v2 / bw) if bw > 0 else float("nan")), bw


def band_table(session, f1, f2, excl, mains, log=print, cache=None, gnd_path=None):
    """Band noise for every noise_XX.txt (output- and input-referred) and for the average file.
    Returns (rows, summary_text, path_of_saved_txt)."""
    cache = {} if cache is None else cache

    def get(path):
        stamp = (os.path.getmtime(path), os.path.getsize(path))
        c = cache.get(path)
        if c is None or c[0] != stamp:
            cache[path] = (stamp, *load_noise(path))
        return cache[path][1], cache[path][2]

    files = sorted(glob.glob(os.path.join(session, "noise_[0-9][0-9].txt")))
    cal = os.path.join(session, CAL_FILE)
    have_cal = os.path.exists(cal)
    if have_cal:
        fc, gc, _, _ = load_cal(cal)
    rows, vin = [], []
    for fn in files:
        f, ps = get(fn)
        vo, _, bw = band_noise(f, ps, f1, f2, excl, mains)
        shown = os.path.basename(fn)
        if have_cal:
            pnet = subtract_gnd(f, ps, gnd_path)[0] if gnd_path else ps
            vi, asd_i, _ = band_noise(f, pnet / interp_gain(fc, gc, f) ** 2, f1, f2, excl, mains)
            vin.append(vi)
            if gnd_path:
                shown += " [-GND]"
        else:
            vi = asd_i = float("nan")
        rows.append((shown, vo, vi, asd_i, bw))
    avg = os.path.join(session, AVG_FILE)
    if os.path.exists(avg):
        f, ps = get(avg)
        vi, asd_i, bw = band_noise(f, ps, f1, f2, excl, mains)
        rows.append((AVG_FILE, float("nan"), vi, asd_i, bw))
    avg_g = os.path.join(session, AVG_GND_FILE)
    if os.path.exists(avg_g):
        f, ps = get(avg_g)
        vi, asd_i, bw = band_noise(f, ps, f1, f2, excl, mains)
        rows.append((AVG_GND_FILE, float("nan"), vi, asd_i, bw))
    if not rows:
        raise ValueError("No noise files in the session folder")
    summ = ""
    if len(vin) > 1:
        m, sd = float(np.mean(vin)), float(np.std(vin, ddof=1))
        summ = (f"Input-referred Vrms over {len(vin)} measurements: mean {m*1e6:.4g} uV, "
                f"std {sd*1e6:.3g} uV ({sd/m*100:.2f} %)" + (f"  [GND NOISE {os.path.basename(gnd_path)} subtracted]" if gnd_path else ""))
    ft = load_trust(cal) if have_cal else None
    if ft and f1 < ft:
        summ = (summ + "\n" if summ else "") + f"NOTE: band starts at {f1:g} Hz, below the trusted calibration frequency {ft:g} Hz (low confidence)"
    out = os.path.join(session, "band_noise_summary.txt")
    with open(out, "w") as fh:
        fh.write(f"# Band noise {f1:g}..{f2:g} Hz; excluded: {excl}; mains: {mains}\n")
        fh.write("file\tVrms_scope_input_uV\tVrms_input_referred_uV\tmean_ASD_input_nV_rtHz\teffective_BW_Hz\n")
        for r in rows:
            fh.write(f"{r[0]}\t{r[1]*1e6:.6g}\t{r[2]*1e6:.6g}\t{r[3]*1e9:.6g}\t{r[4]:.6g}\n")
        if summ:
            fh.write("# " + summ + "\n")
    return rows, summ, out


def dec_log(f, y, npts=3000):
    if len(f) <= npts:
        return f, y
    edges = np.logspace(math.log10(f[0]), math.log10(f[-1]), npts + 1)
    idx = np.unique(np.clip(np.searchsorted(f, edges), 0, len(f)))
    idx = idx[idx < len(f)]
    cnt = np.diff(np.append(idx, len(f)))
    return np.add.reduceat(f, idx) / cnt, np.add.reduceat(y, idx) / cnt


# ----------------------------------------------------------------------------------
# Headless self test
# ----------------------------------------------------------------------------------
def selftest(fast=True):
    import tempfile
    sc = SimScope(offset_capable=True)
    sc.att = 30.0            # simulated divider (generator minimum is 10 mVpp)
    gen = sc.generator()
    gen.f_max = 20e3
    ses = tempfile.mkdtemp(prefix="picotest_")
    stop = threading.Event()
    log = print
    cp = CalParams(ppd=4, f_stop=20e3)
    t0 = time.time()
    rows = run_calibration(sc, gen, cp, ses, lambda s: None, lambda x: None, lambda r: None, stop)
    print(f"calibration: {len(rows)} pts in {time.time()-t0:.1f}s")
    err = max(abs(r["gain"] / abs(sc.H(r["f"])) - 1) for r in rows)
    perr = max(abs(r["phase"] - math.degrees(np.angle(sc.H(r["f"])))) for r in rows)
    print(f"  max gain error {err*100:.3f} %, max phase error {perr:.3f} deg")
    npar = NoiseParams(n_meas=2)
    if fast:
        npar.low_capture_s, npar.low_fs, npar.high_fs = 10.6, 1.0e6, 4e6
    t0 = time.time()
    run_noise(sc, gen, npar, ses, log, lambda x: None, lambda k, f, p: None, stop)
    print(f"noise: {time.time()-t0:.1f}s")
    f, psd = compute_average(ses, log)
    truth = sc.true_input_asd(f) ** 2
    for fq in (0.5, 5, 30, 200, 3000, 10000):
        i = np.argmin(abs(f - fq))
        print(f"  f={f[i]:9.2f}  measured {math.sqrt(psd[i])*1e9:7.2f} nV/rtHz  "
              f"true {math.sqrt(truth[i])*1e9:7.2f} (hum bins excluded from comparison)")
    v, asd, bw = band_noise(f, psd, 1, 10000, [], mains=(50, 1, 20))
    vt, _, _ = band_noise(f, truth, 1, 10000, [], mains=(50, 1, 20))
    print(f"  band 1..10k excl. 50Hz harmonics: {v*1e6:.3f} uVrms (truth {vt*1e6:.3f}), mean {asd*1e9:.2f} nV/rtHz, BW {bw:.0f}")
    print("session:", ses, os.listdir(ses))


# ----------------------------------------------------------------------------------
# GUI
# ----------------------------------------------------------------------------------
def main_gui():
    import tkinter as tk
    from tkinter import ttk, filedialog, messagebox, scrolledtext
    import matplotlib
    matplotlib.use("TkAgg")
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk

    UNITS = {"nV/rtHz": (1e9, False), "uV/rtHz": (1e6, False), "V/rtHz": (1.0, False), "V^2/Hz (power)": (1.0, True)}

    class PlotBox(ttk.Frame):
        def __init__(self, master):
            super().__init__(master)
            self.fig = Figure(figsize=(7, 4), dpi=100)
            self.ax = self.fig.add_subplot(111)
            self.canvas = FigureCanvasTkAgg(self.fig, master=self)
            self.canvas.get_tk_widget().pack(fill="both", expand=True)
            NavigationToolbar2Tk(self.canvas, self).update()

        def draw(self):
            self.fig.tight_layout()
            self.canvas.draw_idle()

    def entry_row(parent, r, label, default, width=10):
        ttk.Label(parent, text=label).grid(row=r, column=0, sticky="w", padx=3, pady=1)
        v = tk.StringVar(value=str(default))
        ttk.Entry(parent, textvariable=v, width=width).grid(row=r, column=1, sticky="w", padx=3)
        return v

    def view_txt(master, path):
        if not os.path.exists(path):
            messagebox.showinfo("File", f"Not found:\n{path}")
            return
        w = tk.Toplevel(master)
        w.title(path)
        w.geometry("900x600")
        st = scrolledtext.ScrolledText(w, font=("Consolas", 9))
        st.pack(fill="both", expand=True)
        lim, lines = 20000, []
        with open(path, "r", errors="replace") as fh:
            for i, line in enumerate(fh):
                if i >= lim:
                    lines.append(f"\n... file continues (showing first {lim} lines). Use 'Open externally' for the rest ...")
                    break
                lines.append(line)
        st.insert("1.0", "".join(lines))
        def ext():
            try:
                os.startfile(path)             # Windows
            except AttributeError:
                os.system(f'xdg-open "{path}"')
        ttk.Button(w, text="Open externally", command=ext).pack(pady=3)

    class App(tk.Tk):
        def __init__(self):
            super().__init__()
            self.title("PicoScope noise measurement")
            self.geometry("1280x900")
            try:                                  # optional icon files placed next to this script
                here = os.path.dirname(os.path.abspath(__file__))
                ico, png = os.path.join(here, "pico_noise.ico"), os.path.join(here, "pico_noise.png")
                if os.name == "nt" and os.path.exists(ico):
                    self.iconbitmap(ico)
                elif os.path.exists(png):
                    self._icon_img = tk.PhotoImage(file=png)
                    self.iconphoto(True, self._icon_img)
            except Exception:
                pass
            self.scope, self.gen = None, None
            self.q = queue.Queue()
            self.stop = threading.Event()
            self.worker = None
            self.cal_rows = []
            self.noise_spec = {}
            self.traces = {}
            self.session = tk.StringVar(value=os.path.join(os.path.expanduser("~"), "PicoNoise",
                                        datetime.datetime.now().strftime("%Y%m%d_%H%M%S")))
            self._build()
            self.after(100, self._poll)
            self.protocol("WM_DELETE_WINDOW", self._close)

        # ---------- layout
        def _build(self):
            top = ttk.Frame(self)
            top.pack(fill="x", padx=5, pady=3)
            ttk.Label(top, text="Scope:").pack(side="left")
            self.drv = tk.StringVar(value="auto")
            ttk.Combobox(top, textvariable=self.drv, width=11, state="readonly",
                         values=["auto", "ps4000", "ps4000a", "simulation"]).pack(side="left", padx=3)
            ttk.Button(top, text="Connect", command=self.connect).pack(side="left")
            ttk.Button(top, text="Disconnect", command=self.disconnect).pack(side="left", padx=3)
            self.status = ttk.Label(top, text="not connected", foreground="gray")
            self.status.pack(side="left", padx=8)
            top2 = ttk.Frame(self)
            top2.pack(fill="x", padx=5)
            ttk.Label(top2, text="Generator:").pack(side="left")
            self.gsel = tk.StringVar(value="Scope built-in")
            ttk.Combobox(top2, textvariable=self.gsel, width=16, state="readonly",
                         values=["Scope built-in", "AD9833 card", "AD9850 module"]).pack(side="left", padx=3)
            ttk.Label(top2, text="card/module port (SIM = simulated):").pack(side="left", padx=(8, 2))
            self.gport = tk.StringVar(value="COM3")
            ttk.Combobox(top2, textvariable=self.gport, width=10, values=self._ports()).pack(side="left")
            ttk.Label(top2, text="AD9850 level at split [mVpp]:").pack(side="left", padx=(8, 2))
            self.gfix = tk.StringVar(value="0.67")
            ttk.Entry(top2, textvariable=self.gfix, width=7).pack(side="left")
            ttk.Label(top2, text="(generator is connected together with the scope)", foreground="gray").pack(side="left", padx=8)
            ttk.Label(top, text="Session folder:").pack(side="left", padx=(15, 2))
            ttk.Entry(top, textvariable=self.session, width=50).pack(side="left")
            ttk.Button(top, text="Browse", command=self.browse).pack(side="left", padx=2)
            ttk.Button(top, text="New session", command=self.new_session).pack(side="left")

            nb = ttk.Notebook(self)
            nb.pack(fill="both", expand=True, padx=5)
            self.t1, self.t2, self.t3 = ttk.Frame(nb), ttk.Frame(nb), ttk.Frame(nb)
            nb.add(self.t1, text=" 1. Amplifier calibration ")
            nb.add(self.t2, text=" 2. Noise measurement ")
            nb.add(self.t3, text=" 3. Analysis ")
            self._tab1()
            self._tab2()
            self._tab3()
            self.logbox = scrolledtext.ScrolledText(self, height=9, font=("Consolas", 9))
            self.logbox.pack(fill="x", padx=5, pady=3)

        def _tab1(self):
            left = ttk.Frame(self.t1)
            left.pack(side="left", fill="y", padx=5, pady=5)
            c = CalParams()
            self.c_fs = entry_row(left, 0, "Start freq [Hz]", c.f_start)
            self.c_fe = entry_row(left, 1, "Stop freq [Hz]", c.f_stop)
            self.c_ppd = entry_row(left, 2, "Points / decade", c.ppd)
            self.c_tp = entry_row(left, 3, "Target CH1 peak [V]", c.target_pk)
            self.c_gmin = entry_row(left, 4, "Generator min Vpp [V]", c.gen_pp_min)
            self.c_gmax = entry_row(left, 5, "Generator max Vpp [V]", c.gen_pp_max)
            self.c_avg = entry_row(left, 6, "Averages / point", c.n_avg)
            self.c_g = entry_row(left, 7, "Expected gain", c.exp_gain)
            self.c_t = entry_row(left, 8, "Time / point [s]", c.max_point_time)
            self.c_res = entry_row(left, 9, "Max fit residual [%]", c.max_resid * 100)
            self.c_avgl = entry_row(left, 10, "Averages below 1 Hz", c.n_avg_low)
            self.c_set = entry_row(left, 11, "Settle time [s]", c.settle_s)
            self.c_tr = entry_row(left, 12, "Trusted from [Hz]", c.f_trust)
            self.c_cn = tk.BooleanVar(value=c.continue_on_noise)
            ttk.Checkbutton(left, text="Continue when the signal is only noise\n(point is flagged, not trusted)",
                            variable=self.c_cn).grid(row=13, column=0, columnspan=2, sticky="w", padx=3)
            ttk.Label(left, text="Wiring: generator -> (divider) -> split:\nCH2 directly and amplifier -> CH1\nGenerator amplitude is adjusted automatically",
                      foreground="gray").grid(row=14, column=0, columnspan=2, pady=5)
            ttk.Button(left, text="Start calibration", command=self.start_cal).grid(row=15, column=0, columnspan=2, pady=3, sticky="ew")
            ttk.Button(left, text="Stop", command=self.stop_clicked).grid(row=16, column=0, columnspan=2, sticky="ew")
            self.p1 = ttk.Progressbar(left, length=180)
            self.p1.grid(row=17, column=0, columnspan=2, pady=5)
            ttk.Label(left, text="Y axis:").grid(row=18, column=0)
            self.c_y = tk.StringVar(value="Gain [V/V]")
            cb = ttk.Combobox(left, textvariable=self.c_y, state="readonly", width=12,
                              values=["Gain [V/V]", "Gain [dB]", "Phase [deg]"])
            cb.grid(row=18, column=1)
            cb.bind("<<ComboboxSelected>>", lambda e: self._draw_cal())
            ttk.Button(left, text="View TXT", command=lambda: view_txt(self, os.path.join(self.session.get(), CAL_FILE))
                       ).grid(row=19, column=0, columnspan=2, pady=5, sticky="ew")
            ttk.Button(left, text="Load existing calibration file...", command=self.load_cal_file
                       ).grid(row=20, column=0, columnspan=2, sticky="ew")
            ttk.Button(left, text="Save calibration as...", command=self.save_cal_as
                       ).grid(row=21, column=0, columnspan=2, pady=(3, 0), sticky="ew")
            self.plot1 = PlotBox(self.t1)
            self.plot1.pack(side="left", fill="both", expand=True)

        def _tab2(self):
            left = ttk.Frame(self.t2)
            left.pack(side="left", fill="y", padx=5, pady=5)
            n = NoiseParams()
            self.n_n = entry_row(left, 0, "Number of measurements", n.n_meas)
            self.n_hr = entry_row(left, 1, "Range headroom (0-1)", n.headroom)
            self.n_lw = entry_row(left, 2, "Low band window [s]", n.low_window_s)
            self.n_lc = entry_row(left, 3, "Low band capture [s]", n.low_capture_s)
            self.n_lf = entry_row(left, 4, "Low band capture rate [Hz]", f"{n.low_fs:g}")
            self.n_hf = entry_row(left, 5, "High band rate [Hz]", f"{n.high_fs:g}")
            self.n_hn = entry_row(left, 6, "High band records", n.high_records)
            self.n_sp = entry_row(left, 7, "Split freq [Hz]", n.f_split)
            self.n_fm = entry_row(left, 8, "Max freq [Hz]", f"{n.f_max:g}")
            ttk.Label(left, text="Measurement type:").grid(row=9, column=0, columnspan=2, sticky="w", padx=3, pady=(6, 0))
            self.n_kind = tk.StringVar(value=KIND_SIGNAL)
            ttk.Combobox(left, textvariable=self.n_kind, state="readonly", width=26,
                         values=[KIND_SIGNAL, KIND_GND]).grid(row=10, column=0, columnspan=2, padx=3)
            self.n_gname = entry_row(left, 11, "GND NOISE name", "GND_NOISE", width=16)
            ttk.Label(left, text="Start delay [min]").grid(row=12, column=0, sticky="w", padx=3, pady=1)
            self.n_delay = tk.StringVar(value="0")
            ttk.Spinbox(left, from_=0, to=20, increment=0.5, textvariable=self.n_delay, width=6
                        ).grid(row=12, column=1, sticky="w", padx=3)
            ttk.Label(left, text="Signal noise: measurement point -> amplifier -> CH1\nGND NOISE: short the amplifier input",
                      foreground="gray").grid(row=13, column=0, columnspan=2, pady=5)
            ttk.Button(left, text="Start noise measurement", command=self.start_noise).grid(row=14, column=0, columnspan=2, sticky="ew")
            ttk.Button(left, text="Stop", command=self.stop_clicked).grid(row=15, column=0, columnspan=2, sticky="ew", pady=2)
            self.p2 = ttk.Progressbar(left, length=180)
            self.p2.grid(row=16, column=0, columnspan=2, pady=5)
            self.n_cd = ttk.Label(left, text="", font=("Segoe UI", 12, "bold"), foreground="#b00020")
            self.n_cd.grid(row=17, column=0, columnspan=2)
            ttk.Button(left, text="Save measurement set as...", command=self.save_set_as
                       ).grid(row=18, column=0, columnspan=2, pady=(6, 0), sticky="ew")
            self.plot2 = PlotBox(self.t2)
            self.plot2.pack(side="left", fill="both", expand=True)

        def _tab3(self):
            left = ttk.Frame(self.t3)
            left.pack(side="left", fill="y", padx=5, pady=5)
            ttk.Button(left, text="Refresh file list", command=self.refresh_files).pack(fill="x")
            self.lb = tk.Listbox(left, selectmode="extended", width=36, height=7, exportselection=False)
            self.lb.pack(pady=3)
            self.lb.bind("<<ListboxSelect>>", lambda e: self.draw_analysis())
            ttk.Button(left, text="View selected as TXT", command=self.view_sel).pack(fill="x")
            row = ttk.Frame(left)
            row.pack(fill="x", pady=2)
            ttk.Button(row, text="Save selected as...", command=self.save_selected_as).pack(side="left", expand=True, fill="x")
            ttk.Button(row, text="Save graph as...", command=self.save_graph_as).pack(side="left", expand=True, fill="x")
            row = ttk.Frame(left)
            row.pack(fill="x", pady=2)
            ttk.Button(row, text="Save set as...", command=self.save_set_as).pack(side="left", expand=True, fill="x")
            ttk.Button(row, text="Load measurement set...", command=self.load_set).pack(side="left", expand=True, fill="x")
            gb = ttk.LabelFrame(left, text="GND NOISE (power subtraction)")
            gb.pack(fill="x", pady=3)
            self.gnd_sel = tk.StringVar(value=GND_NONE)
            self.gnd_cb = ttk.Combobox(gb, textvariable=self.gnd_sel, state="readonly", values=[GND_NONE])
            self.gnd_cb.pack(fill="x", padx=3, pady=2)
            ttk.Button(gb, text="Load GND NOISE file...", command=self.load_gnd_file).pack(fill="x", padx=3, pady=2)
            ttk.Button(left, text="Compute average / gain file", command=self.do_avg).pack(fill="x", pady=3)
            self.unit = tk.StringVar(value="nV/rtHz")
            cb = ttk.Combobox(left, textvariable=self.unit, state="readonly", values=list(UNITS))
            cb.pack(fill="x")
            cb.bind("<<ComboboxSelected>>", lambda e: self.draw_analysis())
            box = ttk.LabelFrame(left, text="Band noise (selected: average file if chosen, else first)")
            box.pack(fill="x", pady=6)
            self.b1 = entry_row(box, 0, "From [Hz]", 1)
            self.b2 = entry_row(box, 1, "To [Hz]", 10000)
            ttk.Label(box, text="Exclude ranges [Hz]\n(e.g. 49-51, 99-101)").grid(row=2, column=0, columnspan=2, sticky="w")
            self.b_ex = tk.StringVar(value="")
            ttk.Entry(box, textvariable=self.b_ex, width=26).grid(row=3, column=0, columnspan=2, padx=3)
            self.b_m = tk.BooleanVar(value=True)
            ttk.Checkbutton(box, text="Exclude mains harmonics", variable=self.b_m).grid(row=4, column=0, columnspan=2, sticky="w")
            self.b_mb = entry_row(box, 5, "Mains base [Hz]", 50)
            self.b_mw = entry_row(box, 6, "+- width [Hz]", 1)
            self.b_mc = entry_row(box, 7, "Harmonics count", 20)
            ttk.Button(box, text="Calculate", command=self.do_band).grid(row=8, column=0, columnspan=2, pady=3, sticky="ew")
            self.band_out = ttk.Label(box, text="", justify="left")
            self.band_out.grid(row=9, column=0, columnspan=2, sticky="w")
            ttk.Button(box, text="Calculate for ALL measurements", command=self.do_band_all
                       ).grid(row=10, column=0, columnspan=2, pady=3, sticky="ew")
            right = ttk.Frame(self.t3)
            right.pack(side="left", fill="both", expand=True)
            self.plot3 = PlotBox(right)
            self.plot3.pack(side="top", fill="both", expand=True)
            self.plot3.canvas.mpl_connect("button_press_event", self._cursor_click)
            self.plot3.canvas.mpl_connect("scroll_event", self._wheel_zoom)
            self._auto_lims = None
            self._reset_view = False
            self._cur_after = None
            cbx = ttk.LabelFrame(right, text="Cursors (left click on the graph = A, right click = B; mouse wheel over "
                                             "A / B = move [Shift = coarse, Ctrl = fine]; wheel on graph = zoom "
                                             "[Ctrl = X only, Shift = Y only])")
            cbx.pack(side="top", fill="x")
            self.cur_a_v, self.cur_b_v = tk.StringVar(value=""), tk.StringVar(value="")
            ttk.Label(cbx, text="A [Hz]").pack(side="left", padx=(4, 1))
            ea = ttk.Entry(cbx, textvariable=self.cur_a_v, width=10)
            ea.pack(side="left")
            ttk.Label(cbx, text="B [Hz]").pack(side="left", padx=(8, 1))
            eb = ttk.Entry(cbx, textvariable=self.cur_b_v, width=10)
            eb.pack(side="left")
            for ew, var in ((ea, self.cur_a_v), (eb, self.cur_b_v)):
                for seq in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
                    ew.bind(seq, lambda e, v=var: self._cursor_wheel(e, v))
            self.cur_ex = tk.BooleanVar(value=True)
            ttk.Checkbutton(cbx, text="use exclusions of the band panel", variable=self.cur_ex).pack(side="left", padx=8)
            ttk.Button(cbx, text="Apply", command=self.draw_analysis).pack(side="left", padx=2)
            ttk.Button(cbx, text="Clear", command=self.cur_clear).pack(side="left", padx=2)
            ttk.Button(cbx, text="Reset view", command=self.reset_view).pack(side="left", padx=2)
            curbox = ttk.LabelFrame(right, text="Results between cursors")
            curbox.pack(side="top", fill="x", pady=(4, 2))
            # fixed header line: one fixed place for A, B, delta and the band
            self.cur_out = ttk.Label(curbox, text=self._cur_header(None, None), justify="left",
                                     font=("Consolas", 9))
            self.cur_out.pack(side="top", anchor="w", padx=4)
            ccols = ("file", "va", "vb", "band", "bw", "asd", "vrms")
            self.cur_tree = ttk.Treeview(curbox, columns=ccols, show="headings", height=4)
            for c, t, w in zip(ccols, ("File", "Value at A", "Value at B", "Band A..B [Hz]",
                                       "eff. BW [Hz]", "Mean density [nV/rtHz]", "Integral [uVrms]"),
                               (230, 110, 110, 170, 100, 160, 130)):
                self.cur_tree.heading(c, text=t)
                self.cur_tree.column(c, width=w, anchor="center")
            self.cur_tree.pack(side="top", fill="x")
            cols = ("file", "vo", "vi", "asd", "bw")
            self.tree = ttk.Treeview(right, columns=cols, show="headings", height=8)
            for c, t, w in zip(cols, ("File", "Vrms scope input [uV]", "Vrms input-referred [uV]",
                                      "mean density in [nV/rtHz]", "eff. BW [Hz]"), (230, 150, 170, 170, 100)):
                self.tree.heading(c, text=t)
                self.tree.column(c, width=w, anchor="center")
            self.tree.pack(side="top", fill="x")
            self.band_sum = ttk.Label(right, text="")
            self.band_sum.pack(side="top", anchor="w")

        # ---------- connection
        @staticmethod
        def _ports():
            try:
                from serial.tools import list_ports
                return [p.device for p in list_ports.comports()] + ["SIM"]
            except Exception:
                return ["SIM"]

        def connect(self):
            try:
                if self.scope:
                    self.disconnect()
                if self.drv.get() == "simulation":
                    self.scope = SimScope()
                else:
                    self.scope = PicoScope(self.drv.get())
                self.scope.open()
                if self.gsel.get() == "AD9833 card":
                    if self.gport.get().strip().upper() == "SIM":
                        if not self.scope.is_sim:
                            raise ScopeError("Port SIM works only with the 'simulation' scope")
                        self.gen = SerialDDSGenerator(serial_obj=FakeCardSerial(self.scope))
                    else:
                        self.gen = SerialDDSGenerator(self.gport.get().strip())
                    self.c_gmin.set("0.0001")          # the card itself limits the amplitude
                    self.c_gmax.set("1.0")
                elif self.gsel.get() == "AD9850 module":
                    v = float(self.gfix.get()) * 1e-3
                    if self.gport.get().strip().upper() == "SIM":
                        if not self.scope.is_sim:
                            raise ScopeError("Port SIM works only with the 'simulation' scope")
                        self.scope.att = 0.7 / v                  # simulated fixed attenuator
                        self.gen = AD9850Generator(v_fixed=v, serial_obj=FakeAD9850Serial(self.scope, 0.7))
                    else:
                        self.gen = AD9850Generator(self.gport.get().strip(), v_fixed=v)
                    self.c_gmin.set(f"{v:g}")                     # fixed amplitude: min = max
                    self.c_gmax.set(f"{v:g}")
                else:
                    self.gen = self.scope.generator()
                self.status.config(text=f"connected: {self.scope.fam}, fs_max {self.scope.fs_max/1e6:.1f} MS/s | "
                                        f"{self.gen.name}, f max {self.gen.f_max/1e3:g} kHz", foreground="green")
                self.log(f"Connected via {self.scope.fam}")
            except Exception as e:
                self.scope = None
                self.status.config(text="not connected", foreground="red")
                messagebox.showerror("Connect", str(e))

        def disconnect(self):
            if self.gen is not None and not isinstance(self.gen, (ScopeSigGen, SimGenerator)):
                try:
                    self.gen.close()
                except Exception:
                    pass
            if self.scope:
                try:
                    self.scope.close()
                except Exception:
                    pass
            self.scope = self.gen = None
            self.status.config(text="not connected", foreground="gray")

        def stop_clicked(self):
            self.stop.set()
            if self.worker and self.worker.is_alive():
                self.log("Stop requested - finishing the current step, a new run can start when it says 'Stopped by user'")

        def _close(self):
            self.stop.set()
            self.disconnect()
            self.destroy()

        def browse(self):
            d = filedialog.askdirectory(initialdir=self.session.get() if os.path.isdir(self.session.get()) else None)
            if d:
                self.session.set(d)
                self.refresh_files()

        def new_session(self):
            self.session.set(os.path.join(os.path.dirname(self.session.get()),
                                          datetime.datetime.now().strftime("%Y%m%d_%H%M%S")))

        # ---------- logging / queue
        def log(self, s):
            self.q.put(("log", s))

        def _poll(self):
            try:
                while True:
                    m = self.q.get_nowait()
                    k = m[0]
                    if k == "log":
                        self.logbox.insert("end", m[1] + "\n")
                        self.logbox.see("end")
                    elif k == "p1":
                        self.p1["value"] = m[1] * 100
                    elif k == "p2":
                        self.p2["value"] = m[1] * 100
                    elif k == "cal":
                        self.cal_rows = m[1]
                        self._draw_cal()
                    elif k == "spec":
                        self.noise_spec[m[1]] = (m[2], m[3])
                        self._draw_noise()
                    elif k == "bandtab":
                        self.tree.delete(*self.tree.get_children())
                        for r in m[1]:
                            self.tree.insert("", "end", values=(r[0], f"{r[1]*1e6:.4g}", f"{r[2]*1e6:.4g}",
                                                                f"{r[3]*1e9:.4g}", f"{r[4]:.6g}"))
                        self.band_sum.config(text=m[2])
                        self.log(f"Band table saved: {m[3]}" + (("\n" + m[2]) if m[2] else ""))
                    elif k == "cd":
                        if m[1] is None or m[1] <= 0:
                            self.n_cd.config(text="")
                        else:
                            mm, ss = divmod(int(m[1] + 0.999), 60)
                            self.n_cd.config(text=f"Starting in {mm:02d}:{ss:02d}")
                    elif k == "done":
                        self.n_cd.config(text="")
                        self.log(m[1])
                        self.traces.clear()
                        self.refresh_files()
                        self.draw_analysis()
                    elif k == "err":
                        self.n_cd.config(text="")
                        self.log("ERROR: " + m[1])
                        messagebox.showerror("Error", m[1])
            except queue.Empty:
                pass
            self.after(100, self._poll)

        def _run(self, target):
            if not self.scope:
                messagebox.showwarning("Scope", "Connect to the scope first")
                return
            if self.worker and self.worker.is_alive():
                messagebox.showwarning("Busy", "A measurement is already running")
                return
            os.makedirs(self.session.get(), exist_ok=True)
            self.stop.clear()

            def wrap():
                try:
                    target()
                except StopRequested:
                    self.q.put(("done", "Stopped by user"))
                except CalibrationAbort as e:
                    self.q.put(("err", "CALIBRATION ABORTED - results up to this point are saved.\n\n" + str(e)))
                except Exception as e:      # noqa
                    import traceback
                    traceback.print_exc()
                    self.q.put(("err", str(e)))
            self.worker = threading.Thread(target=wrap, daemon=True)
            self.worker.start()

        # ---------- stage 1
        def start_cal(self):
            try:
                p = CalParams(f_start=float(self.c_fs.get()), f_stop=float(self.c_fe.get()),
                              ppd=int(self.c_ppd.get()), target_pk=float(self.c_tp.get()),
                              gen_pp_min=float(self.c_gmin.get()), gen_pp_max=float(self.c_gmax.get()),
                              n_avg=int(self.c_avg.get()), n_avg_low=int(self.c_avgl.get()), settle_s=float(self.c_set.get()), f_trust=float(self.c_tr.get()), continue_on_noise=bool(self.c_cn.get()), max_resid=float(self.c_res.get()) / 100.0,
                              exp_gain=float(self.c_g.get()), max_point_time=float(self.c_t.get()))
            except ValueError:
                messagebox.showerror("Parameters", "Invalid number")
                return
            ses = self.session.get()
            if self.scope and not (self.worker and self.worker.is_alive()):
                self.cal_rows = []                 # new calibration: clear the old graph at once
                self._draw_cal()

            def job():
                run_calibration(self.scope, self.gen, p, ses, self.log, lambda x: self.q.put(("p1", x)),
                                lambda rows: self.q.put(("cal", list(rows))), self.stop)
                self.q.put(("done", "Calibration finished"))
            self._run(job)

        def load_cal_file(self):
            import shutil
            path = filedialog.askopenfilename(title="Select a calibration file",
                                              filetypes=[("Calibration TXT", "*.txt"), ("All files", "*.*")])
            if not path:
                return
            try:
                a = np.loadtxt(path, ndmin=2)
                if a.shape[1] < 4 or len(a) < 2 or np.any(a[:, 0] <= 0) or np.any(a[:, 1] <= 0):
                    raise ValueError("not a calibration file (expected columns: freq, gain, gain_dB, phase)")
            except Exception as e:
                messagebox.showerror("Calibration file", str(e))
                return
            ses = self.session.get()
            os.makedirs(ses, exist_ok=True)
            dst = os.path.join(ses, CAL_FILE)
            if os.path.abspath(path) != os.path.abspath(dst):
                if os.path.exists(dst):
                    bak = os.path.join(ses, "calibration_gain_replaced_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + ".txt")
                    shutil.move(dst, bak)
                    self.log(f"Existing calibration kept as {bak}")
                shutil.copy2(path, dst)
            self.cal_rows = [dict(f=r[0], gain=r[1], gain_db=r[2], phase=r[3], trusted=bool(r[8] > 0.5) if len(r) > 8 else True) for r in a]
            self._draw_cal()
            self.refresh_files()
            self.log(f"Calibration loaded: {path} ({len(a)} points, {a[0,0]:g}..{a[-1,0]:g} Hz) -> {dst}")

        def save_cal_as(self):
            import shutil
            src = os.path.join(self.session.get(), CAL_FILE)
            if not os.path.exists(src):
                messagebox.showinfo("Save", "No calibration file in the session folder yet")
                return
            path = filedialog.asksaveasfilename(title="Save calibration as", defaultextension=".txt", initialfile=CAL_FILE,
                                                filetypes=[("TXT", "*.txt"), ("All files", "*.*")])
            if path:
                shutil.copy2(src, path)
                self.log(f"Calibration copied to {path}")

        def _draw_cal(self):
            ax = self.plot1.ax
            ax.clear()
            if self.cal_rows:
                f = [r["f"] for r in self.cal_rows]
                key = {"Gain [V/V]": "gain", "Gain [dB]": "gain_db", "Phase [deg]": "phase"}[self.c_y.get()]
                ax.semilogx(f, [r[key] for r in self.cal_rows], "o-", ms=3)
                bad = [r for r in self.cal_rows if not r.get("trusted", True)]
                if bad:
                    ax.semilogx([r["f"] for r in bad], [r[key] for r in bad], "rx", ms=8, label="low confidence / noise")
                    ax.legend(fontsize=8)
            ax.set_xlabel("Frequency [Hz]")
            ax.set_ylabel(self.c_y.get())
            ax.ticklabel_format(axis="y", useOffset=False, style="plain")   # no "+1e-5" offset text on the Y axis
            ax.grid(True, which="both", alpha=0.3)
            self.plot1.draw()

        # ---------- stage 2
        def start_noise(self):
            try:
                p = NoiseParams(n_meas=int(self.n_n.get()), headroom=float(self.n_hr.get()),
                                low_window_s=float(self.n_lw.get()), low_capture_s=float(self.n_lc.get()),
                                low_fs=float(self.n_lf.get()), high_fs=float(self.n_hf.get()),
                                high_records=int(self.n_hn.get()), f_split=float(self.n_sp.get()),
                                f_max=float(self.n_fm.get()))
                delay_min = min(max(round(float(self.n_delay.get()) * 2) / 2.0, 0.0), 20.0)
            except ValueError:
                messagebox.showerror("Parameters", "Invalid number")
                return
            kind = "signal" if self.n_kind.get() == KIND_SIGNAL else "gnd"
            gname = safe_name(self.n_gname.get())
            if kind == "gnd" and not messagebox.askokcancel(
                    "GND NOISE", f"Short the amplifier input (disconnect the source) before the measurement.\n\n"
                                 f"The result will be saved as gnd_{gname}_XX.txt and gnd_{gname}_average.txt in the session folder.\n"
                                 f"Continue?"):
                return
            ses = self.session.get()
            self.noise_spec = {}
            self.n_cd.config(text="")

            def job():
                run_noise(self.scope, self.gen, p, ses, self.log, lambda x: self.q.put(("p2", x)),
                          lambda k, f, ps: self.q.put(("spec", k, f, ps)), self.stop,
                          start_delay_s=delay_min * 60.0, tick=lambda sec: self.q.put(("cd", sec)),
                          kind=kind, gnd_name=gname)
                self.q.put(("done", "Noise measurement finished" if kind == "signal" else "GND NOISE measurement finished"))
            self._run(job)

        def _draw_noise(self):
            ax = self.plot2.ax
            ax.clear()
            ks = sorted(self.noise_spec)
            for k in ks:
                f, ps = self.noise_spec[k]
                fd, pd = dec_log(f, ps)
                ax.loglog(fd, np.sqrt(pd), lw=1.5 if k == ks[-1] else 0.7, alpha=1.0 if k == ks[-1] else 0.5)
            ax.set_xlabel("Frequency [Hz]")
            ax.set_ylabel("Noise at scope input [V/rtHz]")
            ax.grid(True, which="both", alpha=0.3)
            self.plot2.draw()

        # ---------- stage 3
        def refresh_files(self):
            self.lb.delete(0, "end")
            ses = self.session.get()
            names = []
            if os.path.exists(os.path.join(ses, CAL_FILE)):
                names.append(CAL_FILE)
            names += [os.path.basename(x) for x in sorted(glob.glob(os.path.join(ses, "noise_[0-9][0-9].txt")))]
            if os.path.exists(os.path.join(ses, AVG_FILE)):
                names.append(AVG_FILE)
            if os.path.exists(os.path.join(ses, AVG_GND_FILE)):
                names.append(AVG_GND_FILE)
            names += [os.path.basename(x) for x in sorted(glob.glob(os.path.join(ses, "gnd_*.txt")))]
            gl = gnd_files(ses)
            self.gnd_cb["values"] = [GND_NONE] + gl
            if self.gnd_sel.get() not in gl:
                self.gnd_sel.set(GND_NONE)
            for n in names:
                self.lb.insert("end", n)

        def _sel(self):
            return [self.lb.get(i) for i in self.lb.curselection()]

        def view_sel(self):
            for n in self._sel():
                view_txt(self, os.path.join(self.session.get(), n))

        def _gnd_path(self):
            n = self.gnd_sel.get()
            return None if n == GND_NONE else os.path.join(self.session.get(), n)

        # ---------- cursors
        def _cursor_vals(self):
            def p(v):
                try:
                    x = float(v.get())
                    return x if x > 0 else None
                except ValueError:
                    return None
            return p(self.cur_a_v), p(self.cur_b_v)

        def cur_clear(self):
            self.cur_a_v.set("")
            self.cur_b_v.set("")
            self.draw_analysis()

        def reset_view(self):
            self._reset_view = True
            self.draw_analysis()

        def _cursor_wheel(self, e, var):
            """Mouse wheel over the A / B entry: move that cursor (multiplicative steps)."""
            num = getattr(e, "num", 0)
            if num == 4:
                step = 1
            elif num == 5:
                step = -1
            else:
                step = 1 if getattr(e, "delta", 0) > 0 else -1
            st = getattr(e, "state", 0)
            rate = 0.10 if st & 0x1 else (0.002 if st & 0x4 else 0.02)      # Shift coarse, Ctrl fine
            try:
                x = float(var.get())
                if x <= 0:
                    raise ValueError
            except ValueError:
                x0, x1 = self.plot3.ax.get_xlim()                           # empty: start at the view centre
                x = math.sqrt(max(x0, 1e-12) * max(x1, 1e-12))
            var.set(f"{x * (1.0 + rate) ** step:.6g}")
            if self._cur_after is not None:                                 # debounce the redraw
                try:
                    self.after_cancel(self._cur_after)
                except Exception:
                    pass
            self._cur_after = self.after(40, self.draw_analysis)
            return "break"

        @staticmethod
        def _zoom_lim(lim, c, k, log):
            lo, hi = lim
            if log and lo > 0 and hi > 0 and c > 0:
                lc = math.log(c)
                return (math.exp(lc + (math.log(lo) - lc) * k), math.exp(lc + (math.log(hi) - lc) * k))
            return (c + (lo - c) * k, c + (hi - c) * k)

        def _wheel_zoom(self, ev):
            """Mouse wheel on the graph: zoom XY; Ctrl = X only; Shift = Y only. Centred on the pointer."""
            ax = self.plot3.ax
            if ev.inaxes is None or ev.x is None:
                return
            gev = getattr(ev, "guiEvent", None)
            st = getattr(gev, "state", 0) if gev is not None else 0
            key = (ev.key or "")
            ctrl = "control" in key or "ctrl" in key or bool(st & 0x4)
            shift = "shift" in key or bool(st & 0x1)
            try:
                xc, yc = ax.transData.inverted().transform((ev.x, ev.y))
            except Exception:
                return
            k = 0.8 ** (1 if ev.button == "up" else -1)
            if not shift:                                                    # plain wheel or Ctrl -> X
                ax.set_xlim(self._zoom_lim(ax.get_xlim(), xc, k, ax.get_xscale() == "log"))
            if not ctrl:                                                     # plain wheel or Shift -> Y
                ax.set_ylim(self._zoom_lim(ax.get_ylim(), yc, k, ax.get_yscale() == "log"))
            self.plot3.canvas.draw_idle()

        def _cursor_click(self, ev):
            tb = getattr(self.plot3.canvas, "toolbar", None)
            if tb is not None and str(getattr(tb, "mode", "")) != "":
                return                                  # zoom / pan active
            if ev.inaxes is None or ev.xdata is None or ev.xdata <= 0:
                return
            if ev.button == 1:
                self.cur_a_v.set(f"{ev.xdata:.6g}")
            elif ev.button == 3:
                self.cur_b_v.set(f"{ev.xdata:.6g}")
            else:
                return
            self.draw_analysis()

        @staticmethod
        def _cur_header(a, b):
            """Fixed-format header: A, B and the band always in the same place."""
            fa = f"{a:<12.6g}" if a else "-".ljust(12)
            fb = f"{b:<12.6g}" if b else "-".ljust(12)
            if a and b:
                lo, hi = sorted((a, b))
                fd = f"{hi - lo:<12.6g}"
                fband = f"{lo:.6g} .. {hi:.6g}"
            else:
                fd, fband = "-".ljust(12), "-"
            return f"A [Hz]: {fa} B [Hz]: {fb} delta [Hz]: {fd} band: {fband}"

        def _draw_cursors(self, ax, sc, power, ses):
            a, b = self._cursor_vals()
            for val, col, nm in ((a, "tab:red", "A"), (b, "tab:green", "B")):
                if val:
                    ax.axvline(val, color=col, ls="--", lw=1.2)
                    ax.text(val, 0.98, nm, transform=ax.get_xaxis_transform(), color=col, ha="center", va="top",
                            fontsize=9, fontweight="bold")
            unit = self.unit.get()
            self.cur_out.config(text=self._cur_header(a, b))
            self.cur_tree.heading("va", text=f"Value at A [{unit}]")
            self.cur_tree.heading("vb", text=f"Value at B [{unit}]")
            self.cur_tree.delete(*self.cur_tree.get_children())
            if not (a or b):
                return
            excl, mains = [], None
            if self.cur_ex.get():
                try:
                    excl = parse_exclusions(self.b_ex.get())
                    mains = (float(self.b_mb.get()), float(self.b_mw.get()), int(self.b_mc.get())) if self.b_m.get() else None
                except Exception:
                    excl, mains = [], None
            for n in self._sel():
                entry = self.traces.get(os.path.join(ses, n))
                if n == CAL_FILE or not entry:
                    continue
                _, f, ps = entry
                fd, pd = dec_log(f, ps)
                y = pd * sc if power else np.sqrt(pd) * sc

                def at(x):
                    return f"{float(np.interp(math.log(x), np.log(fd), y)):.4g}" if x else "-"
                band = bwtxt = asdtxt = vtxt = "-"
                if a and b:
                    lo, hi = sorted((a, b))
                    v, asd, bw = band_noise(f, ps, lo, hi, excl, mains)
                    band, bwtxt = f"{lo:.5g} .. {hi:.5g}", f"{bw:.5g}"
                    asdtxt, vtxt = f"{asd*1e9:.4g}", f"{v*1e6:.4g}"
                self.cur_tree.insert("", "end", values=(n, at(a), at(b), band, bwtxt, asdtxt, vtxt))

        # ---------- save / load sets
        def save_selected_as(self):
            import shutil
            names = [n for n in self._sel()]
            if not names:
                messagebox.showinfo("Save", "Select files in the list first")
                return
            d = filedialog.askdirectory(title="Copy the selected files to ...")
            if d:
                for n in names:
                    shutil.copy2(os.path.join(self.session.get(), n), os.path.join(d, n))
                self.log(f"Copied {len(names)} files to {d}")

        def save_graph_as(self):
            path = filedialog.asksaveasfilename(title="Save graph as", defaultextension=".png",
                                                filetypes=[("PNG", "*.png"), ("PDF", "*.pdf"), ("SVG", "*.svg")])
            if path:
                self.plot3.fig.savefig(path, dpi=150)
                self.log(f"Graph saved: {path}")

        def save_set_as(self):
            from tkinter import simpledialog
            ses = self.session.get()
            d = filedialog.askdirectory(title="Save the complete measurement set in ...")
            if not d:
                return
            name = simpledialog.askstring("Measurement set", "Sub-folder name (empty = save directly in the chosen folder):",
                                          parent=self)
            dst = os.path.join(d, safe_name(name, "set")) if name and name.strip() else d
            try:
                copy_set(ses, dst, self.log)
            except Exception as e:
                messagebox.showerror("Save", str(e))

        def load_set(self):
            d = filedialog.askdirectory(title="Open a saved measurement set (folder)",
                                        initialdir=self.session.get() if os.path.isdir(self.session.get()) else None)
            if not d:
                return
            if not series_files(d, "noise") and not glob.glob(os.path.join(d, "gnd_*.txt")) and \
                    not os.path.exists(os.path.join(d, AVG_FILE)):
                messagebox.showwarning("Load", "No noise_XX.txt or average files in this folder")
                return
            self.session.set(d)
            self.traces.clear()
            if series_files(d, "noise") and os.path.exists(os.path.join(d, CAL_FILE)) and \
                    not os.path.exists(os.path.join(d, AVG_FILE)):
                try:
                    compute_average(d, self.log, self._gnd_path())
                except Exception as e:
                    self.log(f"Average could not be computed: {e}")
            self.refresh_files()
            self.lb.selection_clear(0, "end")
            for i in range(self.lb.size()):
                nm = self.lb.get(i)
                if nm != CAL_FILE and not nm.startswith("gnd_"):
                    self.lb.selection_set(i)
            if os.path.exists(os.path.join(d, CAL_FILE)):
                try:
                    a = np.loadtxt(os.path.join(d, CAL_FILE), ndmin=2)
                    self.cal_rows = [dict(f=r[0], gain=r[1], gain_db=r[2], phase=r[3],
                                          trusted=bool(r[8] > 0.5) if len(r) > 8 else True) for r in a]
                    self._draw_cal()
                except Exception:
                    pass
            self.draw_analysis()
            self.log(f"Measurement set loaded from {d} (session folder is now this folder)")

        def load_gnd_file(self):
            import shutil
            path = filedialog.askopenfilename(title="Select a GND NOISE file (output-referred average)",
                                              filetypes=[("TXT", "*.txt"), ("All files", "*.*")])
            if not path:
                return
            try:
                f, p = load_noise(path)
                if len(f) < 10 or np.any(p <= 0):
                    raise ValueError("not a noise file (expected freq, ASD, PSD columns)")
            except Exception as e:
                messagebox.showerror("GND NOISE", str(e))
                return
            base = os.path.basename(path)
            if not (base.startswith("gnd_") and base.endswith("_average.txt")):
                base = "gnd_" + safe_name(os.path.splitext(base)[0]) + "_average.txt"
            ses = self.session.get()
            os.makedirs(ses, exist_ok=True)
            dst = os.path.join(ses, base)
            if os.path.abspath(dst) != os.path.abspath(path):
                shutil.copy2(path, dst)
            self.refresh_files()
            self.gnd_sel.set(base)
            self.log(f"GND NOISE file loaded: {dst}")

        def do_avg(self):
            ses = self.session.get()
            try:
                compute_average(ses, self.log, self._gnd_path())
            except Exception as e:
                messagebox.showerror("Average", str(e))
                return
            self.refresh_files()

        def draw_analysis(self):
            ax = self.plot3.ax
            sig = (tuple(self._sel()), self.unit.get())
            keep = None
            if (not self._reset_view and self._auto_lims is not None and getattr(self, "_view_sig", None) == sig
                    and self._auto_lims != (ax.get_xlim(), ax.get_ylim())):
                keep = (ax.get_xlim(), ax.get_ylim())                       # user zoomed / panned: keep the view
            self._reset_view = False
            self._view_sig = sig
            for extra in list(self.plot3.fig.axes):
                if extra is not ax:
                    extra.remove()
            ax.clear()
            sc, power = UNITS[self.unit.get()]
            ses = self.session.get()
            for n in self._sel():
                path = os.path.join(ses, n)
                try:
                    if n == CAL_FILE:
                        continue
                    stamp = (os.path.getmtime(path), os.path.getsize(path))
                    cached = self.traces.get(path)
                    if cached is None or cached[0] != stamp:
                        self.traces[path] = (stamp, *load_noise(path))
                    _, f, ps = self.traces[path]
                    fd, pd = dec_log(f, ps)
                    y = pd * sc if power else np.sqrt(pd) * sc
                    ax.loglog(fd, y, lw=1, label=n)
                except Exception as e:
                    self.log(f"Cannot load {n}: {e}")
            if CAL_FILE in self._sel():
                try:
                    fc, gc, _, _ = load_cal(os.path.join(ses, CAL_FILE))
                    ax2 = ax.twinx()
                    ax2.semilogx(fc, gc, "k--", lw=1, label="gain")
                    ax2.set_ylabel("Gain [V/V]")
                except Exception as e:
                    self.log(f"Cannot load calibration: {e}")
            try:
                ft = load_trust(os.path.join(ses, CAL_FILE)) if os.path.exists(os.path.join(ses, CAL_FILE)) else None
                if ft and ax.has_data():
                    x0, x1 = ax.get_xlim()
                    if x0 < ft:
                        ax.axvspan(x0, ft, color="0.8", alpha=0.5, zorder=0, label="low-confidence calibration")
                        ax.set_xlim(x0, x1)
            except Exception:
                pass
            ax.set_xlabel("Frequency [Hz]")
            ax.set_ylabel(self.unit.get())
            ax.grid(True, which="both", alpha=0.3)
            if ax.get_legend_handles_labels()[0]:
                ax.legend(fontsize=7)
            self._draw_cursors(ax, sc, power, ses)
            self._auto_lims = (ax.get_xlim(), ax.get_ylim())
            if keep:
                ax.set_xlim(keep[0])
                ax.set_ylim(keep[1])
            self.plot3.draw()

        def do_band_all(self):
            try:
                f1, f2 = float(self.b1.get()), float(self.b2.get())
                excl = parse_exclusions(self.b_ex.get())
                mains = (float(self.b_mb.get()), float(self.b_mw.get()), int(self.b_mc.get())) if self.b_m.get() else None
            except Exception as e:
                messagebox.showerror("Band", str(e))
                return
            ses = self.session.get()
            gp = self._gnd_path()
            self.log("Calculating band noise for all files (loading may take a few seconds) ..."
                     + (f" GND NOISE {self.gnd_sel.get()} subtracted." if gp else ""))

            def job():
                try:
                    cache = {}
                    rows, summ, out = band_table(ses, f1, f2, excl, mains, self.log, cache, gp)
                    self.q.put(("bandtab", rows, summ, out))
                except Exception as e:      # noqa
                    self.q.put(("err", str(e)))
            threading.Thread(target=job, daemon=True).start()

        def do_band(self):
            ses = self.session.get()
            sel = [n for n in self._sel() if n != CAL_FILE]
            name = AVG_FILE if AVG_FILE in sel else (sel[0] if sel else None)
            if not name:
                messagebox.showinfo("Band", "Select a noise file (or the average file)")
                return
            try:
                f, ps = load_noise(os.path.join(ses, name))
                excl = parse_exclusions(self.b_ex.get())
                mains = (float(self.b_mb.get()), float(self.b_mw.get()), int(self.b_mc.get())) if self.b_m.get() else None
                v, asd, bw = band_noise(f, ps, float(self.b1.get()), float(self.b2.get()), excl, mains)
            except Exception as e:
                messagebox.showerror("Band", str(e))
                return
            self.band_out.config(text=f"{name}\nVrms = {v*1e6:.4g} uV\nmean density = {asd*1e9:.4g} nV/rtHz\n"
                                      f"effective BW = {bw:.6g} Hz")
            cal = os.path.join(ses, CAL_FILE)
            ft = load_trust(cal) if os.path.exists(cal) else None
            if ft and float(self.b1.get()) < ft:
                self.log(f"NOTE: band starts below the trusted calibration frequency {ft:g} Hz (low confidence)")
            self.log(f"Band {self.b1.get()}..{self.b2.get()} Hz ({name}): {v*1e6:.4g} uVrms, {asd*1e9:.4g} nV/rtHz, BW {bw:g} Hz")

    App().mainloop()


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        selftest(fast="--full" not in sys.argv)
    else:
        main_gui()
