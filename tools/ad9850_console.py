#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Stand-alone console for the AD9850 module card (ad9850_card.ino) - no scope and no pico_noise_app needed.

  python ad9850_console.py COM5            interactive: type commands, e.g.  set 1k   set 2.5M   off   status   help
  python ad9850_console.py COM5 --test     automatic check: *IDN?, a few frequencies (reply must match the request), OFF
  python ad9850_console.py --list          list serial ports

Requires:  pip install pyserial
"""
import sys
import time


def open_port(name, baud=115200):
    import serial
    # short read timeout + write timeout: a stuck / vanished port never blocks for long and Ctrl+C works
    ser = serial.Serial(name, baud, timeout=0.2, write_timeout=1.0)
    time.sleep(1.5)                      # ESP32 resets when the port opens
    ser.reset_input_buffer()
    return ser


def read_line(ser, total=3.0):
    """One reply line, polling every 0.2 s (Ctrl+C is honoured). Returns '' on timeout."""
    end = time.time() + total
    buf = b""
    while time.time() < end:
        chunk = ser.readline()           # returns after <= 0.2 s
        if chunk:
            buf += chunk
            if buf.endswith(b"\n"):
                break
    return buf.decode(errors="replace").strip()


def cmd(ser, text):
    print(f"   [send] {text}", flush=True)
    try:
        ser.write((text + "\n").encode())
        ser.flush()
    except Exception as e:               # write timeout / port vanished
        print(f"   [write failed: {e}]  - did the board reset or the USB port disappear?", flush=True)
        return []
    first = read_line(ser)
    lines = [first] if first else []
    time.sleep(0.05)
    while ser.in_waiting:                # multi-line replies (HELP)
        lines.append(ser.readline().decode(errors="replace").strip())
    return lines


def selftest(ser):
    ok = True
    idn = cmd(ser, "*IDN?")
    print("*IDN? ->", idn)
    if not idn:
        print("   NO REPLY to *IDN?")
        return False
    ok &= "AD9850" in idn[0]
    for f in (0.1, 1.0, 10.0, 100.0, 1e3, 10e3, 100e3, 1e6, 5e6, 20e6):
        t0 = time.time()
        r = cmd(ser, f"SET {f:.6f}")
        dt = (time.time() - t0) * 1e3
        try:
            act = float(r[0].split()[1])
            good = abs(act - f) <= 0.03 + 1e-9 * f
        except Exception:
            act, good = None, False
        if not r:
            print("   NO REPLY - stopping the test here")
            return False
        ok &= good
        print(f"SET {f:>12g} Hz -> {r[0] if r else 'NO REPLY':<24} {'ok' if good else 'MISMATCH'}  ({dt:.0f} ms)")
    bad = cmd(ser, "SET abc")
    print("SET abc ->", bad)
    ok &= bool(bad) and bad[0].startswith("ERR")
    print("STATUS  ->", cmd(ser, "STATUS"))
    r = cmd(ser, "OFF")
    print("OFF     ->", r)
    ok &= bool(r) and r[0] == "OK"
    print("\nRESULT:", "ALL OK" if ok else "PROBLEM - see lines above")
    return ok


def list_ports_cmd():
    from serial.tools import list_ports
    found = False
    for p in list_ports.comports():
        found = True
        print(p.device, "-", p.description)
    if not found:
        print("(no serial ports found)")
    return 0


def main():
    a = sys.argv[1:]
    if not a or a[0] in ("-h", "--help"):
        print(__doc__)
        return 0
    if a[0].lower() in ("--list", "-l", "list"):
        return list_ports_cmd()
    try:
        ser = open_port(a[0])
    except Exception as e:
        print(f"Cannot open '{a[0]}': {e}\n\nAvailable ports:")
        list_ports_cmd()
        print("\n(the COM number can change after the USB cable is re-plugged)")
        return 2
    try:
        if "--test" in a:
            return 0 if selftest(ser) else 1
        print("Connected. Type commands (help, set 1k, off, status), empty line or Ctrl+C = exit.")
        while True:
            try:
                t = input("> ").strip()
            except (EOFError, KeyboardInterrupt):
                break
            if not t:
                break
            for line in cmd(ser, t) or ["(no reply)"]:
                print(line)
        cmd(ser, "OFF")
    finally:
        ser.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
