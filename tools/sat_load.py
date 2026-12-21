#!/usr/bin/env python3
"""sat_load.py - load satellites and their TLEs into the radio through the USB console.

  python3 tools/sat_load.py /dev/ttyACM0 [sats.txt]          (Windows: COM5; WSL: /dev/ttyACM0 after usbipd attach)

sats.txt (default: tools/sats.txt) has one satellite per line, up to 8:
    <name up to 8 characters> <downlink Hz> <mode am|usb|lsb|nfm|wfm|cw|sam> <NORAD catalogue number>
e.g.
    ISS      145800000 nfm 25544
    NOAA19   137100000 nfm 33591
    NOAA18   137912500 nfm 28654

The elements are downloaded from CelesTrak (needs Internet on this PC) and sent one line at a time,
waiting for the radio's reply. Refresh them every week or two (the orbit model has no drag).
Requires: pip install pyserial
"""
import sys, time, urllib.request

def tle(norad):
    url = "https://celestrak.org/NORAD/elements/gp.php?CATNR=%d&FORMAT=TLE" % norad
    with urllib.request.urlopen(url, timeout=20) as r:
        lines = [l.rstrip() for l in r.read().decode().splitlines() if l.strip()]
    if len(lines) < 3 or not lines[1].startswith("1 ") or not lines[2].startswith("2 "):
        raise SystemExit("no TLE for %d: %r" % (norad, lines[:3]))
    return lines[1], lines[2]

def main():
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    import serial
    port = sys.argv[1]
    cfg = sys.argv[2] if len(sys.argv) > 2 else __file__.replace("sat_load.py", "sats.txt")
    sats = [l.split() for l in open(cfg) if l.strip() and not l.lstrip().startswith("#")]
    if not sats or len(sats) > 8:
        raise SystemExit("1..8 satellites in %s" % cfg)
    s = serial.Serial(port, 115200, timeout=1)
    def send(cmd):
        s.reset_input_buffer()
        s.write((cmd + "\r").encode())
        time.sleep(0.4)
        reply = s.read(s.in_waiting or 1).decode(errors="replace").strip()
        print(">", cmd[:60], "\n ", reply.replace("\r\n", "\n  "))
        return reply
    for i, (name, hz, mode, norad) in enumerate(sats, 1):
        l1, l2 = tle(int(norad))
        send("sat %d %s %s %s" % (i, name[:8], hz, mode))
        r1 = send("tle %d 1 %s" % (i, l1))
        r2 = send("tle %d 2 %s" % (i, l2))
        if "REJECTED" in r1 or "REJECTED" in r2:
            print("!! the radio rejected %s" % name)
    send("sat")

main()
