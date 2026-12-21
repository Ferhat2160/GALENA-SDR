#!/usr/bin/env python3
"""galena_flasher.py - back up, flash and restore the firmware of a Malahit DSP1 (STM32H743).

Three actions over the STM32 USB DFU bootloader, using dfu-util:
  backup            read the whole 2 MiB flash twice, check both reads match, save with a SHA-256
  flash FILE.bin    install a firmware image (refuses if there is no verified backup yet)
  restore [FILE]    flash a backup back (default: the newest verified one)

No arguments opens the window. Needs dfu-util (and, on Windows, the WinUSB driver for
"STM32 BOOTLOADER", installed with Zadig) and, for the automatic jump into DFU, pyserial.
Your original firmware backup is yours: this tool never ships or uploads it.
"""
import argparse, datetime, hashlib, os, shutil, subprocess, sys, tempfile, time
from pathlib import Path

FLASH_BASE = 0x08000000
FLASH_SIZE = 0x200000                       # STM32H743VIT6: 2 MiB
DFU_ID = "0483:df11"
USB_NAMES = ("Galena_SDR", "Cooee_SDR", "Malahit_open_firmware")
BACKUP_DIR = Path.home() / "GalenaSDR_backups"


class Fail(Exception):
    pass


def say(msg, log=print):
    log(msg)


def find_dfu_util():
    here = [Path(getattr(sys, "_MEIPASS", "")), Path(sys.argv[0]).resolve().parent, Path(__file__).resolve().parent]
    for d in here:
        for n in ("dfu-util.exe", "dfu-util"):
            p = d / n
            if d and p.is_file():
                return str(p)
    p = shutil.which("dfu-util")
    if p:
        return p
    raise Fail("dfu-util not found: put dfu-util.exe (and libusb-1.0.dll) next to this program")


def run(args, log=print):
    cp = subprocess.run([find_dfu_util()] + args, capture_output=True, text=True)
    out = (cp.stdout or "") + (cp.stderr or "")
    return cp.returncode, out


def dfu_present():
    return DFU_ID in run(["-l"])[1]


def enter_dfu(log=print):
    """Make the radio show up as the DFU device: ask the running firmware, or tell the user how."""
    if dfu_present():
        return
    say("Radio is not in DFU; asking the firmware to restart into it...", log)
    try:
        from serial.tools import list_ports
        import serial
        for p in list_ports.comports():
            if any(n in ((p.product or "") + (p.description or "") + (p.interface or "")) for n in USB_NAMES):
                with serial.Serial(p.device, 115200, timeout=1) as s:
                    time.sleep(0.5); s.write(b"dfu\r"); s.flush()
                break
    except ImportError:
        say("pyserial is not installed: cannot send the dfu command.", log)
    for _ in range(30):
        if dfu_present():
            return
        time.sleep(0.5)
    raise Fail("The radio did not enter DFU. Switch it off, hold the VOLUME knob button, switch it on "
               "and keep holding for 2 seconds, then try again.")


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def check_image(path):
    d = Path(path).read_bytes()
    if not 16 * 1024 <= len(d) <= FLASH_SIZE:
        raise Fail("%s: size %d bytes is not a firmware image for a 2 MiB flash" % (path, len(d)))
    sp, pc = int.from_bytes(d[0:4], "little"), int.from_bytes(d[4:8], "little")
    if not (0x20000000 <= sp <= 0x24100000 or 0x30000000 <= sp <= 0x30048000) or not (
            FLASH_BASE <= pc < FLASH_BASE + FLASH_SIZE and pc & 1):
        raise Fail("%s does not look like an STM32H7 firmware (vector table: SP 0x%08x, reset 0x%08x)" % (path, sp, pc))
    return len(d)


def verified_backups():
    out = []
    for f in sorted(BACKUP_DIR.glob("backup_*.bin")):
        s = f.with_suffix(".sha256")
        if s.is_file() and s.read_text().split()[0] == sha256(f) and f.stat().st_size == FLASH_SIZE:
            out.append(f)
    return out


def read_flash(dest, log=print):
    rc, out = run(["-a", "0", "-s", "0x%08X:0x%X" % (FLASH_BASE, FLASH_SIZE), "-U", str(dest)])
    if rc != 0 or not Path(dest).is_file() or Path(dest).stat().st_size != FLASH_SIZE:
        raise Fail("Reading the flash failed:\n" + out[-600:])


def backup(log=print):
    enter_dfu(log)
    BACKUP_DIR.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as t:
        a, b = Path(t) / "a.bin", Path(t) / "b.bin"
        say("Reading the flash (1 of 2)...", log); read_flash(a, log)
        say("Reading the flash (2 of 2)...", log); read_flash(b, log)
        if a.read_bytes() != b.read_bytes():
            raise Fail("The two reads differ: bad USB cable or port. Nothing was saved.")
        data = a.read_bytes()
    if data.count(b"\xff") == len(data):
        raise Fail("The flash reads as empty (all 0xFF): the chip may be read-protected. Nothing was saved.")
    dest = BACKUP_DIR / datetime.datetime.now().strftime("backup_%Y%m%d_%H%M%S.bin")
    dest.write_bytes(data)
    dest.with_suffix(".sha256").write_text("%s  %s\n" % (hashlib.sha256(data).hexdigest(), dest.name))
    say("Backup saved and verified: %s" % dest, log)
    return dest


def flash(path, need_backup=True, log=print):
    path = Path(path)
    n = check_image(path)
    if need_backup and not verified_backups():
        raise Fail("There is no verified backup in %s. Make one first (backup)." % BACKUP_DIR)
    enter_dfu(log)
    say("Writing %d bytes..." % n, log)
    rc, out = run(["-a", "0", "-s", "0x%08X:leave" % FLASH_BASE, "-D", str(path)])
    # dfu-util reports an error on "leave": the chip restarts at once. Judge by the download, as the Makefile does.
    if "File downloaded successfully" not in out:
        raise Fail("Flashing failed:\n" + out[-800:] + "\nThe DFU bootloader is still there: you can try again.")
    say("Done. The radio restarts into the new firmware.", log)


def restore(path=None, log=print):
    if path is None:
        b = verified_backups()
        if not b:
            raise Fail("No verified backup found in %s" % BACKUP_DIR)
        path = b[-1]
    path = Path(path)
    s = path.with_suffix(".sha256")
    if s.is_file() and s.read_text().split()[0] != sha256(path):
        raise Fail("%s does not match its checksum: the file is damaged." % path.name)
    say("Restoring %s" % path.name, log)
    flash(path, need_backup=False, log=log)


def gui():
    import tkinter as tk
    from tkinter import filedialog, messagebox, scrolledtext
    import threading
    root = tk.Tk(); root.title("GALENA SDR - firmware tool")
    box = scrolledtext.ScrolledText(root, width=80, height=18, state="disabled"); box.pack(padx=8, pady=8)
    btns = []

    def log(m):
        root.after(0, lambda: (box.config(state="normal"), box.insert("end", m + "\n"), box.see("end"), box.config(state="disabled")))

    def task(fn, *a):
        def w():
            for b in btns: b.config(state="disabled")
            try: fn(*a, log=log)
            except Fail as e: log("ERROR: %s" % e)
            except Exception as e: log("ERROR: %r" % e)
            for b in btns: b.config(state="normal")
        threading.Thread(target=w, daemon=True).start()

    def do_flash():
        f = filedialog.askopenfilename(title="Firmware (.bin)", filetypes=[("Firmware", "*.bin")])
        if f and messagebox.askyesno("Install", "Replace the firmware of the radio with\n%s ?" % f):
            task(flash, f)

    def do_restore():
        if messagebox.askyesno("Restore", "Put the newest verified backup back on the radio?"):
            task(restore, None)

    fr = tk.Frame(root); fr.pack(pady=4)
    for text, cmd in (("1. Back up the radio", lambda: task(backup)), ("2. Install GALENA...", do_flash),
                      ("3. Restore the backup", do_restore)):
        b = tk.Button(fr, text=text, width=24, command=cmd); b.pack(side="left", padx=4); btns.append(b)
    log("Backups are kept in %s" % BACKUP_DIR)
    root.mainloop()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd")
    sub.add_parser("backup"); sub.add_parser("status")
    f = sub.add_parser("flash"); f.add_argument("file"); f.add_argument("--yes", action="store_true")
    f.add_argument("--no-backup-check", action="store_true")
    r = sub.add_parser("restore"); r.add_argument("file", nargs="?"); r.add_argument("--yes", action="store_true")
    a = ap.parse_args()
    if not a.cmd:
        return gui()
    try:
        if a.cmd == "status":
            print("dfu-util:", find_dfu_util()); print("radio in DFU:", dfu_present())
            print("verified backups:", *[p.name for p in verified_backups()] or ["none"])
        elif a.cmd == "backup":
            backup()
        elif a.cmd in ("flash", "restore"):
            if not a.yes and input("This replaces the firmware in the radio. Type yes: ").strip().lower() != "yes":
                return 1
            flash(a.file, need_backup=not a.no_backup_check) if a.cmd == "flash" else restore(a.file)
    except Fail as e:
        print("ERROR:", e, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
