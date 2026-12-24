#!/usr/bin/env python3
"""galena_flasher.py - instala, respalda y restaura el firmware GALENA SDR en una Malahit DSP1 (STM32H743).

Sin argumentos abre la ventana: el boton "Actualizar a la ultima version" lo hace todo (busca la radio, hace un
respaldo si no hay, descarga la ultima version de GitHub, comprueba su suma SHA-256 y la graba). No hay que
escribir direcciones ni puertos: la direccion de la flash (0x08000000) y el dispositivo USB se buscan solos.

Por consola:
  status              ver si la radio esta en modo DFU y que respaldos hay
  backup              leer la flash dos veces, comprobar que coinciden y guardarla con su SHA-256
  update              descargar la ultima version publicada en GitHub y grabarla
  flash ARCHIVO.bin   grabar un archivo (se niega si no hay un respaldo verificado)
  restore [ARCHIVO]   volver a grabar un respaldo (por defecto el ultimo verificado)
  driver              instalar el controlador WinUSB de la radio (solo Windows)

Usa dfu-util sobre el cargador USB DFU del STM32. Tu respaldo del firmware original es tuyo:
esta herramienta nunca lo sube ni lo comparte.
"""
import argparse, datetime, hashlib, json, os, re, shutil, subprocess, sys, tempfile, time, urllib.request
from pathlib import Path

FLASH_BASE = 0x08000000
FLASH_SIZE = 0x200000                       # STM32H743VIT6: 2 MiB
DFU_ID = "0483:df11"
USB_NAMES = ("Galena_SDR", "Galena SDR", "Cooee_SDR", "Malahit_open_firmware")
FW_USB_IDS = ((0x1209, 0x0001),)            # VID:PID of the open firmware (app/usb_desc.c): two CDC ports, console first
BACKUP_DIR = Path.home() / "GalenaSDR_backups"
REPO = "selenium2106/GALENA-SDR"
API_LATEST = "https://api.github.com/repos/%s/releases/latest" % REPO
HOW_DFU = ("Pon la radio en modo DFU: apagala, manten pulsado el boton del volumen, enciendela y sigue "
           "manteniendolo 2 segundos. Conecta el cable USB al PC.")


class Fail(Exception):
    pass


def say(msg, log=print):
    log(msg)


# ------------------------------------------------------------------ dfu-util y estado de la radio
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
    raise Fail("No encuentro dfu-util: copia dfu-util.exe y libusb-1.0.dll junto a este programa.")


def run(args):
    flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    cp = subprocess.run([find_dfu_util()] + args, capture_output=True, text=True, creationflags=flags)
    return cp.returncode, (cp.stdout or "") + (cp.stderr or "")


def dfu_state():
    """'ok' (lista para grabar), 'nodriver' (se ve el USB pero dfu-util no puede abrirlo) o 'absent'."""
    out = run(["-l"])[1]
    if DFU_ID not in out:
        return "absent"
    if "Cannot open" in out or "LIBUSB_ERROR" in out or "No DFU capable" in out:
        return "nodriver"
    return "ok"


def dfu_present():
    return dfu_state() == "ok"


def find_console_ports(ports):
    """Puertos serie de la radio, el de la consola primero. El firmware abierto tiene dos puertos CDC con el mismo
    VID:PID: la interfaz 0 (consola y registro, entiende 'dfu') y la 2 (CAT Kenwood). Windows pone nombres genericos
    ('USB Serial Device'), asi que se busca por VID:PID y por los nombres de las versiones anteriores."""
    def mine(p):
        if (getattr(p, "vid", None), getattr(p, "pid", None)) in FW_USB_IDS:
            return True
        txt = "%s%s%s" % (p.product or "", p.description or "", p.interface or "")
        return any(n in txt for n in USB_NAMES)
    def key(p):
        loc = getattr(p, "location", "") or ""
        itf = (getattr(p, "interface", "") or "").lower()
        cat = "cat" in itf or loc.endswith(".2")
        m = re.search(r"(\d+)$", p.device or "")
        return (cat, int(m.group(1)) if m else 0, p.device or "")
    return sorted((p for p in ports if mine(p)), key=key)


def enter_dfu(log=print):
    """Deja la radio visible como dispositivo DFU: se lo pide al firmware en marcha o explica como hacerlo."""
    st = dfu_state()
    if st == "ok":
        return
    if st == "nodriver":
        raise Fail("La radio esta en modo DFU, pero Windows no tiene el controlador para ella. "
                   "Pulsa 'Instalar controlador' (o usa Zadig: dispositivo 'STM32 BOOTLOADER', controlador WinUSB).")
    say("La radio no esta en modo DFU: le pido al firmware que reinicie en DFU...", log)
    try:
        from serial.tools import list_ports
        import serial
        ports = find_console_ports(list_ports.comports())
        if not ports:
            say("No encuentro el puerto USB de la radio (VID:PID 1209:0001).", log)
        for p in ports:
            say("Mando el comando dfu por %s..." % p.device, log)
            try:
                with serial.Serial(p.device, 115200, timeout=1) as s:
                    time.sleep(0.5); s.write(b"dfu\r"); s.flush()
            except Exception as e:
                say("  no pude usar %s (%s)" % (p.device, e), log)
                continue
            for _ in range(8):                     # the radio restarts into the bootloader within a second or two
                time.sleep(0.5)
                if dfu_state() != "absent":
                    break
            if dfu_state() != "absent":
                break
    except ImportError:
        say("pyserial no esta instalado: no puedo mandar el comando dfu.", log)
    for _ in range(30):
        st = dfu_state()
        if st == "ok":
            return
        if st == "nodriver":
            raise Fail("La radio entro en DFU, pero falta el controlador. Pulsa 'Instalar controlador'.")
        time.sleep(0.5)
    raise Fail("La radio no entro en modo DFU. " + HOW_DFU)


# ------------------------------------------------------------------ comprobaciones
def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def check_image(path):
    d = Path(path).read_bytes()
    if not 16 * 1024 <= len(d) <= FLASH_SIZE:
        raise Fail("%s: %d bytes no es un firmware para una flash de 2 MiB" % (Path(path).name, len(d)))
    sp, pc = int.from_bytes(d[0:4], "little"), int.from_bytes(d[4:8], "little")
    if not (0x20000000 <= sp <= 0x24100000 or 0x30000000 <= sp <= 0x30048000) or not (
            FLASH_BASE <= pc < FLASH_BASE + FLASH_SIZE and pc & 1):
        raise Fail("%s no parece un firmware STM32H7 (SP 0x%08x, reset 0x%08x)" % (Path(path).name, sp, pc))
    return len(d)


def verified_backups():
    out = []
    for f in sorted(BACKUP_DIR.glob("backup_*.bin")):
        s = f.with_suffix(".sha256")
        if s.is_file() and s.read_text().split()[0] == sha256(f) and f.stat().st_size == FLASH_SIZE:
            out.append(f)
    return out


# ------------------------------------------------------------------ respaldo, grabado, restauracion
def read_flash(dest):
    rc, out = run(["-a", "0", "-s", "0x%08X:0x%X" % (FLASH_BASE, FLASH_SIZE), "-U", str(dest)])
    if rc != 0 or not Path(dest).is_file() or Path(dest).stat().st_size != FLASH_SIZE:
        raise Fail("No se pudo leer la flash:\n" + out[-600:])


def backup(log=print):
    enter_dfu(log)
    BACKUP_DIR.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as t:
        a, b = Path(t) / "a.bin", Path(t) / "b.bin"
        say("Leyendo la flash (1 de 2)...", log); read_flash(a)
        say("Leyendo la flash (2 de 2)...", log); read_flash(b)
        if a.read_bytes() != b.read_bytes():
            raise Fail("Las dos lecturas no coinciden: cable USB o puerto malo. No se guardo nada.")
        data = a.read_bytes()
    if data.count(b"\xff") == len(data):
        raise Fail("La flash se lee vacia (todo 0xFF): el chip puede estar protegido contra lectura. No se guardo nada.")
    dest = BACKUP_DIR / datetime.datetime.now().strftime("backup_%Y%m%d_%H%M%S.bin")
    dest.write_bytes(data)
    dest.with_suffix(".sha256").write_text("%s  %s\n" % (hashlib.sha256(data).hexdigest(), dest.name))
    say("Respaldo guardado y verificado: %s" % dest, log)
    return dest


def flash(path, need_backup=True, log=print):
    path = Path(path)
    n = check_image(path)
    if need_backup and not verified_backups():
        raise Fail("No hay un respaldo verificado en %s. Haz primero un respaldo." % BACKUP_DIR)
    enter_dfu(log)
    say("Grabando %d bytes en 0x%08X... no desconectes la radio." % (n, FLASH_BASE), log)
    rc, out = run(["-a", "0", "-s", "0x%08X:leave" % FLASH_BASE, "-D", str(path)])
    # dfu-util da un error al "leave": el chip reinicia al instante. Se juzga por la descarga, como el Makefile.
    if "File downloaded successfully" not in out:
        raise Fail("Fallo al grabar:\n" + out[-800:] + "\nEl cargador DFU sigue en la radio: puedes intentarlo otra vez.")
    say("Listo. La radio reinicia con el firmware nuevo.", log)


def restore(path=None, log=print):
    if path is None:
        b = verified_backups()
        if not b:
            raise Fail("No hay ningun respaldo verificado en %s" % BACKUP_DIR)
        path = b[-1]
    path = Path(path)
    s = path.with_suffix(".sha256")
    if s.is_file() and s.read_text().split()[0] != sha256(path):
        raise Fail("%s no coincide con su suma de control: el archivo esta danado." % path.name)
    say("Restaurando %s" % path.name, log)
    flash(path, need_backup=False, log=log)


# ------------------------------------------------------------------ ultima version desde GitHub
def fetch_json(url):
    req = urllib.request.Request(url, headers={"User-Agent": "galena-flasher", "Accept": "application/vnd.github+json"})
    with urllib.request.urlopen(req, timeout=20) as r:
        return json.loads(r.read().decode("utf-8"))


def fetch_bytes(url):
    req = urllib.request.Request(url, headers={"User-Agent": "galena-flasher"})
    with urllib.request.urlopen(req, timeout=120) as r:
        return r.read()


def parse_release(rel):
    """De la respuesta de GitHub: version, archivo .bin y su SHA-256 (de la descripcion de la release)."""
    tag = rel.get("tag_name") or rel.get("name") or "?"
    assets = [a for a in rel.get("assets", []) if re.fullmatch(r"GALENA-SDR_v[\w.\-]+\.bin", a.get("name", ""))]
    if not assets:
        raise Fail("La ultima release (%s) no trae un archivo GALENA-SDR_v*.bin." % tag)
    a = assets[0]
    m = re.search(r"\b[0-9a-fA-F]{64}\b", rel.get("body") or "")
    if not m:
        raise Fail("La release %s no publica la suma SHA-256 del archivo: no lo instalo sin poder verificarlo." % tag)
    return {"tag": tag, "name": a["name"], "url": a["browser_download_url"], "sha256": m.group(0).lower()}


def latest_release():
    try:
        return parse_release(fetch_json(API_LATEST))
    except Fail:
        raise
    except Exception as e:
        raise Fail("No pude consultar GitHub (%s). Revisa tu conexion a Internet." % e)


def download_latest(dest_dir, log=print):
    rel = latest_release()
    say("Ultima version: %s (%s)" % (rel["tag"], rel["name"]), log)
    say("Descargando...", log)
    try:
        data = fetch_bytes(rel["url"])
    except Exception as e:
        raise Fail("No pude descargar el firmware (%s)." % e)
    if hashlib.sha256(data).hexdigest() != rel["sha256"]:
        raise Fail("La suma SHA-256 del archivo descargado no coincide con la publicada: no lo instalo.")
    p = Path(dest_dir) / rel["name"]
    p.write_bytes(data)
    say("Descarga verificada (SHA-256 correcta).", log)
    return p, rel


def update(log=print):
    enter_dfu(log)
    if not verified_backups():
        say("No hay respaldo del firmware actual: lo hago primero (tarda un minuto).", log)
        backup(log)
    with tempfile.TemporaryDirectory() as t:
        p, rel = download_latest(t, log)
        flash(p, log=log)
    return rel


# ------------------------------------------------------------------ controlador USB (Windows)
def install_driver(log=print):
    if os.name != "nt":
        say("Solo hace falta en Windows. En Linux/WSL no se necesita controlador (usa sudo o una regla udev).", log)
        return
    here = [Path(getattr(sys, "_MEIPASS", "")), Path(sys.argv[0]).resolve().parent, Path(__file__).resolve().parent]
    exe = next((d / "wdi-simple.exe" for d in here if d and (d / "wdi-simple.exe").is_file()), None)
    if exe is None:
        raise Fail("No encuentro wdi-simple.exe. Alternativa manual: abre Zadig, elige 'STM32 BOOTLOADER' "
                   "(con la radio en DFU) y pulsa 'Install WinUSB driver'.")
    say("Instalando el controlador WinUSB (Windows pedira permiso de administrador)...", log)
    import ctypes
    args = '--name "STM32 BOOTLOADER" --vid 0x0483 --pid 0xDF11 --type 0 --silent'
    r = ctypes.windll.shell32.ShellExecuteW(None, "runas", str(exe), args, None, 1)
    if r <= 32:
        raise Fail("No se pudo lanzar el instalador del controlador (permiso denegado?).")
    for _ in range(60):
        time.sleep(1)
        if dfu_state() == "ok":
            say("Controlador instalado: la radio ya se puede grabar.", log)
            return
    raise Fail("No pude confirmar el controlador. Si no funciona, usa Zadig (ver FLASHER.md).")


# ------------------------------------------------------------------ ventana
def gui():
    import tkinter as tk
    from tkinter import filedialog, messagebox, scrolledtext
    import threading
    root = tk.Tk(); root.title("GALENA SDR - actualizador de firmware")
    status = tk.Label(root, text="Buscando la radio...", font=("Segoe UI", 11, "bold"), anchor="w")
    status.pack(fill="x", padx=10, pady=(10, 0))
    tk.Label(root, text=HOW_DFU, wraplength=620, justify="left", fg="#555").pack(fill="x", padx=10)
    box = scrolledtext.ScrolledText(root, width=84, height=16, state="disabled"); box.pack(padx=10, pady=8)
    btns = []
    busy = [False]

    def log(m):
        root.after(0, lambda: (box.config(state="normal"), box.insert("end", m + "\n"), box.see("end"), box.config(state="disabled")))

    def task(fn, *a):
        def w():
            busy[0] = True
            root.after(0, lambda: [b.config(state="disabled") for b in btns])
            try: fn(*a, log=log)
            except Fail as e: log("ERROR: %s" % e)
            except Exception as e: log("ERROR: %r" % e)
            busy[0] = False
            root.after(0, lambda: [b.config(state="normal") for b in btns])
        threading.Thread(target=w, daemon=True).start()

    def poll():
        def w():
            try: st = dfu_state()
            except Fail as e: st = str(e)
            txt = {"ok": ("Radio detectada en modo DFU: lista.", "#0a7d2c"),
                   "nodriver": ("Radio detectada, pero falta el controlador USB: pulsa 'Instalar controlador'.", "#b85c00"),
                   "absent": ("Radio no detectada. Si esta encendida normalmente, al actualizar la pondre en DFU yo.", "#555")}.get(st, (st, "#b00020"))
            root.after(0, lambda: status.config(text=txt[0], fg=txt[1]))
        if not busy[0]:
            threading.Thread(target=w, daemon=True).start()
        root.after(2500, poll)

    def do_update():
        if messagebox.askyesno("Actualizar", "Se descargara la ultima version de GALENA SDR y se grabara en la radio.\n"
                               "Si no hay respaldo del firmware actual, se hace primero.\n\nContinuar?"):
            task(update)

    def do_flash():
        f = filedialog.askopenfilename(title="Firmware (.bin)", filetypes=[("Firmware", "*.bin")])
        if f and messagebox.askyesno("Instalar archivo", "Reemplazar el firmware de la radio con\n%s ?" % f):
            task(flash, f)

    def do_restore():
        if messagebox.askyesno("Restaurar", "Volver a grabar el ultimo respaldo verificado en la radio?"):
            task(restore, None)

    big = tk.Button(root, text="Actualizar a la ultima version", font=("Segoe UI", 12, "bold"), height=2,
                    bg="#2a6fdb", fg="white", command=do_update)
    big.pack(fill="x", padx=10); btns.append(big)
    fr = tk.Frame(root); fr.pack(pady=6)
    items = [("Respaldar la radio", lambda: task(backup)), ("Instalar un archivo...", do_flash),
             ("Restaurar el respaldo", do_restore)]
    if os.name == "nt":
        items.append(("Instalar controlador", lambda: task(install_driver)))
    for text, cmd in items:
        b = tk.Button(fr, text=text, width=22, command=cmd); b.pack(side="left", padx=4); btns.append(b)
    log("Los respaldos se guardan en %s" % BACKUP_DIR)
    poll()
    root.mainloop()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd")
    sub.add_parser("backup"); sub.add_parser("status"); sub.add_parser("update"); sub.add_parser("driver")
    f = sub.add_parser("flash"); f.add_argument("file"); f.add_argument("--yes", action="store_true")
    f.add_argument("--no-backup-check", action="store_true")
    r = sub.add_parser("restore"); r.add_argument("file", nargs="?"); r.add_argument("--yes", action="store_true")
    a = ap.parse_args()
    if not a.cmd:
        return gui()
    try:
        if a.cmd == "status":
            print("dfu-util:", find_dfu_util()); print("estado de la radio:", dfu_state())
            print("respaldos verificados:", *[p.name for p in verified_backups()] or ["ninguno"])
        elif a.cmd == "backup":
            backup()
        elif a.cmd == "driver":
            install_driver()
        elif a.cmd == "update":
            update()
        elif a.cmd in ("flash", "restore"):
            if not a.yes and input("Esto reemplaza el firmware de la radio. Escribe si: ").strip().lower() not in ("si", "sí", "yes"):
                return 1
            flash(a.file, need_backup=not a.no_backup_check) if a.cmd == "flash" else restore(a.file)
    except Fail as e:
        print("ERROR:", e, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
