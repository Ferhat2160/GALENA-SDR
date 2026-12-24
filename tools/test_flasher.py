import hashlib, sys, tempfile, pathlib
import os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import galena_flasher as g
ok = True
def chk(c, m):
    global ok
    print(('ok   ' if c else 'FAIL ') + m); ok &= bool(c)
fw = (0x20020000).to_bytes(4, 'little') + (0x08000201).to_bytes(4, 'little') + bytes(range(256)) * 400
sha = hashlib.sha256(fw).hexdigest()
rel = {"tag_name": "v0.3.1", "body": "Firmware. SHA-256: %s" % sha,
       "assets": [{"name": "source.zip", "browser_download_url": "x"},
                  {"name": "GALENA-SDR_v0.3.1.bin", "browser_download_url": "https://example/fw.bin"}]}
r = g.parse_release(rel)
chk(r["name"] == "GALENA-SDR_v0.3.1.bin" and r["sha256"] == sha and r["tag"] == "v0.3.1", "parse release")
for bad, why in (({"tag_name": "v1", "body": sha, "assets": []}, "sin .bin"), ({"tag_name": "v1", "body": "sin suma", "assets": rel["assets"]}, "sin SHA")):
    try: g.parse_release(bad); chk(False, why)
    except g.Fail: chk(True, "rechaza release " + why)
g.fetch_json = lambda url: rel
g.fetch_bytes = lambda url: fw
with tempfile.TemporaryDirectory() as t:
    p, rr = g.download_latest(t, log=lambda m: None)
    chk(p.read_bytes() == fw, "descarga y verifica")
    chk(g.check_image(p) == len(fw), "check_image acepta el firmware")
    g.fetch_bytes = lambda url: fw + b"x"
    try: g.download_latest(t, log=lambda m: None); chk(False, "descarga alterada")
    except g.Fail: chk(True, "rechaza descarga con SHA distinta")
    bad = pathlib.Path(t) / "bad.bin"; bad.write_bytes(b"\0" * 20000)
    try: g.check_image(bad); chk(False, "basura")
    except g.Fail: chk(True, "check_image rechaza basura")
# flujo update con dfu-util simulado
calls = []
g.fetch_bytes = lambda url: fw
g.enter_dfu = lambda log=print: calls.append("dfu")
bk = pathlib.Path(tempfile.mkdtemp()); g.BACKUP_DIR = bk
def fake_backup(log=print): calls.append("backup"); d = bk / "backup_1.bin"; data = bytes(g.FLASH_SIZE); d.write_bytes(b"\x01" * g.FLASH_SIZE); d.with_suffix(".sha256").write_text(hashlib.sha256(d.read_bytes()).hexdigest() + "  x\n"); return d
g.backup = fake_backup
def fake_run(a): calls.append(" ".join(a[:4])); return 0, "File downloaded successfully"
g.run = fake_run
g.update(log=lambda m: None)
chk(calls[0] == "dfu" and "backup" in calls and calls[-1].startswith("-a 0 -s 0x08000000:leave"), "update: DFU, respaldo, grabado en 0x08000000: %s" % calls)
class P:
    def __init__(s, dev, vid=None, pid=None, product=None, desc=None, itf=None, loc=None):
        s.device, s.vid, s.pid, s.product, s.description, s.interface, s.location = dev, vid, pid, product, desc, itf, loc
ps = [P("COM3", 0x0403, 0x6001, desc="USB Serial Port"), P("COM8", 0x1209, 0x0001, "SDR", "USB Serial Device (COM8)", loc="1-2:x.2"),
      P("COM7", 0x1209, 0x0001, "SDR", "USB Serial Device (COM7)", loc="1-2:x.0")]
got = [p.device for p in g.find_console_ports(ps)]
chk(got == ["COM7", "COM8"], "puertos de la radio por VID:PID, consola (x.0) primero: %s" % got)
chk(g.find_console_ports([P("COM3", 0x0403, 0x6001)]) == [], "ignora otros puertos serie")
chk([p.device for p in g.find_console_ports([P("/dev/ttyACM0", product="Galena_SDR")])] == ["/dev/ttyACM0"], "nombre antiguo sigue valiendo")
import flasher_i18n as i18n
keys = set(i18n.LANGS["es"])
chk(all(set(v) == keys for v in i18n.LANGS.values()), "todos los idiomas tienen las mismas %d claves" % len(keys))
for code in i18n.LANGS:
    i18n.set_lang(code)
    try:
        msgs = [g.tr("bad_size", "a.bin", 5), g.tr("bad_image", "a.bin", 1, 2), g.tr("flashing", 100, g.FLASH_BASE), g.tr("latest", "v1", "x.bin"), g.tr("q_flash", "a.bin")]
        chk(all(msgs) and "{" not in "".join(msgs), "idioma %s: mensajes con datos bien formados" % code)
    except Exception as e:
        chk(False, "idioma %s: %r" % (code, e))
    chk(g.tr("yes_words").split(), "idioma %s: palabras de confirmacion" % code)
i18n.set_lang("en"); chk(g.tr("flash_done").startswith("Done"), "ingles")
i18n.set_lang("es"); chk(g.tr("flash_done").startswith("Listo"), "espanol")
print("flasher tests:", "OK" if ok else "FAILED"); sys.exit(0 if ok else 1)
