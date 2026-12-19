#!/usr/bin/env python3
"""Flash one board of the ice-fishing system with one command (tools/flash.html builds the command for you).

    python tools/flash.py <purpose> --id N [--name "Pointe"] [--port COM7] [--sonar] [--gate] [--bench] [--build-only]
    python tools/flash.py --env <name> [--port COM7]        re-flash a board already in devices.ini
    python tools/flash.py --env <name> --ota-send           no cable: build, then send to the board's update page from this PC
    python tools/flash.py --env <name> --ota-out FOLDER     no cable: build and save the update file (to send from a phone)
    python tools/flash.py --list                            the boards in devices.ini

purpose: chalet | hub | relay | sensor_lora | tipup_c3 | tipup_wroom
The board is written to devices.ini (your fleet: one [env:...] per physical board, kept in git) and
PlatformIO builds + uploads that env.
"""
import argparse, datetime, json, os, re, shutil, subprocess, sys, time, urllib.error, urllib.request, uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
INI = os.path.join(ROOT, "devices.ini")
PURPOSE = {   # purpose: (base env, role, extra build flags)
    "chalet":      ("cabin",        "ROLE_GATEWAY_OFFSHORE", ["-D HAS_LOCAL_SENSOR=false"]),
    "hub":         ("hub",          "ROLE_GATEWAY_ONSHORE",  ["-D HAS_LOCAL_SENSOR=true"]),
    "relay":       ("relay",        "ROLE_RELAY_LORA",       ["-D HAS_LOCAL_SENSOR=false"]),
    "sensor_lora": ("sensor_lora",  "ROLE_SENSOR_LORA",      ["-D HAS_LOCAL_SENSOR=true"]),
    "tipup_c3":    ("sensor_c3",    None, ["-D BOARD_ESP32C3", "-D ARDUINO_USB_MODE=1", "-D ARDUINO_USB_CDC_ON_BOOT=1"]),
    "tipup_wroom": ("sensor_wroom", None, ["-D BOARD_ESP32WROOM"]),
}

def env_name(purpose, node_id, sonar, bench):
    base = {"chalet": "chalet", "hub": "hub", "relay": "relay", "sensor_lora": "lora", "tipup_c3": "hole", "tipup_wroom": "hole"}[purpose]
    return "%s%d%s%s" % (base, node_id, "_sonar" if sonar else "", "_bench" if bench else "")

def block(purpose, node_id, name, sonar, bench, gate=False):
    base, role, extra = PURPOSE[purpose]
    flags = ([("-D NODE_ROLE=%s" % role)] if role else []) + ["-D NODE_ID=%d" % node_id, "'-D NODE_NAME=\"%s\"'" % name] + extra
    if sonar: flags.append("-D SONAR_REAL=1")
    if sonar and gate: flags.append("-D SONAR_EN_WIRE=1")   # D181: 30 V build with the enable wire: converter off while each ping listens
    if bench: flags.append("-D SONAR_BENCH=1")
    if bench and role: flags.append("-D BENCH_RING_BYTES=10240")   # D152: LoRa boards share the heap with the mesh and the web server
    env = env_name(purpose, node_id, sonar, bench)
    return env, "[env:%s]\nextends = env:%s\nbuild_flags =\n%s\n" % (env, base, "\n".join("    " + f for f in flags))

def write_ini(env, text):
    old = open(INI, encoding="utf-8").read() if os.path.exists(INI) else "; Your boards, one env each (written by tools/flash.py; edit by hand if you like).\n; platformio.ini loads this file (extra_configs).\n"
    pat = re.compile(r"\[env:%s\]\n(?:(?!\[env:).*\n?)*" % re.escape(env))
    # D170: flags added by hand to this board (e.g. -D SONAR_PIN_BOOST=40) and comment lines survive a re-flash: every
    # line of the old block whose -D key the tool does not write itself is kept at the end of the new block. A comment
    # stays with the flag under it: above the kept flag, or above the tool's own line for that flag (review 2026-12-12:
    # the comments used to pile up at the end, away from the flag they explain).
    m = pat.search(old)
    if m:
        key = lambda l: (re.match(r"\s*'?-D\s*([A-Za-z0-9_]+)", l) or [None, None])[1]
        lines = text.rstrip("\n").splitlines()
        mine = {key(l) for l in lines}
        pending, extra = [], []
        for l in m.group(0).splitlines()[1:]:
            if not l.strip() or l.startswith(("extends", "build_flags")): continue
            if l.lstrip().startswith(";"): pending.append(l); continue
            k = key(l)
            if k and k in mine:
                at = next(i for i, x in enumerate(lines) if key(x) == k)
                lines[at:at] = pending
            elif k: extra += pending + [l]
            pending = []
        text = "\n".join(lines + extra + pending) + "\n"
    # the block is put back as plain text (a lambda: no backslash rules) and keeps one empty line before the next env
    new = pat.sub(lambda _m: text.rstrip("\n") + "\n\n", old).rstrip("\n") + "\n" if m else old.rstrip("\n") + "\n\n" + text
    if new != old:
        open(INI, "w", encoding="utf-8").write(new)
        print("devices.ini: [env:%s] %s" % (env, "updated" if m else "added"))

def fleet():
    """The boards of devices.ini: [(env, id, name, extends)], in file order."""
    if not os.path.exists(INI): return []
    out = []
    for m in re.finditer(r"\[env:([^\]]+)\]\n((?:(?!\[env:).*\n?)*)", open(INI, encoding="utf-8").read()):
        body = m.group(2)
        i = re.search(r"NODE_ID=(\d+)", body); n = re.search(r'NODE_NAME=\\?"([^"\\]*)', body); e = re.search(r"extends\s*=\s*env:(\S+)", body)
        out.append((m.group(1), int(i.group(1)) if i else 0, n.group(1) if n else "", e.group(1) if e else ""))
    return out

def run_pio(cmd):
    """PlatformIO, with a plain message when it is not on the PATH (the usual first-time stop)."""
    print("> " + " ".join(cmd))
    try:
        return subprocess.call(cmd, cwd=ROOT)
    except FileNotFoundError:
        print("\n! PlatformIO ('pio') was not found. Either run this from the PlatformIO terminal in VS Code\n"
              "  (PlatformIO icon > Quick Access > Miscellaneous > PlatformIO Core CLI), or install it: python -m pip install platformio")
        return 127

TAG_RE = re.compile(rb"ICEFW1:R[A-Z_0-9]+:N[0-9]+:")
def file_tags(data): return sorted(set(m.group(0).decode() for m in TAG_RE.finditer(data)))

def ota_send(path, url, force=False, wait_s=180):
    """D219: send an update file to a board in update mode from this PC (same checks as its page). True = written."""
    data = open(path, "rb").read()
    tags = file_tags(data)
    url = url.rstrip("/")
    print("\nSending without the cable:")
    print("  1. Put the board in update mode (chalet page: Settings > Advanced > Firmware update; or serial OTA;")
    print("     or hold its arming button 8 s while switching it on).")
    print("  2. Join its Wi-Fi from this PC: <network>-Hub<N>-UPDATE (same password as the other hotspots).")
    print("Waiting for %s (up to %d s, Ctrl+C to stop) ..." % (url, wait_s))
    info, t0 = None, time.time()
    while info is None:
        try:
            info = json.loads(urllib.request.urlopen(url + "/info", timeout=4).read().decode())
        except (urllib.error.URLError, OSError, ValueError):
            if time.time() - t0 > wait_s:
                print("! No update page at %s. Is this PC on the board's -UPDATE Wi-Fi? The file is kept: %s" % (url, path)); return False
            time.sleep(2)
    print("Board: %s, node %s, tag %s" % (info.get("name", "?"), info.get("node", "?"), info.get("tag", "?")))
    if info.get("tag") not in tags and not force:
        print("! This file is built for %s, the board is %s. Nothing sent. (--ota-force sends it anyway: the board then takes the file's ID and role.)"
              % (", ".join(tags) if tags else "no board at all (no tag)", info.get("tag", "?"))); return False
    if info.get("room") and len(data) > int(info["room"]):
        print("! The file (%d bytes) is larger than the board's spare slot (%s bytes). Nothing sent." % (len(data), info["room"])); return False
    bnd = "----icefw" + uuid.uuid4().hex
    body = (("--%s\r\nContent-Disposition: form-data; name=\"fw\"; filename=\"%s\"\r\nContent-Type: application/octet-stream\r\n\r\n"
             % (bnd, os.path.basename(path))).encode() + data + ("\r\n--%s--\r\n" % bnd).encode())
    req = urllib.request.Request("%s/update?force=%d&size=%d" % (url, 1 if force else 0, len(data)), data=body, method="POST",
                                 headers={"Content-Type": "multipart/form-data; boundary=" + bnd, "Content-Length": str(len(body))})
    print("Sending %.2f MB ..." % (len(data) / 1048576.0))
    try:
        ans = json.loads(urllib.request.urlopen(req, timeout=180).read().decode())
    except urllib.error.HTTPError as e:
        try: ans = json.loads(e.read().decode())
        except ValueError: ans = {"ok": False, "error": "HTTP %d" % e.code}
    except (urllib.error.URLError, OSError, ValueError) as e:
        print("! Connection lost while sending (%s). Reload %s in a browser: if it opens, nothing was changed; run the command again." % (e, url)); return False
    if ans.get("ok"):
        print("Done: %s bytes written. The board restarts on the new firmware; put this PC back on its usual Wi-Fi." % ans.get("bytes", "?"))
        print("If the new firmware does not stay up 90 s in three starts, the board returns to the old one by itself."); return True
    print("! Refused by the board: %s. Nothing was changed." % ans.get("error", "no reason given")); return False

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("purpose", nargs="?", choices=sorted(PURPOSE))
    ap.add_argument("--id", type=int, help="node ID, unique on the network: 1-100 (101-124 = demo network, 128-255 = test holes)")
    ap.add_argument("--name", default=None, help="name shown on the screens (default: Hole N / role)")
    ap.add_argument("--port", help="serial port (COM7, /dev/ttyUSB0); omit = PlatformIO guesses")
    ap.add_argument("--sonar", action="store_true", help="with the TUSS4470 shield 002 (tipup_wroom, hub, sensor_lora)")
    ap.add_argument("--gate", action="store_true", help="30 V build with the converter enable wire (XL6009 pin 2 to GPIO40 on a Heltec, GPIO13 on a WROOM): the converter is switched off while each ping listens. Kept in devices.ini for later re-flashes of this board")
    ap.add_argument("--bench", action="store_true", help="bucket test build: BENCH line every 2 s (tipup_wroom: real sonar from boot, no hub; hub: chalet optional)")
    ap.add_argument("--env", help="re-flash an env already in devices.ini")
    ap.add_argument("--build-only", action="store_true")
    ap.add_argument("--ota-out", metavar="FOLDER", help="build only, and copy the firmware file for the cable-free update (D148) into FOLDER as <env>_<date>_<time>.bin")
    ap.add_argument("--ota-send", action="store_true", help="no cable, one command: build, save the update file (--ota-out, default firmware_updates) and send it to the board's update page from this PC, which must be on the board's -UPDATE Wi-Fi")
    ap.add_argument("--ota-url", default="http://192.168.4.1", help="address of the update page for --ota-send (default: %(default)s)")
    ap.add_argument("--ota-force", action="store_true", help="with --ota-send: send a file built for another board anyway")
    ap.add_argument("--ota-file", metavar="FILE", help="with --ota-send: send this update file as it is, no build")
    ap.add_argument("--list", action="store_true", help="show the boards in devices.ini and stop")
    ap.add_argument("--monitor", action="store_true", help="open the serial monitor after the upload")
    a = ap.parse_args()
    if a.list:
        rows = fleet()
        if not rows: print("devices.ini has no board yet: flash one first (tools/flash.html gives the command)."); sys.exit(0)
        print("%-4s %-16s %-22s %s" % ("ID", "Name", "env (--env ...)", "built from"))
        for env, i, n, e in sorted(rows, key=lambda r: (r[1], r[0])): print("%-4d %-16s %-22s %s" % (i, n, env, e))
        sys.exit(0)
    if a.ota_send and a.ota_file:   # an update file made earlier: send it, nothing to build
        if not os.path.isfile(a.ota_file): ap.error("--ota-file: %s not found" % a.ota_file)
        sys.exit(0 if ota_send(a.ota_file, a.ota_url, a.ota_force) else 1)
    if a.ota_send and not a.ota_out: a.ota_out = "firmware_updates"
    if a.ota_out: a.build_only = True
    if a.env:
        env = a.env
        known = [r[0] for r in fleet()]
        if env not in known:
            ap.error("--env %s is not in devices.ini. Boards there: %s" % (env, ", ".join(known) if known else "none yet"))
    else:
        if not a.purpose or a.id is None: ap.error("purpose and --id are needed (or --env)")
        if not (1 <= a.id <= 100): ap.error("--id must be 1-100 (101-124 demo network, 128-255 test holes)")
        if a.sonar and a.purpose not in ("tipup_wroom", "hub", "sensor_lora"): ap.error("--sonar is for tipup_wroom, hub, sensor_lora")
        if a.bench and a.purpose not in ("tipup_wroom", "hub"): ap.error("--bench is for tipup_wroom or hub")
        if a.bench: a.sonar = True
        if a.gate and not a.sonar: ap.error("--gate needs --sonar (or --bench)")
        name = a.name or {"chalet": "Chalet", "hub": "Hub %d" % a.id, "relay": "Relay %d" % a.id, "sensor_lora": "Hole %d" % a.id}.get(a.purpose, "Hole %d" % a.id)
        env, text = block(a.purpose, a.id, name, a.sonar, a.bench, a.gate)
        write_ini(env, text)
    cmd = ["pio", "run", "-e", env] + ([] if a.build_only else ["-t", "upload"]) + (["--upload-port", a.port] if a.port and not a.build_only else [])
    rc = run_pio(cmd)
    if rc == 0 and a.ota_out:   # D148: the file the board's update page takes
        src = os.path.join(ROOT, ".pio", "build", env, "firmware.bin")
        if not os.path.isfile(src): print("! build finished but %s is missing" % src); sys.exit(1)
        out_dir = a.ota_out if os.path.isabs(a.ota_out) else os.path.join(ROOT, a.ota_out)
        os.makedirs(out_dir, exist_ok=True)
        dst = os.path.join(out_dir, "%s_%s.bin" % (env, datetime.datetime.now().strftime("%Y-%m-%d_%H%M")))
        shutil.copyfile(src, dst)
        data = open(dst, "rb").read()
        tags = file_tags(data)
        print("\nUpdate file: %s (%.2f MB)" % (dst, len(data) / 1048576.0))
        print("Board tag in the file: %s" % (", ".join(tags) if tags else "NONE: this firmware predates the update mode, the board will refuse it"))
        if a.ota_send:
            if not ota_send(dst, a.ota_url, a.ota_force): rc = 1
        else:
            print("On the board: update mode (chalet page Settings > Advanced > Firmware update, serial OTA, or the arming button held 8 s at power-on),")
            print("then join its hotspot <network>-Hub<N>-UPDATE, open http://192.168.4.1/ and send this file")
            print("(or from this PC, once it is on that hotspot: python tools/flash.py --ota-send --ota-file \"%s\")." % dst)
    if rc == 0 and a.monitor and not a.build_only:
        run_pio(["pio", "device", "monitor", "-b", "115200"] + (["-p", a.port] if a.port else []))
    sys.exit(rc)

if __name__ == "__main__":
    main()
