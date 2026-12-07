"""Record what Webots prints to its console while it loads the ORBIT world (warnings and errors of the world file).

    python tools/webots_console_log.py --out results_experiments/world_warnings_<stamp>/after.txt [--port N] [--wait 45]

On Windows, Webots writes these messages to the console it was started from, not to a redirected stdout/stderr pipe (a
redirected run leaves an empty file). This starts Webots in a console of its own (minimised, simulation paused, no
controller), waits until loading has finished, reads the console's screen buffer, writes it to --out and closes that
Webots. Any other Webots instance is left alone. Windows only.
"""
import argparse, ctypes, ctypes.wintypes as W, os, subprocess, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


def read_console(pid):
    k = ctypes.windll.kernel32
    k.FreeConsole()
    if not k.AttachConsole(pid):
        raise OSError(f"AttachConsole({pid}) failed: {ctypes.GetLastError()}")
    try:
        h = k.CreateFileW("CONOUT$", 0xC0000000, 3, None, 3, 0, None)

        class COORD(ctypes.Structure): _fields_ = [("X", W.SHORT), ("Y", W.SHORT)]

        class SMALL_RECT(ctypes.Structure): _fields_ = [("L", W.SHORT), ("T", W.SHORT), ("R", W.SHORT), ("B", W.SHORT)]

        class CSBI(ctypes.Structure):
            _fields_ = [("size", COORD), ("cursor", COORD), ("attr", W.WORD), ("window", SMALL_RECT), ("max", COORD)]
        info = CSBI()
        if not k.GetConsoleScreenBufferInfo(h, ctypes.byref(info)):
            raise OSError(f"GetConsoleScreenBufferInfo failed: {ctypes.GetLastError()}")
        width, last = info.size.X, info.cursor.Y
        lines = []
        for y in range(last + 1):
            buf = ctypes.create_unicode_buffer(width)
            n = W.DWORD()
            k.ReadConsoleOutputCharacterW(h, buf, width, COORD(0, y), ctypes.byref(n))
            lines.append(buf.value[:n.value].rstrip())
        k.CloseHandle(h)
        return lines
    finally:
        k.FreeConsole()


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", required=True)
    ap.add_argument("--port", type=int, default=None,
                    help="default: a free port from 21335 up, apart from the ORBIT default 21235")
    ap.add_argument("--wait", type=float, default=45.0)
    ap.add_argument("--world", default=None)
    a = ap.parse_args()
    import orbit_webots, psutil
    from orbit_ros import ports
    if a.port is None:
        a.port = ports.choose_port(ports.DEFAULT_PORT + 100)
    exe = orbit_webots.find_webots()
    world = a.world or orbit_webots.WORLD
    si = subprocess.STARTUPINFO(); si.dwFlags |= subprocess.STARTF_USESHOWWINDOW; si.wShowWindow = 7   # SW_SHOWMINNOACTIVE
    p = subprocess.Popen([exe, "--batch", "--mode=pause", "--minimize", "--stdout", "--stderr", f"--port={a.port}", world],
                         creationflags=subprocess.CREATE_NEW_CONSOLE, startupinfo=si)
    t0 = time.time()
    time.sleep(a.wait)
    lines = read_console(p.pid)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out, "w", encoding="utf-8") as f:
        f.write(f"# Webots console while loading {os.path.relpath(world, ROOT)} ({exe}, port {a.port}, read after {a.wait:.0f} s)\n")
        f.write("\n".join(lines).rstrip() + "\n")
    # close only this Webots: the launcher and its children
    procs = [psutil.Process(p.pid)] + psutil.Process(p.pid).children(recursive=True)
    for q in procs:
        try: q.terminate()
        except psutil.NoSuchProcess: pass
    psutil.wait_procs(procs, timeout=15)
    warn = [l for l in lines if "WARNING" in l.upper() or "ERROR" in l.upper()]
    print(f"{len(lines)} console lines, {len(warn)} warning/error lines -> {a.out} ({time.time() - t0:.0f} s)")
    for l in warn: print("  " + l)
    return 0


if __name__ == "__main__":
    sys.exit(main())
