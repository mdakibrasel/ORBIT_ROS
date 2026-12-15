"""Run live jobs one after another and record them in the master queue log (the same START/END lines as the bash queues).

    .venv/Scripts/python.exe tools/live/run_queue.py [--detach] [--ignore-open] [--after=PHASE] PHASE name=script.py[,arg,...] ...

--after=PHASE waits until the master log says that phase is done or aborted.

An argument `env:KEY=VALUE` sets an environment variable for that job only. Only one extern controller may hold the
Webots port, so the jobs never overlap. The queue refuses to start while the master log shows a job that has no END
line, unless --ignore-open is given after checking that the job is really gone. Before each job it checks that this
project's Webots still runs. It never stops a running job. --detach runs the queue in its own process that survives the
calling session. Job output: results_live/queue_20261208/<name>.log.
"""
import os, re, subprocess, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
MASTER = os.path.join(ROOT, "results_live", "queue_20261208_master.log")
LOGS = os.path.join(ROOT, "results_live", "queue_20261208")


def open_jobs(text):
    """Names of jobs with a START line and no later END line."""
    running = []
    for line in text.splitlines():
        m = re.match(r"START \S+ (\S+)", line)
        if m: running.append(m.group(1))
        m = re.match(r"END (\S+)", line)
        if m and m.group(1) in running: running.remove(m.group(1))
    return running


def parse_job(job):
    """'name=script.py,a,env:K=V' -> (name, [script.py, a], {K: V}). With spaces in it, the job is split at the spaces
    instead, so an argument may contain commas."""
    name, spec = job.split("=", 1)
    parts = spec.split() if " " in spec else spec.split(",")
    env = dict(p[4:].split("=", 1) for p in parts if p.startswith("env:"))
    return name, [p for p in parts if not p.startswith("env:")], env


def phase_over(text, phase):
    """True when the log has an ALL DONE or ABORT line of exactly this phase."""
    return bool(re.search(rf"^(ALL DONE {re.escape(phase)}( |$)|ABORT \S+ {re.escape(phase)}:)", text, re.M))


def read_master():
    with open(MASTER, encoding="utf-8", errors="replace") as f: return f.read()


def note(line):
    with open(MASTER, "a", encoding="utf-8", newline="\n") as f: f.write(line + "\n")


def now(): return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


def main(argv):
    after = next((a[8:] for a in argv if a.startswith("--after=")), None)
    flags = {a for a in argv if a in ("--detach", "--ignore-open") or a.startswith("--after=")}
    rest = [a for a in argv if a not in flags]
    if len(rest) < 2 or "--help" in rest:
        print(__doc__); return 2
    phase, jobs = rest[0], [parse_job(j) for j in rest[1:]]
    sys.path.insert(0, ROOT)
    import orbit_webots
    left = open_jobs(read_master())
    if left and not after and "--ignore-open" not in flags:
        print("refused: the master log shows unfinished jobs:", left); return 3
    if "--detach" in flags:
        kw = {"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP | subprocess.DETACHED_PROCESS} if os.name == "nt" else {"start_new_session": True}
        p = subprocess.Popen([sys.executable, os.path.abspath(__file__), *[a for a in argv if a != "--detach"]], cwd=ROOT,
                             stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, **kw)
        print("detached queue pid", p.pid); return 0
    note(f"NOTE {now()} {phase} queued (run_queue.py pid {os.getpid()}{', waits for ' + after if after else ''}): {', '.join(n for n, _, _ in jobs)}")
    while after and not phase_over(read_master(), after): time.sleep(20)
    for name, cmd, extra in jobs:
        if not orbit_webots.status()["orbit_webots_running"]:
            note(f"ABORT {now()} {phase}: Webots not running before {name}"); return 1
        note(f"START {now()} {name}")
        with open(os.path.join(LOGS, name + ".log"), "wb") as out:
            code = subprocess.run([sys.executable] + cmd, cwd=ROOT, env=dict(os.environ, PYTHONUNBUFFERED="1", **extra),
                                  stdin=subprocess.DEVNULL, stdout=out, stderr=subprocess.STDOUT).returncode
        note(f"END {name} EXIT={code}")
        print(now(), name, "EXIT", code, flush=True)
    note(f"ALL DONE {phase} {now()}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
