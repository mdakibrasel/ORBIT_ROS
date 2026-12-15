"""Wait for a queued live job to log something new (read only; starts and touches nothing).

    .venv/Scripts/python.exe tools/live/wait_queue.py JOB [SECONDS]

Returns when the job log grows, when the master log gets "END JOB", or after SECONDS (default 585). Prints the new text.
"""
import datetime, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
LIVE = os.path.join(ROOT, "results_live")


def read(path):
    try:
        with open(path, encoding="utf-8", errors="replace") as f: return f.read()
    except OSError:
        return ""


def main(argv):
    if not argv or argv[0] in ("-h", "--help"):
        print(__doc__); return 2
    master, log = os.path.join(LIVE, "queue_20261208_master.log"), os.path.join(LIVE, "queue_20261208", argv[0] + ".log")
    limit = float(argv[1]) if len(argv) > 1 else 585
    m0, j0, end = len(read(master)), len(read(log)), time.time() + limit
    if read(master).rfind(f"END {argv[0]} ") > read(master).rfind(f" {argv[0]}\n"): end = 0     # it ended before this call
    while time.time() < end:
        if f"END {argv[0]} " in read(master)[m0:] or len(read(log)) > j0: break
        time.sleep(5)
    print(datetime.datetime.now(datetime.timezone.utc).strftime("%H:%M:%SZ"))
    print(read(master)[m0:], read(log)[j0:][-3000:], sep="\n")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
