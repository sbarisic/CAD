"""Run an Open Cascade worker with hard memory and time limits."""

from __future__ import annotations

import subprocess
import sys
from time import monotonic, sleep

import psutil


def main() -> int:
    if len(sys.argv) < 2:
        raise SystemExit("usage: resource_guard.py COMMAND [ARG ...]")

    process = subprocess.Popen(sys.argv[1:])
    monitored = psutil.Process(process.pid)
    memory_limit = 1024 * 1024 * 1024
    deadline = monotonic() + 300.0
    peak = 0

    while process.poll() is None:
        try:
            family = [monitored, *monitored.children(recursive=True)]
        except psutil.NoSuchProcess:
            family = []
        resident = 0
        for member in family:
            try:
                resident += member.memory_info().rss
            except psutil.NoSuchProcess:
                pass
        peak = max(peak, resident)
        if resident > memory_limit or monotonic() > deadline:
            for member in reversed(family):
                try:
                    member.kill()
                except psutil.NoSuchProcess:
                    pass
            process.wait(timeout=5)
            reason = "memory limit" if resident > memory_limit else "timeout"
            print(f"Worker stopped: {reason}; peak={peak / 1024**2:.0f} MB")
            return 2
        sleep(0.2)

    result = process.wait(timeout=5)
    print(f"Peak worker memory: {peak / 1024**2:.0f} MB")
    return result


if __name__ == "__main__":
    raise SystemExit(main())
