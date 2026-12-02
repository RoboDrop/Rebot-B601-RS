"""Run the Python unittest suite in parallel processes, one shard per test class.

Large classes are split into shards of at most SHARD tests. Each shard runs
in its own interpreter (as `python -m unittest <ids>`), so no test shares
process state it did not share before. Output is printed for failing shards.
"""
import os
import subprocess
import sys
import time
import unittest
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SHARD = 8


def shards():
    groups = {}

    def walk(suite):
        for item in suite:
            if isinstance(item, unittest.TestSuite):
                walk(item)
            else:
                # Import failures surface as one synthetic test; run its module.
                test_id = item.id()
                key = test_id.rsplit(".", 1)[0]
                if type(item).__name__ == "_FailedTest":
                    test_id = key = "tests." + test_id.rsplit(".", 1)[1]
                groups.setdefault(key, []).append(test_id)

    walk(unittest.defaultTestLoader.discover("tests", top_level_dir=str(ROOT)))
    work = []
    for ids in groups.values():
        work += [ids[i:i + SHARD] for i in range(0, len(ids), SHARD)]
    # Start the biggest shards first so they do not finish last.
    return sorted(work, key=len, reverse=True)


def run(ids):
    began = time.monotonic()
    # Like `unittest discover -s tests`, tests may import their siblings directly.
    path = os.pathsep.join(filter(None, [str(ROOT / "tests"), str(ROOT), os.environ.get("PYTHONPATH")]))
    result = subprocess.run([sys.executable, "-m", "unittest", *ids], cwd=ROOT,
                            env={**os.environ, "PYTHONPATH": path},
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    return ids, result.returncode, result.stdout, time.monotonic() - began


def main():
    os.chdir(ROOT)
    began = time.monotonic()
    work = shards()
    jobs = int(os.environ.get("REBOT_TEST_JOBS", max(1, min(8, (os.cpu_count() or 2) - 2))))
    failed = []
    with ThreadPoolExecutor(jobs) as pool:
        for future in as_completed([pool.submit(run, ids) for ids in work]):
            ids, code, output, seconds = future.result()
            label = ids[0].rsplit(".", 1)[0] if len(ids) > 1 else ids[0]
            print(f"{'ok  ' if code == 0 else 'FAIL'} {seconds:6.1f}s {len(ids):3d} tests  {label}", flush=True)
            if code:
                failed.append((label, output))
    for label, output in failed:
        print(f"\n===== {label} =====\n{output}")
    total = sum(len(ids) for ids in work)
    print(f"\n{total} tests in {len(work)} shards, {jobs} jobs, {time.monotonic() - began:.1f}s: "
          + (f"{len(failed)} shard(s) FAILED" if failed else "OK"))
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
