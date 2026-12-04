"""Keep the existing process-group manager attached to the container lifecycle."""
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from px4_sim import alive, records

stopping = False


def stop_requested(signum, frame):
    global stopping
    stopping = True


def main():
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, stop_requested)
    command = [str(ROOT / "scripts/px4_sim.sh"), "start", "--headless"]
    if os.environ.get("UAL_SIM_NO_WEB") == "1":
        command.append("--no-web")
    starter = subprocess.Popen(command)
    try:
        while starter.poll() is None and not stopping:
            time.sleep(0.2)
        if stopping:
            starter.terminate()
            starter.wait(timeout=10)
            return 0
        if starter.returncode:
            return starter.returncode
        reported = set()
        while not stopping:
            processes = records()
            failed = {record["name"] for record in processes if not alive(record)}
            if not processes or len(failed) == len(processes):
                print("仿真进程已全部退出；请检查 sim/logs/。", flush=True)
                return 1
            if failed - reported:
                print(f"进程退出：{sorted(failed)}；保留其他进程执行机载应急/PX4 失联处置。", flush=True)
            reported = failed
            # A web/watchdog/executor failure must not tear down the surviving
            # onboard safety logic or PX4's native offboard-loss landing.
            # The healthcheck reports degradation; only an explicit container
            # stop tears down the remaining process groups.
            time.sleep(1)
        return 0
    finally:
        subprocess.run([str(ROOT / "scripts/px4_sim.sh"), "stop"], check=False)


if __name__ == "__main__":
    sys.exit(main())
