"""Read-only probes: never send flight commands or claim a browser session."""
import json
import os
import sys
import urllib.request
from pathlib import Path


def main():
    if sys.argv[1] == "sim":
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
        from px4_sim import alive, records
        processes = records()
        if not processes or not all(alive(record) for record in processes):
            return 1
        if os.environ.get("UAL_SIM_NO_WEB") == "1":
            return 0
    host = os.environ.get("UAL_WEB_HOST", "0.0.0.0")
    host = "127.0.0.1" if host == "0.0.0.0" else host
    port = int(os.environ.get("UAL_WEB_PORT", "8765"))
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with opener.open(f"http://{host}:{port}/api/status", timeout=2) as response:
        state = json.load(response)
    # A standalone ground gateway is healthy while waiting for the aircraft.
    return int(sys.argv[1] == "sim" and not state.get("connected"))


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError):
        sys.exit(1)
