"""Shared process registry for the separated simulator and web console.

Both services write to the same registry so `status` has one source of truth,
but every record is tagged with a service.  Stopping one service never touches
the other.
"""
import fcntl
import json
import os
import signal
import socket
import subprocess
import time
from pathlib import Path

from .paths import workspace_root

ROOT = workspace_root()
SIM = ROOT / "sim"
RUNTIME = SIM / "runtime"
REGISTRY = RUNTIME / "processes.json"
LOCK = RUNTIME / "supervisor.lock"
SERVICES = ("sim", "web", "flight")
# Records written before the split do not carry a service field.
WEB_RECORD_NAMES = {"web", "web_lan"}


def identity(pid):
    try:
        # comm may contain spaces; starttime is field 22, after the final ')'.
        fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
        return None if fields[0] == "Z" else fields[19]
    except OSError:
        return None


def records(path=REGISTRY):
    try:
        return json.loads(path.read_text())
    except FileNotFoundError:
        return []


def save(entries, path=REGISTRY):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(entries, indent=2) + "\n")


def service_of(record):
    service = record.get("service")
    if service in SERVICES:
        return service
    return "web" if record.get("name") in WEB_RECORD_NAMES else "sim"


def alive(record):
    return record.get("start") is not None and identity(record["pid"]) == record["start"]


def group_owned(record):
    if alive(record):
        return True
    # A Gazebo child can survive an unexpected PX4 exit. Identify the inherited
    # per-launch token before stopping an orphaned process group.
    if not record.get("token"):
        return False
    marker = f'UAL_SIM_INSTANCE={record["token"]}'.encode()
    for path in Path("/proc").glob("[0-9]*"):
        try:
            if os.getpgid(int(path.name)) == record["pid"] and marker in (path / "environ").read_bytes().split(b"\0"):
                return True
        except (OSError, ValueError):
            continue
    return False


def owned(service, path=REGISTRY):
    return [record for record in records(path) if service_of(record) == service and group_owned(record)]


def stop_service(service, path=REGISTRY):
    """Stop only the process groups belonging to one service."""
    entries = records(path)
    targets = [record for record in entries if service_of(record) == service]
    running = [record for record in targets if group_owned(record)]
    for record in reversed(running):
        try:
            os.killpg(record["pid"], signal.SIGTERM)
        except ProcessLookupError:
            pass
        time.sleep(0.4)
    if running:
        time.sleep(1)
    for record in running:
        try:
            os.killpg(record["pid"], signal.SIGKILL)
        except ProcessLookupError:
            pass
    if targets:
        save([record for record in entries if service_of(record) != service], path)
    return len(running)


class SupervisorLock:
    """Serialize registry changes between the simulator and web managers."""

    def __enter__(self):
        RUNTIME.mkdir(parents=True, exist_ok=True)
        self._handle = LOCK.open("w")
        try:
            fcntl.flock(self._handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self._handle.close()
            raise RuntimeError("另一条仿真管理命令正在执行，请稍后重试") from None
        return self

    def __exit__(self, *_exc):
        fcntl.flock(self._handle, fcntl.LOCK_UN)
        self._handle.close()


def check_port(port, kind, host="127.0.0.1"):
    with socket.socket(socket.AF_INET, kind) as sock:
        if kind == socket.SOCK_STREAM:
            # Match aiohttp's listener: old HTTP connections in TIME_WAIT must
            # not prevent a clean restart, while active listeners still conflict.
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind((host, port))
        except OSError as error:
            raise RuntimeError(f"端口 {port} 已被占用，请先停止对应服务") from error


def browse_url(host, port):
    """Address a locally started gateway; wildcard hosts use loopback."""
    target = "127.0.0.1" if host in ("", "0.0.0.0") else host
    literal = f"[{target}]" if ":" in target else target
    return f"http://{literal}:{port}"


def topic_root(namespace):
    """Match PX4's default namespace (empty) or a named namespace."""
    namespace = (namespace or "").strip("/")
    return f"/{namespace}" if namespace else ""


def print_lan_urls(port, host=None):
    """Show current physical network addresses, excluding Docker/VPN adapters."""
    host = host if host is not None else os.environ.get("UAL_WEB_HOST", "0.0.0.0")
    if host == "127.0.0.1":
        return
    if host not in ("", "0.0.0.0"):
        print(f"手机同 Wi-Fi 访问：http://{host}:{port}")
        return
    try:
        interfaces = json.loads(subprocess.check_output(
            ["ip", "-j", "-4", "address", "show", "up"], text=True, timeout=2))
        for interface in interfaces:
            ifname = interface.get("ifname")
            if not ifname:
                # Some iproute2 versions emit an empty object for a stale link.
                continue
            if not (Path("/sys/class/net") / ifname / "device").exists():
                continue
            for address in interface.get("addr_info", []):
                if address.get("scope") == "global" and address.get("local"):
                    print(f'手机同 Wi-Fi 访问：http://{address["local"]}:{port}')
    except (OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError):
        pass
