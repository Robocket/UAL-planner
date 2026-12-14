"""Wait for real camera samples, then record a standard SQLite3 ROS 2 bag."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time
import uuid

from .config import Recording


def wait_for_camera(settings, stop):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs import msg as messages

    context = Context()
    rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('ual_record_waiter_' + uuid.uuid4().hex[:8], context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    pending = set(settings.required_topics)
    subscriptions = []

    def seen(name):
        # Exactly one callback argument: rclpy otherwise treats a second
        # default argument as MessageInfo and overwrites the captured name.
        return lambda _message: pending.discard(name)

    for name, kind in settings.required_topics.items():
        subscriptions.append(node.create_subscription(
            getattr(messages, kind), name, seen(name), qos_profile_sensor_data))
    print('等待相机图像与内参：\n  ' + '\n  '.join(sorted(pending)), flush=True)
    try:
        deadline = time.monotonic() + settings.startup_timeout
        while pending and not stop.is_set() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.1)
        if stop.is_set():
            return False
        if pending:
            raise RuntimeError('等待相机数据超时，未收到：' + ', '.join(sorted(pending)))
        return True
    finally:
        executor.shutdown()
        node.destroy_node()
        context.try_shutdown()


def finish_process(process):
    """Give rosbag2 SIGINT so it flushes storage and writes metadata.yaml."""
    if process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    try:
        return process.wait(timeout=20)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        raise RuntimeError('录包进程未能正常结束；保留现有文件，请检查/修复 bag') from None


def validate_recording(settings):
    import yaml

    metadata = Path(settings.output)/'metadata.yaml'
    if not metadata.is_file():
        raise RuntimeError(f'未生成 metadata.yaml，录包未正常完成：{settings.output}')
    info = yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
    counts = {t['topic_metadata']['name']: t['message_count']
              for t in info['topics_with_message_count']}
    missing = [name for name in settings.required_topics if counts.get(name, 0) <= 0]
    if missing:
        raise RuntimeError('录包缺少有效相机消息（文件已保留）：' + ', '.join(missing))
    return counts


def record(settings, stop):
    output = Path(settings.output)
    if output.exists():
        raise FileExistsError(f'拒绝覆盖已有录包：{output}')
    if not wait_for_camera(settings, stop):
        print('已取消，尚未创建录包。', flush=True)
        return
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='ual-record-qos-') as folder:
        qos = Path(folder)/'qos.yaml'
        qos.write_text('/tf_static:\n  history: keep_last\n  depth: 100\n'
                       '  reliability: reliable\n  durability: transient_local\n')
        command = ['ros2', 'bag', 'record', '--storage', 'sqlite3', '--output', str(output),
                   '--disable-keyboard-controls', '--qos-profile-overrides-path', str(qos),
                   '--topics', *settings.topics]
        print(f'开始录制：{output}\n按 Ctrl+C 停止并保存。', flush=True)
        process = subprocess.Popen(command, start_new_session=True)
        started = time.monotonic()
        requested_stop = False
        try:
            while process.poll() is None:
                if stop.is_set() or (settings.duration and time.monotonic() - started >= settings.duration):
                    requested_stop = True
                    break
                time.sleep(.1)
        finally:
            code = finish_process(process)
        if code != 0 and not (requested_stop and code in {-signal.SIGINT, 130}):
            raise RuntimeError(f'rosbag2 录制失败，退出码 {code}；已保留现有文件：{output}')
    counts = validate_recording(settings)
    print(f'录包已保存：{output}\n相机话题消息数：' + json.dumps(
        {name: counts[name] for name in settings.required_topics}), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--settings', required=True, help='Internal recording configuration JSON')
    args = parser.parse_args()
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_args: stop.set())
    try:
        record(Recording(**json.loads(args.settings)), stop)
    except (ValueError, RuntimeError, OSError) as error:
        parser.exit(1, f'录包失败：{error}\n')


if __name__ == '__main__':
    main()
