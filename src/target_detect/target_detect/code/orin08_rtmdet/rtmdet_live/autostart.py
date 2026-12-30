#!/usr/bin/env python3
"""Supervise the existing D455 RTMDet entry point and its on-boot recording."""

from contextlib import contextmanager
import fcntl
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time


DATA = Path("/root/data")
LIVE = DATA / "rtmdet_live"
MODEL = DATA / "detr_edge_20261205/deploy_epoch35_orin08"
RECORDINGS = DATA / "rtmdet_recordings"
PID_FILE = Path("/run/lock/rtmdet-autostart.pid")
ROS_SETUP = "/opt/ros/noetic/setup.bash"
ROS_MASTER = "http://127.0.0.1:11321"
TOPICS = (
    "/camera/color/image_raw",
    "/rtmdet_tiny/annotated/compressed",
    "/rtmdet_tiny/stats",
    "/rtmdet_tiny/gpu_usage",
)
MIN_FREE = 5 * 1024**3
RESUME_FREE = 6 * 1024**3
RECORD_SECONDS = 60
SYNC_SECONDS = 5
STOPPING = threading.Event()


def ros_command(*args):
    return ["bash", "-c", f'source {ROS_SETUP} && exec "$@"', "rtmdet-ros", *args]


def end_process(process, sig, timeout):
    if process.poll() is not None:
        return
    process.send_signal(sig)
    try:
        process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait()
        print(f"Forced shutdown of PID {process.pid}", file=sys.stderr)


def wait_for_image(live, env):
    deadline = time.monotonic() + 135
    while not STOPPING.is_set():
        if live.poll() is not None:
            raise RuntimeError(f"D455/RTMDet exited with status {live.returncode}")
        try:
            with socket.create_connection(("127.0.0.1", 11321), timeout=0.25):
                break
        except OSError:
            if time.monotonic() >= deadline:
                raise RuntimeError("ROS master did not start")
            STOPPING.wait(0.25)
    else:
        return

    with subprocess.Popen(
        ros_command("rostopic", "echo", "-n", "1", "--noarr", TOPICS[1]),
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True,
    ) as probe:
        try:
            while not STOPPING.wait(0.25):
                if live.poll() is not None:
                    raise RuntimeError(f"D455/RTMDet exited with status {live.returncode}")
                if probe.poll() == 0:
                    return
                if probe.returncode is not None or time.monotonic() >= deadline:
                    raise RuntimeError("No annotated image received during startup")
        finally:
            end_process(probe, signal.SIGTERM, timeout=2)


def sync_path(path):
    fd = os.open(path, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def sync_recording(output, *names):
    for name in names:
        try:
            sync_path(output / name)
        except FileNotFoundError:
            pass
    sync_path(output)


def recover_bags():
    pending = list(RECORDINGS.glob("*_boot_*/rtmdet_rgb_annotated*.bag.active"))
    pending.extend(RECORDINGS.glob("rtmdet_[0-9]*/rtmdet_[0-9]*.bag.active"))
    for active in sorted(pending):
        if STOPPING.is_set():
            return
        recovered = active.with_suffix("")
        if recovered.exists() or active.is_symlink() or active.parent.is_symlink():
            continue
        if shutil.disk_usage(RECORDINGS).free < MIN_FREE + active.stat().st_size:
            print(f"Deferred bag recovery for low disk space: {active}", file=sys.stderr)
            continue
        try:
            with tempfile.TemporaryDirectory(prefix=".reindex-", dir=active.parent) as staging:
                subprocess.run(
                    ros_command("rosbag", "reindex", "--quiet", "--output-dir", staging, str(active)),
                    timeout=40, check=True,
                )
                candidate = Path(staging) / active.name
                subprocess.run(
                    ros_command(
                        "/usr/bin/python3", "-c",
                        "import sys, rosbag\n"
                        "with rosbag.Bag(sys.argv[1]) as bag:\n"
                        "    if bag.get_message_count() == 0:\n"
                        "        sys.exit('No recoverable messages')\n"
                        "    next(bag.read_messages(raw=True))\n", str(candidate),
                    ), timeout=10, check=True,
                )
                sync_path(candidate)
                candidate.rename(recovered)
                sync_path(active.parent)
                print(f"Recovered bag from interrupted recording: {recovered}")
        except (OSError, subprocess.SubprocessError) as error:
            print(f"Could not recover {active}: {error}", file=sys.stderr)


def write_state(state, value):
    with tempfile.NamedTemporaryFile(mode="w", dir=state.parent, prefix=state.name,
                                     delete=False) as pending:
        pending.write(f"{value}\n")
        pending.flush()
        os.fsync(pending.fileno())
    os.replace(pending.name, state)
    sync_path(state.parent)


def next_recording_directory():
    state = RECORDINGS / ".rtmdet-recording-sequence"
    previous = int(state.read_text()) if state.exists() else 0
    for path in RECORDINGS.glob("rtmdet_*"):
        suffix = path.name[len("rtmdet_"):]
        if suffix.isdecimal():
            previous = max(previous, int(suffix))
    number = previous + 1
    output = RECORDINGS / f"rtmdet_{number}"
    output.mkdir(mode=0o700)
    owner = DATA.stat()
    os.chown(output, owner.st_uid, owner.st_gid)
    write_state(state, number)
    return output


def record(live, env):
    output = next_recording_directory()
    bag_name = f"{output.name}.bag"
    usage_name = "resource_usage.csv"
    print(f"Recording to {output}")
    with subprocess.Popen(
        ["/usr/bin/python3", "-u", str(LIVE / "resource_monitor.py"), str(output)],
        start_new_session=True,
    ) as monitor:
        try:
            with subprocess.Popen(
                ros_command(
                    "/opt/ros/noetic/lib/rosbag/record", "--min-space=5G",
                    "-O", str(output / bag_name), *TOPICS,
                ),
                env=env, start_new_session=True,
            ) as bag:
                start = time.monotonic()
                deadline = start + RECORD_SECONDS
                next_sync = start + SYNC_SECONDS
                try:
                    while not STOPPING.is_set() and time.monotonic() < deadline:
                        if shutil.disk_usage(RECORDINGS).free <= MIN_FREE:
                            print("Closing bag early for low disk space.", file=sys.stderr)
                            break
                        for name, process in (("D455/RTMDet", live), ("rosbag", bag), ("CPU sampler", monitor)):
                            if process.poll() is not None:
                                raise RuntimeError(f"{name} exited with status {process.returncode}")
                        if time.monotonic() >= next_sync:
                            sync_recording(output, f"{bag_name}.active", usage_name)
                            next_sync = time.monotonic() + SYNC_SECONDS
                        STOPPING.wait(min(0.25, max(0, deadline - time.monotonic())))
                finally:
                    end_process(bag, signal.SIGINT, timeout=20)
        finally:
            end_process(monitor, signal.SIGTERM, timeout=5)
            sync_recording(output, bag_name, f"{bag_name}.active", usage_name, "resource_summary.json")
    if not (output / bag_name).is_file() or (output / f"{bag_name}.active").exists():
        raise RuntimeError(f"Bag did not close cleanly: {output}")
    print(f"Recording saved: {output / bag_name}; detection remains live.")


def record_on_boot(live, env):
    boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    state = RECORDINGS / ".rtmdet-recording-window"
    # Read the boot ID from both the existing duration state and the new marker.
    if state.exists() and state.read_text().split(maxsplit=1)[:1] == [boot_id]:
        print("Boot recording already attempted; detection remains live.")
        return
    if shutil.disk_usage(RECORDINGS).free < RESUME_FREE:
        print("Recording waiting for 6 GiB of free disk space; detection remains live.")
    while not STOPPING.is_set() and shutil.disk_usage(RECORDINGS).free < RESUME_FREE:
        if live.poll() is not None:
            raise RuntimeError(f"D455/RTMDet exited with status {live.returncode}")
        STOPPING.wait(1)
    if not STOPPING.is_set():
        write_state(state, boot_id)
        record(live, env)


@contextmanager
def lock_directory(directory):
    fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield
    finally:
        os.close(fd)


def supervise():
    with lock_directory(DATA):
        if not RECORDINGS.exists():
            RECORDINGS.mkdir()
            owner = DATA.stat()
            os.chown(RECORDINGS, owner.st_uid, owner.st_gid)
        with lock_directory(RECORDINGS):
            recover_bags()
            run_pipeline()


def run_pipeline():
    with tempfile.TemporaryDirectory(
        prefix="orin08-rtmdet-boot.",
    ) as workdir:
        with socket.socket() as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("127.0.0.1", 11321))

        stage = Path(workdir)
        for name in ("d455_rgb.launch", "live_entrypoint.sh", "rtmdet_live_node.py"):
            shutil.copy2(LIVE / name, stage)
        shutil.copytree(LIVE / "foxglove_overlay", stage / "foxglove_overlay", symlinks=True)
        env = dict(os.environ, ROS_MASTER_URI=ROS_MASTER, ROS_IP="127.0.0.1",
                   RTMDET_OPTIONAL_FOXGLOVE="1",
                   ROS_LOG_DIR=str(stage / "ros_logs"))
        env.pop("ROS_HOSTNAME", None)

        with subprocess.Popen(
            ["bash", str(stage / "live_entrypoint.sh"), str(MODEL), "0.0.0.0"],
            env=env, start_new_session=True,
        ) as live:
            try:
                wait_for_image(live, env)
                record_on_boot(live, env)
                while not STOPPING.wait(1):
                    if live.poll() is not None:
                        raise RuntimeError(f"D455/RTMDet exited with status {live.returncode}")
            finally:
                end_process(live, signal.SIGTERM, timeout=65)


def run():
    signal.signal(signal.SIGTERM, lambda *_: STOPPING.set())
    signal.signal(signal.SIGINT, lambda *_: STOPPING.set())
    with PID_FILE.open("a+") as pid_file:
        fcntl.flock(pid_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        pid_file.seek(0)
        pid_file.truncate()
        pid_file.write(str(os.getpid()))
        pid_file.flush()
        supervise()


def stop():
    with PID_FILE.open("a+") as pid_file:
        deadline = time.monotonic() + 2
        while True:
            try:
                fcntl.flock(pid_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
                return
            except BlockingIOError:
                pass
            pid_file.seek(0)
            pid = pid_file.read()
            if pid.isdecimal() and Path(f"/proc/{pid}/cmdline").exists():
                try:
                    command = Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")
                    if command[2:5] == [os.fsencode(LIVE / "autostart.py"), b"run", b""]:
                        os.kill(int(pid), signal.SIGTERM)
                        fcntl.flock(pid_file, fcntl.LOCK_EX)
                        return
                except ProcessLookupError:
                    return
                except FileNotFoundError:
                    continue
            if time.monotonic() >= deadline:
                raise RuntimeError("Cannot locate the active RTMDet supervisor")
            time.sleep(0.05)


if __name__ == "__main__":
    {"run": run, "stop": stop}[sys.argv[1]]()
