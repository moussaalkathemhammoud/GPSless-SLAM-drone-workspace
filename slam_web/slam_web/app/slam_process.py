import subprocess
import signal
import os
import time
from pathlib import Path

from .slam_backend import get_backend

BASE_DIR = Path(__file__).resolve().parent.parent  # ~/slam_web

slam_process = None

# Selected by SLAM_BACKEND (lio_sam | orb_slam3), see slam_backend.py.
BACKEND = get_backend()
LOG_PATH = str(BACKEND.log_path)
_slam_log_fh = None


def is_running():
    global slam_process
    return slam_process is not None and slam_process.poll() is None

def start_slam():
    global slam_process, _slam_log_fh

    if slam_process is not None:
        if slam_process.poll() is None:
            return {"ok": False, "msg": "SLAM already running"}
        # stale handle (process exited)
        slam_process = None

    os.makedirs(os.path.dirname(LOG_PATH), exist_ok=True)
    _slam_log_fh = open(LOG_PATH, "a", buffering=1)
    try:
        slam_process = subprocess.Popen(
            BACKEND.cmd,
            cwd=str(BACKEND.cwd),
            stdout=_slam_log_fh,
            stderr=_slam_log_fh,
            preexec_fn=os.setsid
        )
    except OSError as e:
        return {"ok": False, "msg": f"SLAM ({BACKEND.name}) failed to start: {e}", "log": LOG_PATH}

    # Quick health check: if it exits immediately, surface it.
    # (run_lio_sam.sh needs about a second to find out that ROS 2 / Docker are missing.)
    time.sleep(1.5 if BACKEND.name == "lio_sam" else 0.2)
    rc = slam_process.poll()
    if rc is not None:
        pid = slam_process.pid
        slam_process = None
        return {
            "ok": False,
            "msg": f"SLAM ({BACKEND.name}) failed to start (exit code {rc})",
            "slam_pid": pid,
            "log": LOG_PATH,
        }

    return {
        "ok": True,
        "msg": f"SLAM ({BACKEND.name}) started",
        "slam_pid": slam_process.pid,
        "log": LOG_PATH,
    }


def stop_slam():
    global slam_process, _slam_log_fh

    if slam_process:
        try:
            os.killpg(os.getpgid(slam_process.pid), signal.SIGINT)
            # Give SLAM a moment to save its outputs, then make sure it is gone.
            slam_process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(os.getpgid(slam_process.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass
        slam_process = None
    if _slam_log_fh:
        try:
            _slam_log_fh.close()
        finally:
            _slam_log_fh = None

    return {"ok": True, "msg": "SLAM stopped"}

def slam_status():
    running = slam_process is not None and slam_process.poll() is None
    returncode = None if running or slam_process is None else slam_process.poll()
    return {
        "running": running,
        "backend": BACKEND.name,
        "pid": None if slam_process is None else slam_process.pid,
        "returncode": returncode,
        "log": LOG_PATH
    }
