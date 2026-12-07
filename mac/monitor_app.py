#!/usr/bin/env python3
"""IMU Monitor desktop window.

The BLE receiver normally runs in the background as a LaunchAgent
(com.zhangzongqi.imu-receiver) so reports are logged even when this window is
closed. If it is not running, this app starts it itself.
"""
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

import webview

HERE = Path(__file__).resolve().parent
URL = "http://127.0.0.1:8765"


def receiver_up() -> bool:
    try:
        with socket.create_connection(("127.0.0.1", 8765), timeout=0.5):
            return True
    except OSError:
        return False


def start_receiver():
    log = open(HERE / "receiver.log", "a")
    # own session: keeps running (and logging) after this window is closed
    subprocess.Popen([sys.executable, "-u", str(HERE / "receiver.py")], cwd=HERE,
                     stdout=log, stderr=log, stdin=subprocess.DEVNULL, start_new_session=True)


def watchdog():
    """Restart the receiver whenever it is not running (e.g. it was stopped elsewhere)."""
    while True:
        time.sleep(5)
        if not receiver_up():
            time.sleep(3)            # give a starting receiver/LaunchAgent a moment
            if not receiver_up():
                start_receiver()
                time.sleep(10)


def main():
    if not receiver_up():
        start_receiver()
        for _ in range(50):
            if receiver_up():
                break
            time.sleep(0.2)
    threading.Thread(target=watchdog, daemon=True).start()
    webview.create_window("IMU Monitor", URL, width=1280, height=860, min_size=(720, 560))
    webview.start()


if __name__ == "__main__":
    main()
