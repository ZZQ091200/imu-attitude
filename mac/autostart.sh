#!/bin/bash
# Usage: bash autostart.sh install | uninstall | status
L=com.zhangzongqi.imu-receiver
SRC="$(cd "$(dirname "$0")" && pwd)/$L.plist"
DST="$HOME/Library/LaunchAgents/$L.plist"
case "$1" in
  install)
    lsof -ti tcp:8765 -sTCP:LISTEN | xargs kill 2>/dev/null; sleep 1   # stop a manually started receiver
    cp "$SRC" "$DST" && launchctl bootstrap gui/$(id -u) "$DST" && echo "installed: receiver now runs at login"
    ;;
  uninstall)
    launchctl bootout gui/$(id -u)/$L 2>/dev/null; rm -f "$DST" && echo "removed"
    ;;
  status)
    launchctl print gui/$(id -u)/$L 2>/dev/null | grep -E "state =|pid =" || echo "not installed"
    tail -5 "$(dirname "$SRC")/receiver.log"
    ;;
  *) echo "usage: bash autostart.sh install|uninstall|status" ;;
esac
