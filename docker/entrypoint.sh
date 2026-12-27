#!/bin/bash
# compose.yaml sets MODE to headless, desktop or test. Extra options are passed on,
# for example "laps:=3". Anything else is run as a normal command.
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash

case "$1" in
  "" | *:=* | -*) mode="${MODE:-headless}" ;;
  *) mode="$1"; shift ;;
esac

case "$mode" in
  headless)
    exec ros2 launch warehouse_patrol patrol.launch.py gui:=false "$@"
    ;;
  desktop)
    # A virtual screen, shared with your browser at http://localhost:6080
    export DISPLAY=:1
    Xvfb :1 -screen 0 1600x900x24 +extension GLX > /tmp/xvfb.log 2>&1 &
    until [ -e /tmp/.X11-unix/X1 ]; do sleep 0.2; done
    openbox --config-file /openbox.xml > /tmp/openbox.log 2>&1 &
    x11vnc -display :1 -forever -shared -nopw -quiet > /tmp/x11vnc.log 2>&1 &
    websockify --web /usr/share/novnc 6080 localhost:5900 > /tmp/novnc.log 2>&1 &
    echo "Open http://localhost:6080/vnc.html?autoconnect=1&resize=scale"
    exec ros2 launch warehouse_patrol patrol.launch.py gui:=true "$@"
    ;;
  test)
    exec python3 -m pytest -p no:cacheprovider src/warehouse_patrol/test "$@"
    ;;
  *)
    exec "$mode" "$@"
    ;;
esac
