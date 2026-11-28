#!/bin/bash
# Start a virtual display and serve it over noVNC on port 6080, then run "$@".
set -e
Xvfb :1 -screen 0 1920x1080x24 >/tmp/xvfb.log 2>&1 &
sleep 1
fluxbox >/tmp/fluxbox.log 2>&1 &
x11vnc -display :1 -forever -shared -nopw -quiet >/tmp/x11vnc.log 2>&1 &
websockify --web /usr/share/novnc 6080 localhost:5900 >/tmp/novnc.log 2>&1 &
echo "Viewer: http://localhost:6080/vnc.html?autoconnect=1&resize=scale"
exec "$@"
