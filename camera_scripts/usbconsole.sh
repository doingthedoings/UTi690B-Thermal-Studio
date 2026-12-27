#!/bin/sh
# Respawned by /etc/inittab (PID 1) so it never inherits /dev/video* FDs
while true; do
    if [ -e /dev/ttyGS0 ] && [ ! -e /tmp/.usb_cam_switching ]; then
        /sbin/getty -L ttyGS0 115200 vt100
    fi
    sleep 1
done
