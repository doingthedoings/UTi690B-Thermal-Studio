#!/bin/sh
# USB Camera mode (race-free teardown of ttyGS0 before rmmod g_acm_ms)
touch /tmp/.usb_cam_switching
killall iray_stream.sh 2>/dev/null
for p in $(ps | awk '/getty.*ttyGS0/{print $1}'); do kill $p 2>/dev/null; done
if [ -e /dev/ttyGS0 ]; then
    /usr/bin/fuser -k /dev/ttyGS0 2>/dev/null
    sleep 0.3
    /usr/bin/fuser -k -9 /dev/ttyGS0 2>/dev/null
    i=0
    while [ $i -lt 10 ]; do
        /usr/bin/fuser /dev/ttyGS0 >/dev/null 2>&1 || break
        sleep 0.2
        i=$((i + 1))
    done
fi
rmmod g_acm_ms.ko 2>/dev/null
rmmod usb_f_mass_storage.ko 2>/dev/null
rmmod usb_f_acm.ko 2>/dev/null
rmmod u_serial.ko 2>/dev/null

cd /lib/modules/3.14.38-6UL_ga+ge4944a5/kernel/drivers/usb/gadget/
insmod g_webcam.ko streaming_maxpacket=1024 2>/dev/null
cd - >/dev/null 2>&1
./uvc-gadget </dev/null >/dev/null 2>&1 &
