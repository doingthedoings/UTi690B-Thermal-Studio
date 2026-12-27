#!/bin/sh
# USB Disk + external USB-C CDC-ACM root console (race-free, works with or without SD card)
touch /tmp/.usb_cam_switching
killall uvc-gadget 2>/dev/null
sleep 0.3
killall -9 uvc-gadget 2>/dev/null
sync
rmmod g_webcam.ko 2>/dev/null

cd /lib/modules/3.14.38-6UL_ga+ge4944a5/kernel/drivers/usb/gadget/
insmod u_serial.ko 2>/dev/null
insmod usb_f_acm.ko 2>/dev/null
insmod usb_f_mass_storage.ko 2>/dev/null
if [ -b /dev/mmcblk0p1 ]; then
    insmod g_acm_ms.ko file=/dev/mmcblk0p1 removable=1 stall=1 2>/dev/null
else
    insmod g_acm_ms.ko removable=1 stall=1 2>/dev/null
fi
cd - >/dev/null 2>&1
rm -f /tmp/.usb_cam_switching
