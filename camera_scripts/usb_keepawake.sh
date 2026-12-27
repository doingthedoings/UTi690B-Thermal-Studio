#!/bin/sh
# Keep UTi260B/UTi690B awake while connected over USB (data OR charging),
# while preserving normal Auto Power Off when running on battery.
# Verified V1.2.28 UTi260B_Thermal (file size 1290882 bytes):
#   powerOffCount @ 0x00183358 (bs=4 seek=396502)
#   usbCharge     @ 0x00183368 (bs=1 skip=1586024)
while true; do
    PID=$(pidof UTi260B_Thermal 2>/dev/null | awk '{print $1}')
    if [ -n "$PID" ] && [ -r "/proc/$PID/mem" ]; then
        SZ=$(wc -c < /root/UTi260B_Thermal 2>/dev/null)
        if [ "$SZ" = "1290882" ]; then
            AWAKE=0
            UDC=$(cat /sys/class/udc/ci_hdrc.0/state 2>/dev/null)
            if [ "$UDC" = "configured" ]; then
                AWAKE=1
            else
                CHG=$(dd if="/proc/$PID/mem" bs=1 skip=1586024 count=1 2>/dev/null | od -An -tu1 | tr -d ' ')
                if [ "$CHG" = "1" ]; then
                    AWAKE=1
                fi
            fi
            if [ "$AWAKE" = "1" ]; then
                dd if=/dev/zero of="/proc/$PID/mem" bs=4 seek=396502 count=1 conv=notrunc 2>/dev/null
            fi
        fi
    fi
    sleep 20
done
