#!/bin/sh
# Stream calibrated 192x256 uint16 radiometric frames from UTi260B_Thermal (V1.2.28)
# Verified offset: irayRaw @ 0x0012ce54 (bs=4096 skip=300 count=25 -> slice [3668:3668+98304])
COUNT=${1:-0}
PID=$(ps | awk '/UTi260B_Thermal/{print $1; exit}')
[ -z "$PID" ] && exit 1
trap 'stty sane 2>/dev/null; exit 0' INT TERM HUP
stty raw -echo isig 2>/dev/null
i=0
while :; do
    printf 'IRAYF001'
    dd if=/proc/$PID/mem bs=4096 skip=300 count=25 2>/dev/null
    i=$((i + 1))
    [ "$COUNT" -gt 0 ] && [ "$i" -ge "$COUNT" ] && break
done
stty sane 2>/dev/null
