#!/usr/bin/env bash
set -euo pipefail

# Activate ESP-IDF if idf.py is not already on PATH
if ! command -v idf.py >/dev/null 2>&1; then
    export IDF_PATH="${IDF_PATH:-$HOME/esp/esp-idf}"
    if [ -n "${IDF_PYTHON_ENV_PATH:-}" ]; then
        export PATH="${IDF_PYTHON_ENV_PATH}/bin:${PATH}"
    fi
    if [ ! -f "${IDF_PATH}/export.sh" ]; then
        echo "ERROR: ESP-IDF not found at ${IDF_PATH}. Set IDF_PATH or source export.sh first." >&2
        exit 1
    fi
    # shellcheck disable=SC1091
    . "${IDF_PATH}/export.sh" >/dev/null
fi

cd "$(dirname "$0")"
if [ ! -f main/wifi_secrets.h ]; then
    echo "ERROR: main/wifi_secrets.h not found." >&2
    echo "Copy main/wifi_secrets.h.example to main/wifi_secrets.h and set your Wi-Fi SSID/password." >&2
    exit 1
fi

PORT="${1:-/dev/ttyACM0}"
GEN_ARG=()
if ! command -v ninja >/dev/null 2>&1; then
    GEN_ARG=(-G "Unix Makefiles")
fi

if [ ! -d build ]; then
    idf.py "${GEN_ARG[@]}" set-target esp32p4
fi
idf.py "${GEN_ARG[@]}" build
idf.py -p "$PORT" flash

# Clean CH343P EN reset pulse into run mode (Waveshare ESP32-P4-WIFI6)
python3 - "$PORT" <<'PYEOF'
import serial, sys, time
port = sys.argv[1]
s = serial.Serial()
s.port = port
s.baudrate = 115200
s.timeout = 0.25
s.dtr = False
s.rts = False
s.open()
s.setDTR(False)
s.setRTS(True)
time.sleep(0.1)
s.setRTS(False)
t0 = time.time()
first = b""
while time.time() - t0 < 5.0 and not first:
    first = s.readline()
s.close()
if first:
    print("BOOT_VERIFIED:", first.decode("utf-8", "replace").strip())
else:
    print("WARN: No boot line received in 5s (tap RESET button on board if needed)")
PYEOF
