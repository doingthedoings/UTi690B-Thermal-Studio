# UTi690B Thermal Studio

Turn a **UNI-T UTi690B / UTi260B (`v1.x` hardware)** handheld thermal camera into a **~22–24 FPS live 16-bit radiometric thermal workstation** over USB-C — or **wirelessly over Wi-Fi 6** with an optional ESP32-P4 bridge.

<p align="center">
  <img src="docs/images/studio_full_ui.jpg" alt="UTi690B Thermal Studio full desktop UI showing live PCB radiometric inspection, 4 spot probes, thermal oscilloscope, histogram S-curve, and optical deconvolution controls" width="900">
  <br>
  <em>UTi690B Thermal Studio running live (~29 FPS) inspecting a PCB in White Hot mode with 4 radiometric spot probes, live multi-trace thermal oscilloscope, S-curve histogram lab, and optical PSF deconvolution.</em>
</p>

---

## Visual Showcase

<table>
  <tr>
    <td align="center" width="54%">
      <img src="docs/images/pcb_thermal_macro.jpg" alt="192x256 PCB macro thermal capture with QFP leads and 91C regulator" width="480"><br>
      <sub><b>PCB Macro Detail (192×256 Sensor)</b> — Individual QFP leads, SMD pads, and PCB traces resolved in real time with optical PSF deconvolution + DDE + float32 upscaling.</sub>
    </td>
    <td align="center" width="46%">
      <img src="docs/images/split_wipe_deconv.jpg" alt="Live movable split wipe comparing Raw 192x256 top vs Deconv+DDE 3x bottom" width="380"><br>
      <sub><b>Live Split-Wipe Compare</b> — Raw <code>192×256</code> (top) vs. real-time <code>PSF Deconv + DDE 3×</code> (bottom).</sub>
    </td>
  </tr>
  <tr>
    <td align="center">
      <img src="docs/images/wifi_oscilloscope_ramp.jpg" alt="Live wireless ESP32-P4 Wi-Fi 6 radiometric stream and dual-spot thermal oscilloscope ramp" width="480"><br>
      <sub><b>Wireless Wi-Fi 6 Bridge + Thermal Oscilloscope</b> — Live dual-spot (<code>S1</code>/<code>S2</code>) thermal ramp captured wirelessly over the ESP32-P4 bridge.</sub>
    </td>
    <td align="center">
      <img src="docs/images/controls_histogram_dsp.png" alt="Workspace presets, interactive histogram with bipolar S-curve, and DSP sliders" width="350"><br>
      <sub><b>Contrast Lab, Workspace Presets &amp; DSP Controls</b> — Anti-aliased histogram, bipolar S-curve (<code>-2.0..+2.0</code>), 3DNR, PSF deconvolution, and DDE.</sub>
    </td>
  </tr>
</table>

<p align="center">
  <img src="docs/images/palette_selector.png" alt="Thermal palette dropdown with live color bands" width="260"><br>
  <sub><b>True-Black Thermal Palettes</b> with inline color-band previews.</sub>
</p>

---

## Why This Exists

Out of the box, the UNI-T UTi690B / UTi260B only streams a compressed, color-mapped 8-bit video feed over USB (UVC) — throwing away per-pixel temperatures, contrast headroom, and radiometric precision.

Under the hood, however, the `v1.x` camera runs embedded Linux (`3.14.38-6UL_ga` on an NXP i.MX6ULL) with an InfiRay Tiny-1B `192×256` microbolometer whose **live, factory-calibrated 16-bit radiometric temperature plane** sits continuously updated in memory.

**UTi690B Thermal Studio** reads that raw `192×256` `uint16_t` radiometric stream directly at ~24 FPS (0.0625 °C resolution, zero disruption to the camera's own LCD or shutter NUC) and pairs it with a native C99 SIMD DSP pipeline and a real-time thermal oscilloscope.

---

## Key Features

### Live Radiometric Viewer & Contrast Lab
- **True 16-bit Per-Pixel Radiometry (`0.0625 °C` resolution):** Hover cursor readout, up to 8 color-coded **Spot Probes (`S1–S8`)**, and click-hold-drag **ROI boxes** (`Min / Avg / Max`) always measure the raw, untouched sensor matrix.
- **Interactive Histogram & Bipolar S-Curve (`-2.0 .. +2.0`):** Adjust midpoint and S-curve stretch live with anti-aliased histogram rendering — positive values boost mid-tone contrast; negative values lift subtle cool-end details while taming hot spots.
- **Multiple True-Black Thermal Palettes:** Ironbow (True Black), Inferno, Turbo (PCB Inspect), Lava, Rainbow HC, White Hot, and Black Hot, with visual color bands in the selector and adaptive smoothed Auto-Span (`2%–98%`, `Full`, or locked `Manual`).
- **Movable Raw vs. Enhanced Split Wipe:** Drag the vertical or horizontal split handle across the live image to compare raw sensor output against the DSP pipeline in real time.
- **Named Workspace Presets:** Save and restore full workspace configurations (`~/.config/uti690b-studio/presets.json`), plus automatic last-session restore.
- **Snapshots & Lossless Radiometric Recording:** Save `.png` + per-pixel `.csv` (`°C`) + raw `.iray` frames, or record/replay full radiometric videos (`.irayrec.gz` + `_telemetry.csv`).

### Native C99 Real-Time DSP Pipeline (`thermal_enhance.c`)
Display-only float32 processing compiled with `-O3 -march=native -ffast-math` (~6 ms/frame at 3× upscale on modern x86_64):
1. **3DNR Temporal Denoise (`0–100%`):** Motion-adaptive multi-frame averaging with zero spatial blur (snaps cleanly on motion `> ~0.5 °C`). Ideal companion for deconvolution.
2. **Spatial Smooth (`0–100%`):** Edge-preserving 5×5 bilateral filter tuned to physical Tiny-1B NETD scale (`0.09–0.50 °C`). Completely bypassed at `0%`.
3. **Optical PSF Deconvolution (`0–8` iterations, `0.40–1.40 px` radius):** Richardson-Lucy deconvolution in linear float32 temperature space to recover fine optical detail (IC pins, traces, SMD pads) softened by the germanium lens diffraction limit.
4. **Guided-Filter Detail Enhancement / DDE (`0.0–2.5`):** Edge-preserving Guided-Filter (He et al.) local micro-contrast boost that reveals `0.2 °C` PCB traces even when a `90+ °C` regulator is in the same frame.
5. **Float32 Catmull-Rom Upscaling (`1×–4×`):** Continuous float32 interpolation applied *before* S-curve tone-mapping and palette lookup.

### Oscilloscope-Style Thermal Graph
- Live right-to-left roll-mode plot of **Max, Avg, Min, Center, ROI Max**, and every placed **Spot Probe (`S1–S8`)** up to 36,000 samples (~25 minutes).
- **Zoom & Pan:** Mouse wheel zooms timebase (`s/div`), `Ctrl + Scroll` zooms vertical temperature scale (`°C/div`), click-drag pans history.
- **Hold Mode & Measurement Cursors:** Pause the scope (`Hold Scope`) while keeping live video running, then drag **X Cursors (`Δt` + `Hz`)** and **Y Cursors (`ΔT`)** to measure thermal cycling period and amplitude.

### Optional Wireless Wi-Fi 6 Bridge (`esp32p4_wifi_bridge/`)
- Runs on a **Waveshare `ESP32-P4-WIFI6`** (`ESP32-P4NRW32` rev `v1.3` + onboard `ESP32-C6-MINI-1` over 4-bit SDIO).
- Acts as a **High-Speed USB 2.0 Host (480 Mbps)** for the UTi690B (`1d6b:0106`), automatically logs into the camera's USB CDC-ACM console, and streams frames over TCP (`:6900`) with **mDNS (`uti690b-bridge.local`) + UDP auto-discovery (`:6901`)**.
- **100% Bit-Exact Lossless `IRAYD001` Delta-Int8 Codec:** Encodes spatial pixel deltas (`±127` as 1 byte, `-128` escape + raw `uint16`), compressing real thermal frames **2.00×** (`98,304 B → ~49,165 B/frame`, **~22 FPS at ~8.6 Mbps** over Wi-Fi) with zero radiometric loss.
- Automatically stops the camera stream (`Ctrl-C`) whenever the desktop client disconnects.

---

## How It Works

```text
┌──────────────────────────────┐        USB-C (g_acm_ms, 1d6b:0106)        ┌──────────────────────────────┐
│   UNI-T UTi690B / UTi260B    │ ────────── Direct Wired (~24 FPS) ──────▶ │    UTi690B Thermal Studio    │
│  (i.MX6ULL Linux 3.14, v1.x) │                                           │  GTK3 + Cairo + C99 AVX DSP  │
│  iray_stream.sh reads live   │   OR via High-Speed USB-OTG (P1 MX1.25)   │  • Lossless IRAYD001 decode  │
│  192×256 uint16 irayRaw from │ ──▶ [ ESP32-P4-WIFI6 Bridge ] ── Wi-Fi ─▶ │  • PSF Deconv / DDE / 3DNR   │
│  /proc/$PID/mem (IRAYF001)   │     Lossless delta-int8 (~22 FPS, 8.6Mbps)│  • Histogram + Oscilloscope  │
└──────────────────────────────┘                                           └──────────────────────────────┘
```

### Camera Radiometric Extraction (`V1.2.28`, `v1.x` Hardware)
- In `V1.2.28` (`/root/UTi260B_Thermal`, non-PIE ARMv7 ELF, `1,290,882` bytes), the live calibrated `192×256` little-endian `uint16_t` temperature array (`irayRaw`) lives at **`0x0012ce54`**.
- `camera_scripts/iray_stream.sh` streams framed `IRAYF001` chunks via `dd if=/proc/$PID/mem bs=4096 skip=300 count=25` (`102,400` bytes; pixel payload at slice `[3668 : 3668 + 98304]`).
- **Temperature conversion:**
  $$T_{^\circ\text{C}} = \frac{\text{raw}_{u16}}{16.0} - 273.15$$
- `camera_scripts/usb_keepawake.sh` checks `/sys/class/udc/ci_hdrc.0/state` and `usbCharge` (`0x00183368`) every 20 s and resets `powerOffCount` (`0x00183358`) while connected over USB, preserving normal battery Auto Power Off when unplugged.

> **IMPORTANT HARDWARE REVISION WARNING:**
> This project targets **`v1.x` hardware (`PCB-UTi-260K-M_V1.0`) running `v1.x` firmware (`V1.2.28`)**.
> **NEVER flash `V2.x` firmware onto a `v1.x` camera** — `V2.x` is a different hardware revision and will soft-brick `v1.x` units. Always back up your camera's `/root/CalTempConfig.ini` factory calibration before making any modifications.

---

## Quick Start (Desktop App — Linux)

### 1. Dependencies (Ubuntu / Debian)
```bash
sudo apt install gcc python3 python3-gi python3-gi-cairo gir1.2-gtk-3.0 python3-serial
```

### 2. Build the Native C99 DSP Library & Run
```bash
git clone https://github.com/doingthedoings/UTi690B-Thermal-Studio.git
cd UTi690B-Thermal-Studio
make
make run
```

Optionally install a desktop app menu entry and `~/.local/bin/uti690b-studio` launcher:
```bash
make install-desktop
```

---

## Camera Setup (`v1.x` / `V1.2.28`)

The five scripts in [`camera_scripts/`](camera_scripts/) enable the external USB-C CDC-ACM root console (active when the camera's **USB Mode** is set to **USB Disk**), race-free switching back to USB Camera (UVC), live radiometric streaming, and USB keep-awake:

1. Connect to the camera's internal 3.3 V UART (`115200 8N1`, default login `root` / `uti160e`) and back up existing files first:
   ```sh
   cp /etc/inittab /etc/inittab.orig
   cp /etc/rc.d/usbdisksetting.sh /etc/rc.d/usbdisksetting.sh.orig
   cp /etc/rc.d/usbcamerasetting.sh /etc/rc.d/usbcamerasetting.sh.orig
   ```
2. Copy the scripts from `camera_scripts/` into `/etc/rc.d/` and `chmod 755 /etc/rc.d/*.sh`.
3. Allow root login on `ttyGS0` and add the PID-1 respawn entries to `/etc/inittab`:
   ```sh
   grep -q '^ttyGS0$' /etc/securetty || echo 'ttyGS0' >> /etc/securetty
   grep -q 'usbconsole.sh' /etc/inittab || echo '::respawn:/etc/rc.d/usbconsole.sh' >> /etc/inittab
   grep -q 'usb_keepawake.sh' /etc/inittab || echo '::respawn:/etc/rc.d/usb_keepawake.sh' >> /etc/inittab
   sync && kill -HUP 1
   ```
4. On the camera menu, set **Settings → USB Mode → USB Disk**. Plug into your PC (or the ESP32-P4 bridge) and Thermal Studio will auto-detect and connect.

> **Tip for USB-C-to-USB-C cables:** Stock `v1.x` UTi690B boards omit the `5.1 kΩ` `CC1`/`CC2` pull-down resistors on the USB-C receptacle, so a USB-A-to-USB-C cable (or adding `5.1 kΩ` pull-downs on `CC1`/`CC2`) is required for USB-C PD hosts to supply 5 V.

---

## Optional ESP32-P4 Wi-Fi 6 Bridge Setup

See [`esp32p4_wifi_bridge/`](esp32p4_wifi_bridge/) for the ESP-IDF (`v5.5.4`) firmware targeting the **Waveshare `ESP32-P4-WIFI6`** board (`ESP32-P4NRW32` rev `v1.3`).

### External USB-OTG Wiring (`P1` MX1.25 4-Pin → USB-C to Camera)
| `P1` Pin | Signal |
| :--- | :--- |
| **1** | `VCC_5V` *(optional if camera is powered/enumerating independently)* |
| **2** | `USBD_N` (`D−`) |
| **3** | `USBD_P` (`D+`) |
| **4** | `GND` |

### Build & Flash
```bash
cd esp32p4_wifi_bridge
cp main/wifi_secrets.h.example main/wifi_secrets.h
# Edit main/wifi_secrets.h with your 2.4 GHz Wi-Fi SSID & password
./build_flash.sh /dev/ttyACM0
```
*(On Linux `cdc_acm`, hold **BOOT** and tap **RESET** on the Waveshare board before flashing if `esptool` does not auto-enter download mode.)*

Once booted, the P4 broadcasts discovery beacons on UDP `:6901` and appears automatically in Thermal Studio's top port selector as `Wi-Fi: <IP> (UTi690B-P4-Bridge · Ready)`.

---

## Controls & Shortcuts

| Action | Control |
| :--- | :--- |
| **Add Spot Probe (`S1–S8`)** | Single left-click on thermal image |
| **Draw ROI Box (`Min/Avg/Max`)** | Left-click + hold + drag |
| **Remove Spot / Clear ROI** | Right-click on spot or inside ROI |
| **Raw vs. Enhanced Split Compare** | Toggle Split Compare, drag `◄►` / `▲▼` handle (`⇄ Flip` toggles V/H) |
| **Freeze / Unfreeze Image** | `Space` |
| **Zoom Oscilloscope Timebase / Y-Scale** | Scroll wheel / `Ctrl + Scroll` on graph |
| **Pan Oscilloscope History** | Click + drag on graph |
| **Measure Thermal Period (`Δt`, `Hz`) & Swing (`ΔT`)** | Toggle `X Cursors` / `Y Cursors` and drag handles |

---

## Repository Structure

```text
UTi690B_Thermal_Studio/
├── uti690b_studio.py            # GTK3 + Cairo radiometric viewer, contrast lab & oscilloscope
├── thermal_enhance.c            # Native C99 SIMD DSP kernel + lossless IRAYD001 decoder
├── Makefile                     # Builds libthermal_enhance.so & optional desktop launcher
├── assets/
│   └── uti690b-studio.svg       # Application icon
├── camera_scripts/              # Scripts for v1.x UTi690B/UTi260B (V1.2.28)
│   ├── iray_stream.sh
│   ├── usbconsole.sh
│   ├── usbdisksetting.sh
│   ├── usbcamerasetting.sh
│   └── usb_keepawake.sh
├── esp32p4_wifi_bridge/         # Optional Waveshare ESP32-P4-WIFI6 wireless bridge (ESP-IDF v5.5)
│   ├── main/main.c
│   ├── main/wifi_secrets.h.example
│   ├── sdkconfig.defaults
│   └── build_flash.sh
└── docs/images/
    ├── studio_full_ui.jpg
    ├── pcb_thermal_macro.jpg
    ├── split_wipe_deconv.jpg
    ├── wifi_oscilloscope_ramp.jpg
    ├── controls_histogram_dsp.png
    └── palette_selector.png
```

---

## License

[MIT](LICENSE)
