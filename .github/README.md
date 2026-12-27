# Linux for RK3026 E Ink readers (ONYX BOOX)

Mainline Linux 7.3 LTS with support for the Rockchip RK3026 SoC and its
E Ink display controller (EBC).

Based on the work of Mario Rugiero: https://github.com/Oppen/linux

## Devices

| Device | Panel | Device tree | Status |
|---|---|---|---|
| ONYX BOOX Robinson Crusoe 2 | 6" 1448x1072 | `rk3026-onyx-rc2.dts` | tested on the device |
| ONYX BOOX C67ML Magellan | 6" 1024x758 | `rk3026-onyx-c67ml-magellan.dts` | Mario's board; this branch is not tested on it |

## What works on the Robinson Crusoe 2

- both Cortex-A9 cores, cpufreq, suspend-to-idle
- E Ink panel: DRM/KMS driver `rk3026_ebc`, TPS65185 panel power
- Mali-400 GPU (lima) frequency scaling, microSD, Wi-Fi scan, battery gauge

Experimental: deep suspend, hardware video decoding.

## Notes

- The panel needs a waveform file from your own device. It is not
  included here; without it the screen stays blank.
- `rc2/main` is the main branch, `rc2/*` are work in progress, `pr/*` are
  series for Mario's tree.
- A matching U-Boot: https://github.com/hsw/u-boot
- This is a hobby project, not affiliated with ONYX or Rockchip. No warranty.
