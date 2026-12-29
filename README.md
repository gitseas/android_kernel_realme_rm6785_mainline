# android_kernel_realme_rm6785_mainline

Linux **7.3.4** kernel tree for **Realme RM6785 (`RMX2161L1` / Narzo 20 Pro, `androidboot.prjname=20682`, MediaTek MT6785)**, forked from [`nashc-7-3/mt6785-linux`](https://github.com/nashc-7-3/mt6785-linux) (which builds on [`kalpakprod/mt6785-linux`](https://github.com/kalpakprod/mt6785-linux) and [`Dinolek/mt6785-mainline`](https://github.com/Dinolek/mt6785-mainline)).

> **Status: Paused for Android.** This `7.3.4` tree is kept as a reference and starting point for **postmarketOS** / mainline work later. Active Android bring-up (with KernelSU / GKI ecosystem compatibility) has moved to [`gitseas/android_kernel_realme_rm6785_6.18`](https://github.com/gitseas/android_kernel_realme_rm6785_6.18) (`android17-6.18`, Linux `6.18.39` LTS).

## Status on RM6785 (`rm6785-7.3-mali`)

Tested on unmodified VoltageOS 6.4 (Android 17, enforcing SELinux):

| Subsystem | State | Notes |
|---|---|---|
| Boot, UFS, FBE crypto | Working | Legacy SiP crypto enable fallback + Trustonic Kinibi v500 (`MobiCoreDriver`) |
| Display (`NT36672C` 3-lane C-PHY) | Working | 1080×2400 @ 90 Hz HW VSYNC (`OVL0`), zero-copy M4U AFBC scanout, `lcd-backlight` slider |
| GPU (Mali-G76 MC4) | Working | `mali_r25p0` shim + `/dev/mtk_disp_mgr` bridge |
| Touchscreen (`novatek-nvt-ts-spi`) | Working | SPI3 capped at 8 MHz; post-`fw_check` host cmds match 4.19 |
| USB (`mtu3` / `adb`) | Working | `usb0` UDC alias and configfs `none` unbind support |
| Wi-Fi & Bluetooth | Working | `consys` / `gen4m` + `/dev/stpbt` `.write_iter` (simultaneous operation verified) |
| Cellular / LTE (`rosemary_ccci`) | Working | JIO 4G Band 40 `IN_SERVICE`, `ccmni1` + `wlan0` simultaneous (needs `rosemary_ccci.stop_after=m4`) |
| Battery & Charging | Working | `BQ28Z610` 2S RO gauge, `MP2650` 2S charger (USB charging verified), charging icon |
| Haptics (`regulator_vibrator`) | Working | Verified on device |
| Speaker Audio (`AW87359`/`AW87339` + `MT6359`) | Working | `CH34` AIF2 link + built-in GPLv2 register fallback on enforcing SELinux `firmware_load` denial |
| Fingerprint (`FPC1541` / `/proc/fp_id`) | Partial | Unlock works (`632476fe5`), but introduces a ~3–4 s display/VSYNC stall after `fpc_tac` / unlock |
| IMS / VoLTE registration | Blocked (ROM sepolicy) | Enforcing Android 17 `netlink_xperm` denies `volte_imsm_93` (`RTM_DELRULE`) and `radio` (`RTM_GETLINK`) |
| Torch | Partial | `/sys/devices/platform/flashlights_mt6360/torchbrightness` exposed; QS tile requires camera HAL |
| Sensors / Auto-rotate / Adaptive brightness | Not ported | Needs `mtk_scp` + `sensorhub` reserved-memory pools |
| Cameras | Not ported | `imx471`/`ov8856` and RM6785 rear/aux pending |
| `adb reboot recovery` | Not fixed | Reboots back to system (LK flag investigation pending) |
| Audio follow-ups | Not fixed | `AudioOut_1D` half-rate (`24 kHz`) / `pcm_get_htimestamp`, headset muxes, `accdet`, VoLTE voice path |
| Deep suspend (`s2idle`), NFC, VOOC | Not ported | Deep suspend blocked during bring-up |

## Building (Standalone)

```sh
export PATH="/path/to/clang-r596125/bin:$PATH"
make O=out ARCH=arm64 LLVM=1 LLVM_IAS=1 rm6785_defconfig
make O=out ARCH=arm64 LLVM=1 LLVM_IAS=1 -j"$(nproc)" Image mediatek/mt6785-realme-rm6785.dtb
python3 scripts/rm6785-lk-wrap.py out/arch/arm64/boot/Image out/Image.lk.gz
```

Pack `out/Image.lk.gz` and `out/arch/arm64/boot/dts/mediatek/mt6785-realme-rm6785.dtb` into a boot-header-v2 `boot.img` with `rosemary_ccci.stop_after=m4` on `--cmdline`. Vendor firmware is not included in this repository.

## Branches

- `rm6785-7.3` — Phase 2B native 3-lane C-PHY DRM + `fbcon` baseline (`dd5a5fa77`)
- `rm6785-7.3-mali` — Android 17 daily-driver bring-up (`09fac2982` clean speaker baseline, `632476fe5` adds `oplus_fpc_fp.c`)

## Upstream & Credits

- [`nashc-7-3/mt6785-linux`](https://github.com/nashc-7-3/mt6785-linux) — Realme 8 (`nashc`) 7.3.4 base (full commit history preserved)
- [`kalpakprod/mt6785-linux`](https://github.com/kalpakprod/mt6785-linux) — MT6785 (`rosemary`) mainline 7.3.4 tree
- [`Dinolek/mt6785-mainline`](https://github.com/Dinolek/mt6785-mainline) — original MT6785 mainline SoC support
- [`Berkcan-1/android_kernel_xiaomi_begonia_linux-7.3-mainline`](https://github.com/Berkcan-1/android_kernel_xiaomi_begonia_linux-7.3-mainline) — `mali_r25p0` and zero-copy AFBC reference

## Licence

GPL-2.0, as the Linux kernel. See `COPYING`.
