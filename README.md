# mt6785-linux (`linux-7.4` branch)

This out-of-tree port adds MediaTek MT6785 support to Linux 7.4. We tested a POCO M5s (`rosemary`). The repository contains kernel sources, connectivity and TEE drivers, modem tools and an audio profile. It does not include a flashable phone image.

## Source and test build

- Our local `v7.4` tag points to a snapshot created for this repository. Its tree (`99d355a6`) matches [upstream Linux 7.4](https://github.com/torvalds/linux/commit/87b69755cfd30f028f8f8822a7f1ea88036f7d88). The snapshot starts a separate history and has its own tag and commit IDs.
- [f02460ffe](https://github.com/mkukuruza/mt6785-linux/tree/f02460ffecc5bebbfbdefba635324983b3900e8f) matches all 98,147 entries in the source manifest for `7.4.0-p740d`. We compared the running kernel configuration, build notes and all 965 installed module hashes with that build. The public configuration uses a different release suffix. Build and install a matching module set for each kernel.
- The phone booted from `boot_a` through a modified LK bootloader (Kaeru) on 28 December 2026. We have no stock bootloader result. We kept `clk_ignore_unused` and `pd_ignore_unused` enabled.
- The table covers that boot and the earlier RAM trial where noted. A checkout of the branch tip has no separate phone test.

> On `main` (7.3.4), the MT6359 playback control selects +8 dB at 0. Never install this branch's UCM2 profile there. Keep the modem disabled on `main` because of the `wwan_tx()` double free.

## Status on rosemary (POCO M5s)

| Feature | State | What we checked |
| --- | --- | --- |
| Boot (`boot_a` via LK) | Works | Ordinary LK boot reached SSH in 17 s with `module_blacklist=rosemary_ccci mem_sleep_default=s2idle watchdog.stop_on_reboot=0`. |
| USB networking | Works | `cdc_acm` + `cdc_ncm` at USB 2.0 high-speed (480M). Type-C reports PD 3.0 for power negotiation only, not USB 3.0 data. |
| Internal storage (UFS) | Works | Root filesystem survives an LK reboot and three `s2idle` cycles. |
| FDE (LUKS2) | Partial | `dm_crypt` loopback test in `/run` passed (`aes-xts` 256-bit, 1256.8 MiB/s encrypt, 1300.5 MiB/s decrypt). Full rootfs unlock flow hasn't been deployed. |
| Battery, charging, thermal | Partial | `mt6359_fg`, `ln8000`, `mt6360-chg`, and `mt6360-tcpc` read live, and all 10 thermal zones report temperatures (`cpu-big1` moved 33.9 to 58.5 to 38.4 C under load). Long-run 45-50% hold and 8% shutdown aren't verified yet. |
| Display (`DSI-1`, S6E8FC0) | Telemetry only | `modetest` reports `1080x2400` at 60 Hz, and backlight responds to writes. Nobody looked at the phone panel directly during the unattended check. |
| 3D (`Mali-G76 MC4`, Panfrost) | Works (GLES) | OpenGL ES 3.1 renders off-screen (`glmark2-es2-drm` build test: 529 FPS at `1080x2400`). Vulkan (`panvk`) still needs `PAN_I_WANT_A_BROKEN_VULKAN_DRIVER=1`. |
| Wi-Fi (`gen4m`) | Works | Connects on 5 GHz (433.3 MBit/s) with a randomized MAC, reconnects cleanly, and scans 17 BSS right after three `s2idle` cycles. On `systemd 262.2`, `systemd-resolved` asserted once on `wlan0` start and recovered (upgraded to `263-1`, next start not retested yet). |
| Bluetooth (`btmtkbtif`) | Partial | Controller comes up, reads its factory `BD_ADDR` (no randomization yet), runs BR/EDR and BLE scans, and starts BLE pairing. The driver logs the first eight packets in each direction by default. Remove raw Bluetooth packets from logs before sharing them because they can contain the controller address. BR/EDR `l2ping` and audio bonding aren't confirmed. |
| Speaker (`mt6359` + `aw87xxx`) | Quiet test only | Plays `-40.02 dBFS` at verified minimum gain (`0 = -10.00 dB`, `invert = 1`) and shows up on an external mic. Loudness and quality haven't been checked by ear. |
| Microphones | Noise floor only | Stereo `hw:0,1` settled to `-59.13 / -57.18 dBFS` in 70-80 ms on an earlier RAM trial of this exact kernel. Speech hasn't been tested. |
| Earpiece and headset jack | Unverified | The receiver route accepted quiet playback without errors. The external microphone did not confirm a tone. `pmic-codec-accdet` registered the jack input device. We did not test wired headphones. |
| Haptics (`aw8622`) | Works | `FF_RUMBLE` vibrates cleanly (208 Hz peak measured on an external mic). |
| Cameras (`ov64b40`, `imx355`, `ov13b10`) | Raw V4L2 only | All three capture 5/5 non-zero raw frames via `v4l2-ctl`. `libcamera` sees zero cameras on this kernel because `CONFIG_DMABUF_HEAPS` and `CONFIG_UDMABUF` aren't enabled yet (and userspace `libcamera` also needs updated IPA tuning and driver config). |
| Flash and IR TX | Driver only | Both flash LEDs toggle in sysfs and `ir-ctl` sends `nec:0x10` without errors. Light and IR emission weren't watched. |
| GPS (`stpgps` + `mnld`) | Indoors only | Streams 1 Hz NMEA sentences with the current UTC date indoors without a fix. Outdoor satellite lock isn't checked. |
| NFC (`st_nci_i2c`) | Partial | `NFC_CMD_DEV_UP` succeeds, then SE discovery times out (expected without eSE/UICC DT flags) and `NFC_CMD_DEV_DOWN` returns `-110`. Tag polling hasn't been checked. |
| Accelerometer and gyroscope | Works | Both report 50 Hz samples with monotonic `CLOCK_BOOTTIME` timestamps after boot and after three `s2idle` cycles. |
| Magnetometer, ALS, proximity | Absent | Not exposed by this kernel yet. |
| Touchscreen (`ft3418_ts`) | Driver bound | Probes cleanly as `event3`. Nobody touched the screen during the unattended audit. |
| Fingerprint (`goodix_fp`) | Driver bound | Probes as `/dev/goodix_fp`, but the TEE path (`teei`) isn't enabled. |
| SD card and USB OTG | Untested | Card slot was empty and no OTG device was plugged in. |
| Modem (`rosemary_ccci`) | Disabled | We blacklisted `rosemary_ccci` and disabled `rosemary-modem.service` for these tests. Kernel lifecycle fixes are included, while the stricter `rosemary-modemd` parser lives outside this tree. |
| Sleep (`s2idle`) | Works (3/3) | Three consecutive `rtcwake -m freeze -s 10` cycles succeeded with zero faults and preserved UFS, sensors, Wi-Fi scanning, and USB gadget state. The kernel also offers `deep`. We have no verified watchdog recovery in that mode, so we left it untested. |

## What's in this branch

- Rebase of `linux-7.3.9` (`91d9e26ce`) onto Linux 7.4 (`v7.4`), keeping the in-tree `btmtkbtif.ko` build rule, SCP warning fixes, rosemary ADC cell width, and clean DT binding declarations.
- Buses, graphics, and power fixes: MT6397 RTC caller-field preservation, MT65xx I2C arbitration loss handling, Panfrost MMU unmask ordering (adapted from `masterxq/linux` `74aee5afe` and extended to reassigned AS slots), advisory MT6785 `pwrap` violation marker, wake IRQ rollback on RTC and PMIC keys, and MT6359 power-off (adapted from `masterxq/linux` `8f297419b`).
- Camera, sensor hub, audio, radio, fingerprint, and input fixes: WL2866D rollback, OV64B40 cached controls, CAMSV/SENINF pipeline and format fixes, full `mtk_sensorhub` FIFO/ABI series (including the unpacked `currWp` offset caught on hardware and matching 32-byte `SET_CONFIG` offsets), MT6359 dual-channel lineout and independent headphone ramping, AW87xxx verified PID59 profiles, `btmtkbtif` `BD_ADDR` validation with explicit address log lines removed, `stpgps` frame-free logging, `rosemary_ccci` lifecycle serialization, `goodix_fp` and SOTER window checks, FT3418 PM handling, AW8622 stale rumble cleanup, and `st-nci` masked IRQ setup.
- Ported applicable parts of 21 MT6785 media commits from `masterxq/linux` (`49349c088`, covering ISP DIP/MFB, JPEG encoder, firmware-free vcodec dec/enc, `mdp-linear`, VP9 lookup tables, `mmsys`/`mutex` changes, and an inactive `dvfsrc` stub). All six DT nodes stay `status = "disabled"` in `mt6785-xiaomi-rosemary-media-lab.dtsi` until power and clock sequencing are verified on `rosemary`.
- `tools/audio-ucm/`: disconnects all three muxes and sets volume to `0` (`-10 dB`) before enabling a route. Only use this with the corrected MT6359 gain scale on `linux-7.3.9` or `linux-7.4`, never on `main`. The version-gating service (`poco-ucm-gate`) used on our test phone lives outside this tree, and the speaker test above used direct `hw:0,0` (not UCM2 or PipeWire yet).

We didn't include our next local test build (`p740e`, adding `DMABUF_HEAPS`, `UDMABUF`, and `s2idle` APXGPT watchdog feeding) here because it hasn't booted on hardware yet.

## Building

```sh
cp configs/mt6785-rosemary.config .config
make ARCH=arm64 LLVM=1 olddefconfig
make ARCH=arm64 LLVM=1 -j"$(nproc)" Image dtbs modules
```

`configs/mt6785-rosemary.config` matches our running `7.4.0-p740d` config except `CONFIG_LOCALVERSION` is set to `"-mt6785"`. Our `7.4.0-p740d` build finished with Clang/LLD 23.1.5 and Rust 1.100.0, producing `Image`, 965 modules, and zero warnings in `make Image modules dtbs` (only two standard flex unused-variable warnings in `lexer.lex.c` during `olddefconfig`). The device tree is `arch/arm64/boot/dts/mediatek/mt6785-xiaomi-rosemary.dtb`, and vendor firmware comes from the phone's own vendor partition.

## Credits

- SoC base: Dinolek's [mt6785-mainline](https://github.com/Dinolek/mt6785-mainline) (7.1).
- Same-chip references and ported code: [masterxq/linux](https://github.com/masterxq/linux) (`7.3`, Moto G60s) for Panfrost MMU unmasking, MT6359 power-off, and the 21 MT6785 media-lab commits (`49349c088`).
- Earlier audio and modem fixes carried over from `linux-7.3.9`: [sorumstylXjava/Linux-mainlane-rosemary](https://github.com/sorumstylXjava/Linux-mainlane-rosemary).
- Hardware register checks: `LineageOS/android_kernel_xiaomi_mt6785` (`30485853fa89`) and Xiaomi's `ov64b40semco_mipi_raw` driver (`95b474233`).
- Rust I/O `AsRepr` helper on Linux 7.4: adapted from Muchamad Coirul Anwar's RFC v7 (via `5b8e1c9af`).
- AI coding agents helped write our commits on top of `v7.4`, and each one carries `Assisted-by: LLM` for transparency (see `Documentation/process/generated-content.rst` and `Documentation/process/coding-assistants.rst`).

## Licence

GPL-2.0-only, as the Linux kernel. See `COPYING`.
