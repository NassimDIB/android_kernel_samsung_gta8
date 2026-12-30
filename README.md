# Kernel for the Samsung Galaxy Tab A8 10.5 Wi-Fi (SM-X200, gta8wifi)

Android common kernel `android17-6.18` with the support of the Unisoc T618
(UMS512) and of the tablet, used by an unofficial LineageOS build.

- Device tree: `arch/arm64/boot/dts/sprd/ums512-samsung-gta8.dts`
- Configuration: `arch/arm64/configs/gta8_android_defconfig`

Only the Wi-Fi model is supported. The LTE model (SM-X205) is not.

## How this was made

This is vibe-coded: the port was written with heavy help from an AI coding
assistant, by someone who is not a kernel developer, on a single tablet, with
every change tested on the device. Read the code with that in mind. The goal is
an official LineageOS build; reviews, patches and remarks are welcome. The
project page is <https://github.com/NassimDIB/gta8wifi-patches>.

## Origin of the code

- Android common kernel, branch `android17-6.18`.
- [encipherdev/linux-7.1-ums512](https://github.com/encipherdev/linux-7.1-ums512):
  mainline bring-up of this tablet (display, GPU, touchscreen, boot flow), the
  starting point of this tree.
- Kernel sources released by Samsung for the SM-X200, and Unisoc drivers
  released by other vendors for the same family of chips (audio, camera,
  charging, sensors, connectivity).
- The SC23xx Wi-Fi driver of Otto Pflüger, extended for SDIO.

The authors of the individual files are named in their headers.

## Building

The LineageOS device tree builds it. On its own, with the clang of the Android
tree in `PATH`:

```bash
make O=out LLVM=1 ARCH=arm64 gta8_android_defconfig
make O=out LLVM=1 ARCH=arm64 -j"$(nproc)" Image dtbs modules
```
