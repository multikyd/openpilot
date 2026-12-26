# XCAN on AGNOS 20.8

Connect the 0c72:0011 adapter before startup. KYDA checks for the adapter
at launch and loads the bundled module only on the matching arm64 kernel.
It does not bring up CAN interfaces or configure bitrates. An already
loaded driver is left alone. Check with `ip -details link show type can`
and `journalctl -b -t xcan-load`. This out-of-tree module is unsigned.
Do not force-load it or change signature enforcement.

## Source and build

The unmodified GPL-2.0 driver and COPYING are in peak_usb-source.tar.gz.
Kernel [17cbf506](https://github.com/commaai/agnos-kernel-sdm845/tree/17cbf506c481e84827f309d5f55f7df71a0694f7)
and the Arm GCC 8.2-2018.08 toolchain are pinned by
[agnos-builder 20.8](https://github.com/commaai/agnos-builder/tree/65b6cbf5e23514a2fed1c1ee79687364fda1e150).
From that kernel checkout, with the toolchain bin directory in PATH:

```bash
export ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- LOCALVERSION="" KCFLAGS=-w
export KBUILD_BUILD_HOST=docker
kmake() {
  make O=out CC=aarch64-linux-gnu-gcc LD=aarch64-linux-gnu-ld.bfd HOSTCFLAGS="-O2 -fcommon" "$@"
}
kmake tici_defconfig
kmake -j12 vmlinux
test -s out/Module.symvers || kmake modules
moddir=$(mktemp -d)
cp drivers/net/can/usb/peak_usb/{*.c,*.h,Makefile} "$moddir/"
kmake CONFIG_CAN_PEAK_USB=m M="$moddir" modules
aarch64-linux-gnu-strip --strip-debug -o peak_usb.ko "$moddir/peak_usb.ko"
sha256sum peak_usb.ko out/.config
```

Revalidate the binary and configuration hashes before replacing the module.

## Recording in Cabana

Only loggerd reads the external interfaces, while regular driving logs are
enabled. It never configures a link or publishes external frames on the live
can/sendcan services. With no adapter, no active link, or no LISTEN-ONLY flag,
there is no external recording. Configure each channel separately only after
confirming its bus type and bitrates. Verify with `ip -details link show type can`.

| XCAN channel | Linux interface | rlog CAN source |
| --- | --- | --- |
| 0 | can0 | 4 |
| 1 | can1 | 5 |

Open the full rlog in Cabana and select source 4 or 5. External frames are
not included in qlog. Standard and extended identifiers are stored as numeric
addresses, with payloads up to 64 bytes. Frames within 1 ms may share an event
timestamp. Recording is best effort under load. Links are checked every two
seconds. After a disconnect the driver must be available and the device must
be back in UP and LISTEN-ONLY mode before recording resumes.
