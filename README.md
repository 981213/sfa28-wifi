# sfa28-wifi

Linux `mac80211` SoftMAC driver (`sfa28_wifi.ko` + `sfa28_rf.ko`) for the **Siflower SF19A28** dual-band 2x2 802.11ac SoC.

This is an independent project and is not affiliated with or endorsed by Siflower.

## Firmware

Install all required firmware files into `/lib/firmware/`:

1. **M6251 Wi-Fi firmware**: Extract `sfa28_lb_fw.elf` (2.4 GHz) and `sfa28_hb_fw.elf` (5 GHz) from the release archive (`sfa28-wifi-fw-*.tar.xz`) in [Releases](https://github.com/981213/sfa28-wifi/releases). These are custom firmware images maintained for this driver and distributed in binary form only.
2. **RF & PHY blobs**: Copy [`blobs/`](blobs) (`rf_pmem.bin`, `rf_default_reg.bin`, `agcram_24g.bin`, `agcram.bin`, `ldpcram.bin`).

## Building & Devicetree

Out-of-tree Linux kernel modules (`sfa28_rf.ko` and `sfa28_wifi.ko`, targeting Linux 6.18+ / OpenWrt) are defined in [`driver/Kbuild`](driver/Kbuild):

```sh
make -C <KERNEL_DIR> M=$PWD/driver ARCH=mips CROSS_COMPILE=<CROSS_COMPILE> modules
```

> [!WARNING]
> **Hardware safety:** `sfa28_rf` requires explicit per-band PA configuration in Devicetree. Configuring an external-PA/FEM band as internal PA (`siflower,*-internal-pa`) can overdrive and permanently damage the RF front-end—verify your board against [`docs/devicetree/bindings/net/wireless/siflower,sf19a2890-rf.yaml`](docs/devicetree/bindings/net/wireless/siflower,sf19a2890-rf.yaml) before enabling Wi-Fi.

## License

- Driver source code in [`driver/`](driver) is licensed under **GPL-2.0-only** ([`LICENSE`](LICENSE)), except [`driver/sfa28_abi.h`](driver/sfa28_abi.h) which is **MIT**.
- [`blobs/`](blobs) contains Siflower-redistributed RF/PHY firmware blobs.
- Prebuilt M6251 firmware archives (`sfa28-wifi-fw-*.tar.xz`) in GitHub Releases are binary-only and may be freely used and redistributed unmodified; see `THIRD_PARTY_NOTICES.txt` inside the archive for bundled notices.
