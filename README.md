# sfa28-wifi

Linux `mac80211` SoftMAC driver (`sfa28_wifi.ko` + `sfa28_rf.ko`) for the **Siflower SF19A28** dual-band 2x2 802.11ac SoC.

This is an independent project and is not affiliated with or endorsed by Siflower.

## Firmware

Install all required firmware files into `/lib/firmware/`:

1. **M6251 Wi-Fi firmware**: Download `sfa28_lb_fw.elf` (2.4 GHz) and `sfa28_hb_fw.elf` (5 GHz) from the [Releases](https://github.com/981213/sfa28-wifi/releases) page.
2. **RF & PHY blobs**: Copy the files from [`blobs/`](blobs) (`rf_pmem.bin`, `rf_default_reg.bin`, `agcram_24g.bin`, `agcram.bin`, `ldpcram.bin`, and `*.ini`).

## Building

Out-of-tree Linux kernel modules (`sfa28_rf.ko` and `sfa28_wifi.ko`, targeting Linux 6.18+ / OpenWrt) are defined in [`driver/Kbuild`](driver/Kbuild):

```sh
make -C <KERNEL_DIR> M=$PWD/driver ARCH=mips CROSS_COMPILE=<CROSS_COMPILE> modules
```

## License

- Driver source code in [`driver/`](driver) is licensed under **GPL-2.0-only** ([`LICENSE`](LICENSE)).
- [`blobs/`](blobs) contains Siflower-redistributed RF/PHY firmware and configuration tables.
- Prebuilt M6251 firmware binaries (`sfa28_lb_fw.elf`, `sfa28_hb_fw.elf`) are provided in GitHub Releases; see `THIRD_PARTY_NOTICES.txt` in each release for bundled permissive component notices.
