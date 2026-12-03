<div align="center">

# 📶 rtl9617c-wfo

**100% Open-Source Wi-Fi Hardware Offload (WFO) Accelerator for Realtek RTL9617C (Taurus): Multi-SSID Full-Duplex `rtw89` Acceleration with Source-Built Bare-Metal Firmware**

[简体中文](README.md) | **English**

[![License: GPL-2.0](https://img.shields.io/badge/License-GPL--2.0-blue.svg)](LICENSE)
[![Target: RTL9617C](https://img.shields.io/badge/Target-RTL9617C%20(Taurus)-brightgreen.svg)](https://github.com/crysister/rtl9617c-packages/blob/main/README_EN.md)
[![Wi-Fi: rtw89 RTL8852CE / RTL8192XBE](https://img.shields.io/badge/Radios-RTL8852CE%20%7C%20RTL8192XBE-blueviolet.svg)](#key-highlights)
[![Firmware: 100% Built From Source](https://img.shields.io/badge/pe--radio.bin-100%25%20Source%20Built-success.svg)](#key-highlights)

*Pairs RTL9617C's dual 800 MHz Taroko MIPS32 Packet Engines (PE0 RX Uplink / PE1 TX Downlink) with the open-source Linux `rtw89` driver — delivering blob-free hardware Wi-Fi acceleration while freeing ARM64 CPU cores.*

</div>

---

## ✨ Key Highlights

- **⚡ Dedicated Dual-Core PE Split for Full-Duplex Wi-Fi Offload**: **PE0** handles wireless RX uplink forwarding and A-MSDU de-aggregation, while **PE1** drives hardware TX downlink encapsulation and MPDU/A-MSDU aggregation directly against the L3FE / NI fabric — keeping ARM64 CPU utilization minimal under heavy wireless load.
- **🔓 100% Source-Built `pe-radio.bin` (Zero Proprietary Blobs)**: Unlike vendor firmware relying on opaque closed binaries, the entire Taroko MIPS32 bare-metal radio offload firmware (`rtl9617c-radio-wd.c`, `uplink.h`, `downlink.h`) is open-source, compiled from scratch on every package build using `clang` + `ld.lld`, and strictly validated by `check_pe_isa.py` for **Taroko ISA compatibility**.
- **🧩 Clean Linux Kernel ABI to `rtw89` with Dynamic Unload**: Attaches dynamically to `kmod-rtw89` via the isolated `<linux/rtl9617c-wfo.h>` contract without leaking `mac80211`/backports internals; supports full multi-SSID AP + STA VIF concurrency and safe runtime `rmmod rtl9617c-wfo`.
- **🎯 Multi-Radio Support**: Built for wireless RTL9617C ONT/router platforms (such as **Tianyi TYFZA1**) equipped with **RTL8852CE (5 GHz)** and **RTL8192XBE (2.4 GHz)** radios.
- **📊 Deep Telemetry & LuCI Integration**: Exposes live uplink/downlink MPDU/A-MSDU counts, peer slots, PE0/PE1 utilization, and fault registers under `/sys/kernel/debug/ieee80211/phy*/pe_status`, automatically integrated into `luci-app-rtl9617c-pe` and `luci-app-rtl9617c-pon`.

---

## 🖼️ Live Hardware Status (Tianyi TYFZA1 with `luci-app-rtl9617c-pe`)

<div align="center">
  <img src="docs/images/en/pe-wfo.png" alt="Tianyi TYFZA1 Dual 800 MHz PE0/PE1 Wi-Fi WFO Active Dashboard" width="95%" />
  <br />
  <sub>Live Tianyi TYFZA1 capture: dual 800.0 MHz PE WFO active across <code>2 / 2</code> radios (<code>phy0, phy1</code> · <code>rtl9617c/pe-radio.bin</code>), with PE0 running RX Uplink WFO and PE1 running TX Downlink WFO</sub>
</div>

---

## 🏗️ Dataplane Architecture

```mermaid
flowchart LR
    STA["Wi-Fi Clients<br/>Multi-SSID AP / STA"] <-->|"802.11ax/ac Air"| RADIO["RTL8852CE / RTL8192XBE<br/>(Open-Source rtw89)"]
    RADIO -->|"RX Uplink Ring"| PE0["PE0 · Taroko MIPS32<br/>pe-radio.bin (RX Uplink)"]
    PE0 -->|"DMA / NI Direct"| FE["RTL9617C L3FE / L2FE<br/>Hardware Forwarding Engine"]
    FE -->|"Downlink Queue"| PE1["PE1 · Taroko MIPS32<br/>pe-radio.bin (TX Downlink)"]
    PE1 -->|"TX MPDU / A-MSDU"| RADIO
    FE <-->|"10G PON / 2.5G LAN"| WAN["WAN / Wired LAN"]
```

---

## 📦 Packages Included

| Package | Category | Description |
| :--- | :--- | :--- |
| **`kmod-rtl9617c-wfo`** | `Kernel modules → Wireless Drivers` | Out-of-tree kernel module (`rtl9617c-wfo.ko`, autoloaded at priority 61) attaching dynamically to `kmod-rtw89` |
| **`rtl9617c-wfo-firmware`** | `Firmware` | Source-built bare-metal wireless offload firmware installed to `/lib/firmware/rtl9617c/pe-radio.bin` |

---

## 🚀 Installation & Build

> [!IMPORTANT]
> **Required Main Tree**: To build **OpenWrt**, you **must** use [**lyq1996/rtl9617c-openwrt**](https://github.com/lyq1996/rtl9617c-openwrt) (`refactor` branch). To build **ImmortalWrt**, use [**crysister/rtl9617c-immortalwrt**](https://github.com/crysister/rtl9617c-immortalwrt). Both trees include the RTL9617C SoC kernel drivers and pre-configure `rtl9617c-packages` (vanilla upstream OpenWrt does not yet include the `rtl9617c` target).

```text
src-git rtl9617c https://github.com/crysister/rtl9617c-packages.git
```

```sh
./scripts/feeds update rtl9617c
./scripts/feeds install -a -p rtl9617c
```

Select `Kernel modules → Wireless Drivers → kmod-rtl9617c-wfo` in `make menuconfig` (automatically pulls `kmod-rtw89` and `rtl9617c-wfo-firmware`).

> **Host Build Toolchain**: Building `rtl9617c-wfo-firmware` from source requires MIPS32-capable `clang`, `ld.lld`, `llvm-objcopy` (17/18/19 or unversioned), and `python3` (for `check_pe_isa.py` validation).

---

## 🔗 Related Repositories

- 📦 Unified Package Feed: [crysister/rtl9617c-packages](https://github.com/crysister/rtl9617c-packages/blob/main/README_EN.md)
- ⚙️ Wired PE Offload Suite: [crysister/rtl9617c-pe-offload](https://github.com/crysister/rtl9617c-pe-offload/blob/main/README_EN.md)
- 📊 PE Coprocessor Dashboard: [crysister/luci-app-rtl9617c-pe](https://github.com/crysister/luci-app-rtl9617c-pe/blob/main/README_EN.md)
- 🏠 ImmortalWrt Main Tree: [crysister/rtl9617c-immortalwrt](https://github.com/crysister/rtl9617c-immortalwrt)

---

## 📄 License

Licensed under the **GNU General Public License v2.0 (GPL-2.0)** — see [LICENSE](LICENSE) for full details.
