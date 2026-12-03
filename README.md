<div align="center">

# 📶 rtl9617c-wfo

**Realtek RTL9617C (Taurus) 开源 Wi-Fi 硬件卸载（WFO）加速器：多 SSID 全双工无线硬件加速，全源码构建零闭源固件**

**简体中文** | [English](README_EN.md)

[![License: GPL-2.0](https://img.shields.io/badge/License-GPL--2.0-blue.svg)](LICENSE)
[![Target: RTL9617C](https://img.shields.io/badge/Target-RTL9617C%20(Taurus)-brightgreen.svg)](https://github.com/crysister/rtl9617c-packages)
[![Wi-Fi: rtw89 RTL8852CE / RTL8192XBE](https://img.shields.io/badge/Radios-RTL8852CE%20%7C%20RTL8192XBE-blueviolet.svg)](#核心卖点)
[![Firmware: 100% Built From Source](https://img.shields.io/badge/pe--radio.bin-100%25%20Source%20Built-success.svg)](#核心卖点)

*借助 RTL9617C 片上双核 Taroko MIPS32 协处理器（PE0 上行 RX / PE1 下行 TX）与 Linux 开源 `rtw89` 驱动深度协同，实现无闭源固件的无线硬件直通转发，显著降低高吞吐场景下的 ARM64 主核占用。*

</div>

---

## ✨ 核心卖点

- **⚡ 双核 PE 硬件分工，全双工无线数据面卸载**：由 **PE0** 专职接管无线接收与上行转发（RX Uplink + A-MSDU 解聚），**PE1** 专职接管下行硬件封装与聚合（TX Downlink + MPDU/A-MSDU），直接与片上 L3FE / NI 硬件转发引擎零拷贝对接，释放 ARM64 主 CPU 算力。
- **🔓 100% 全源码构建 `pe-radio.bin`，零闭源二进制**：区别于依赖原厂闭源固件的传统方案，本仓库完整开源 Taroko MIPS32 无线卸载裸机源码（`rtl9617c-radio-wd.c` / `uplink.h` / `downlink.h`），每次构建由 `clang` + `ld.lld` 从源码实时编译，并强制通过 `check_pe_isa.py` 验证 **Taroko 指令集严格兼容**。
- **🧩 纯净 Linux ABI 挂接 `rtw89`，支持多 SSID 与动态卸载**：通过独立内核注册接口 `<linux/rtl9617c-wfo.h>` 与 `kmod-rtw89` 动态挂接，不泄漏 `mac80211` / backports 内部结构体；完整支持多 SSID、AP 与 STA VIF 并发运行，并支持运行期安全 `rmmod rtl9617c-wfo` 卸载恢复。
- **🎯 适配 RTL9617C 无线一体机型**：原生面向搭载 **RTL8852CE（5 GHz）** / **RTL8192XBE（2.4 GHz）** 无线芯片的 RTL9617C 光猫路由一体机（如 **天邑 TYFZA1** 等）。
- **📊 实时诊断与 LuCI 深度联动**：在 `/sys/kernel/debug/ieee80211/phy*/pe_status` 实时暴露上下行 MPDU/A-MSDU 计数、Peer 槽位、PE0/PE1 利用率与异常状态，并自动对接 `luci-app-rtl9617c-pon` 与 `luci-app-rtl9617c-pe` 看板。

---

## 🖼️ 实机运行状态（天邑 TYFZA1 · 配合 `luci-app-rtl9617c-pe`）

<div align="center">
  <img src="docs/images/pe-wfo.png" alt="天邑 TYFZA1 双核 800 MHz PE0/PE1 无线硬件卸载 WFO 运行看板" width="95%" />
  <br />
  <sub>天邑 TYFZA1 实机运行：双核 800.0 MHz 无线 WFO 就绪，<code>phy0 / phy1</code> 2/2 射频已激活（<code>rtl9617c/pe-radio.bin</code>），PE0 负责上行 RX WFO、PE1 负责下行 TX WFO</sub>
</div>

---

## 🏗️ 数据面架构

```mermaid
flowchart LR
    STA["Wi-Fi 终端<br/>AP / STA 多 SSID"] <-->|"802.11ax/ac 空口"| RADIO["RTL8852CE / RTL8192XBE<br/>(开源 rtw89 驱动)"]
    RADIO -->|"RX 上行硬件环路"| PE0["PE0 · Taroko MIPS32<br/>pe-radio.bin (RX Uplink)"]
    PE0 -->|"DMA / NI 直通"| FE["RTL9617C L3FE / L2FE<br/>硬件转发引擎"]
    FE -->|"下行队列直发"| PE1["PE1 · Taroko MIPS32<br/>pe-radio.bin (TX Downlink)"]
    PE1 -->|"TX MPDU / A-MSDU"| RADIO
    FE <-->|"10G PON / 2.5G LAN"| WAN["外部网络 / 有线终端"]
```

---

## 📦 包含软件包

| 软件包 | 分类 | 说明 |
| :--- | :--- | :--- |
| **`kmod-rtl9617c-wfo`** | `Kernel modules → Wireless Drivers` | 树外内核驱动（`rtl9617c-wfo.ko`，优先级 61 自动加载），动态挂接 `kmod-rtw89` 并管理双核 PE WFO 生命周期 |
| **`rtl9617c-wfo-firmware`** | `Firmware` | 源码实时编译生成的裸机无线卸载固件 `/lib/firmware/rtl9617c/pe-radio.bin` |

---

## 🚀 安装与编译

> [!IMPORTANT]
> **主仓库要求**：编译 **OpenWrt** 请务必使用 [**lyq1996/rtl9617c-openwrt**](https://github.com/lyq1996/rtl9617c-openwrt)（`refactor` 分支），编译 **ImmortalWrt** 请使用 [**crysister/rtl9617c-immortalwrt**](https://github.com/crysister/rtl9617c-immortalwrt)（两者均已内置 RTL9617C 内核驱动与 `rtl9617c-packages` 源；原版上游 OpenWrt 尚未包含 `rtl9617c` 平台）。

将统一软件源添加到 `feeds.conf.default`：

```text
src-git rtl9617c https://github.com/crysister/rtl9617c-packages.git
```

更新并安装：

```sh
./scripts/feeds update rtl9617c
./scripts/feeds install -a -p rtl9617c
```

在 `make menuconfig` 中勾选：
- `Kernel modules → Wireless Drivers → kmod-rtl9617c-wfo`（自动拉取 `kmod-rtw89` 与 `rtl9617c-wfo-firmware`）

> **宿主机编译依赖**：构建 `rtl9617c-wfo-firmware` 需要宿主机具备支持 MIPS32 目标的 `clang`、`ld.lld`、`llvm-objcopy`（17/18/19 或默认版本）及 `python3`（用于 `check_pe_isa.py` 指令集安全校验）。

---

## 🔗 关联仓库

- 📦 统一软件源集合：[crysister/rtl9617c-packages](https://github.com/crysister/rtl9617c-packages)
- ⚙️ 有线 PE 协处理器套件：[crysister/rtl9617c-pe-offload](https://github.com/crysister/rtl9617c-pe-offload)
- 📊 PE 协处理器看板：[crysister/luci-app-rtl9617c-pe](https://github.com/crysister/luci-app-rtl9617c-pe)
- 🏠 ImmortalWrt 主仓库：[crysister/rtl9617c-immortalwrt](https://github.com/crysister/rtl9617c-immortalwrt)

---

## 📄 开源协议

本项目基于 **GNU General Public License v2.0** 协议开源，详见 [LICENSE](LICENSE)。
