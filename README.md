# sf32lb52_a2dp_ble_rx (v2.0.0 Hi-Res Dual-Mode Edition)

在思澈科技 **SF32LB52-DEVKIT-NANO**（`sf32lb52-nano_n16r16`，`SiFli-SDK v2.5.2` + RT-Thread + 单核 240 MHz Cortex-M33）上实现的**蓝牙双模（Classic A2DP + BLE Audio）全高清音频接收器**。在不修改官方只读 SDK 一字节的前提下，实现 **9/9 全高清解码协议 + 零改 SDK BR/EDR→BLE CTKD 跨传输派生 + 硬件 20-bit AUDPLL 闭环 Bit-Perfect I2S1 Master TX 输出**，直连外部 ADAU1466 硬件 ASRC / DSP 进行数字音频链路传输。

## 核心特性

- **零改 SDK 的 7 路 Classic A2DP 全高清解码**：通过 `project/SConscript` 工程级覆写 `bts2_app_av.c` 并接入 `src/bt_a2dp_vendor_ext.c`，支持：
  - **Sony LDAC**（44.1 / 48 / 88.2 / 96 kHz，24-bit）
  - **Savitech LHDC-V5**（44.1 / 48 / 96 kHz，24-bit，含分片重组，热函数驻留 0 等待内部 SRAM）
  - **Qualcomm aptX-HD / aptX / aptX-LL**（44.1 / 48 kHz，24-bit，QMF 热路径驻留内部 SRAM）
  - **AAC-LC**（FAAD2 + RFC 3016 LATM `AudioMuxElement` 解包，512 KB 缓存 PSRAM 专享堆）
  - **SBC**（44.1 / 48 kHz）
- **零改 SDK 的 2 路 BLE Audio 解码**：替换 SDK 旧版 `zephyr_bt/liblc3`，集成工程局部高解析度 Google `liblc3`，支持 **标准 LC3**（8~48 kHz）与 **LC3plus-HR**（48 / 96 kHz、5 / 10 ms、24-bit），`CONFIG_BT_ISO_RX_MTU=640`。
- **零改 SDK BR/EDR → ZBT BLE CTKD 跨传输密钥派生**（`src/bt_ctkd_bridge.c` + `src/zbt_hci_sf.c`）：
  - 在 BTS2 经典蓝牙 + Zephyr ZBT BLE Audio 双协议栈架构上实现 Bluetooth Core Spec Vol 3 Part H 2.4.2.5（L2CAP 固定通道 `0x0007`）；
  - 实测 Android 手机配对经典蓝牙后自动派生 BLE LTK 并同步 IRK，详情页秒出原生 **“低功耗蓝牙音频 / LE Audio”开关**，双模无缝切换。
- **零软件 ASRC + 硬件 20-bit AUDPLL SDM 闭环 Bit-Perfect I2S1 Master TX**：
  - 通过 J1 排针第二组 I2S1 复用脚（**J1-06 `PA30` LRCK / J1-10 `PA29` BCK / J1-12 `PA25` SDO / 可选 J1-15 `PA24` MCLK**）输出 32-bit 槽位 / 24-bit 立体声，自动跟随蓝牙采样率原生输出 `44.1 / 48 / 88.2 / 96 kHz`（88.2/96 kHz 通过 `DEBUG_LOOP.SP_CLK_DIV=4` 硬件倍频）；
  - 彻底移除软件重采样，采用 1:1 Bit-Perfect 直通 + PI 水位伺服直接拉动硬件 20-bit Sigma-Delta 小数分频 Audio PLL（`hwp_audcodec->PLL_CFG3.SDIN`，步进 `0.116 ppm/LSB`，**0% CPU、零溢出**），下游对接 ADAU1466 硬件 ASRC。
- **UART1 MSH 诊断控制台**：支持 `rx info`、`rx stats`、`rx ctkd`、`rx events`、`rx i2s`、`rx ble`、`rx vol`、`rx dsp`、`rx disc`、`rx clearbond`，内置 240 MHz Cortex-M33 DWT 硬件周期计数器精确微秒级性能统计。

## 实机真实音乐 CPU 占用基准（SF32LB52 @ 240 MHz 单核 M33）

| 通道 / 编码 | 采样率与参数 | 单帧解码耗时 (avg / budget) | 解码 CPU 占比 | 错帧 / 溢出 |
|---|---|---|---:|---:|
| Classic **LHDC-V5** | 96 kHz, 900 kbps, 5 ms | `2,235 / 5,000 us` | **44.7%** | `0 / 0` |
| Classic **LHDC-V5** | 48 kHz, 900 kbps, 5 ms | `1,493 / 5,000 us` | **29.9%** | `0 / 0` |
| Classic **LDAC** | 96 kHz, HQ 990 kbps | `683 / 2,666 us` | **25.6%** | `0 / 0` |
| Classic **LDAC** | 48 kHz, HQ 909 kbps | `382 / 2,666 us` | **14.3%** | `0 / 0` |
| Classic **aptX-HD** | 48 kHz, 24-bit | `3,331 / 8,333 us` | **40.0%** | `0 / 0` |
| Classic **aptX** | 48 kHz | `5,258 / 13,333 us` | **39.4%** | `0 / 0` |
| Classic **aptX-LL** | 48 kHz, 5 ms | `1,990 / 5,000 us` | **39.8%** | `0 / 0` |
| Classic **AAC-LC** | 48 kHz, 256 kbps CBR | `7,396 / 21,333 us` | **34.7%** | `0 / 0` |
| Classic **SBC** | 48 kHz, bitpool 53 JS | `1,576 / 18,666 us` | **8.4%** | `0 / 0` |
| BLE Audio **LC3** | 48 kHz, 10 ms, 192 kbps (1 CIS 2 ch) | `1,951 / 10,000 us` | **19.5%** | `0 / 0` |
| BLE Audio **LC3plus-HR** | 96 kHz, 5 ms, 480 kbps (1 CIS 1 ch) | `793 / 5,000 us` | **15.9%** | `0 / 0` |

## 目录结构

- `project/`：SCons 构建脚本、`proj.conf`、`Kconfig`、`SConscript`（含零改 SDK 覆写与嵌入式 LCPU 配置）
- `src/`：应用源码、`bt_ctkd_bridge.c`、`zbt_hci_sf.c`、`bts2_app_av.c`、`bt_a2dp_vendor_ext.c`、`i2s_tx_output.c`
- `src/codecs/`：纯 C 高清解码库（`ldacdec`、`lhdcv5`、`openaptx`、HR `liblc3`）
- `inc/`：工程公共头文件与 `dwt_timer.h`
- `docs/migration_issues.md`：架构突破记录、CTKD 实测与全编码性能报告
- `docs/i2s_wiring_and_test.md`：`SF32LB52-DEVKIT-NANO` I2S 接线表与联调指南

## 构建与烧录（SiFli-SDK v2.5.2 + ARM GCC 15.2.1）

```powershell
# 在 project/ 目录下使用 SiFli-SDK v2.5.2 SCons 环境编译
scons --board=sf32lb52-nano_n16r16 -j8

# 使用官方 sftool 烧录（以实际串口为准）
sftool -c SF32LB52 -p COM83 -b 3000000 write_flash --verify output\main.bin@0x12020000 ftab.bin@0x12000000
```

也可直接用 VS Code 打开 `sf32lb52_a2dp_ble_rx.code-workspace` 并按 `Ctrl+Shift+B` 执行默认构建。

## License

本项目应用层代码采用 [MIT License](LICENSE) 开源；`src/codecs/` 下的第三方解码库遵循各自原始开源许可协议。
