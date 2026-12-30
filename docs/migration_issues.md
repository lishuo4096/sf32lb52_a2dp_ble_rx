# ESP32-S31 → SF32LB52 高清双模音频接收器移植与突破记录（v2.0.0）

本文档记录将 `esp32s31_a2dp_ble_rx` 复刻至思澈科技 **SF32LB52-DEVKIT-NANO**（`sf32lb52-nano_n16r16` + `SiFli-SDK v2.5.2` + RT-Thread + EIDE ARM GCC 15.2.1），并**在不修改只读 SDK 一行代码的前提下突破全系高清解码协议**的架构改造、问题解决与待上板实测项。

---

## 1. v2.0.0 全链路能力总览（9 路高清解码 + 纯 I2S Master TX）

| 模块 | 状态 | 实现文件 | 说明 |
|---|---|---|---|
| **Classic A2DP 7 路解码协议** | 已集成并链接验证 | `src/bts2_app_av.c`, `src/bt_a2dp_vendor_ext.c`, `src/audio_decoder_pipeline.c`, `src/codecs/{ldacdec,lhdcv5,openaptx}` | **零改 SDK**：`project/SConscript` 过滤 SDK `bts2_app_av.c`，以工程局部 `src/bts2_app_av.c` 暴露 7 个 Sink SEID：`SEID 1` SBC、`SEID 2` AAC-LC (FAAD2)、`SEID 5` **Sony LDAC** (44.1/48/88.2/96 kHz)、`SEID 6` **Savitech LHDC-V5** (44.1/48/96 kHz 含分片重组)、`SEID 7` **Qualcomm aptX-HD** (44.1/48 kHz 24-bit)、`SEID 8` **aptX** (0-byte RTP)、`SEID 9` **aptX-LL** (0-byte RTP) |
| **BLE Audio 2 路解码协议** | 已集成并链接验证 | `src/bt_le_audio_rx.c`, `src/codecs/liblc3/` | **零改 SDK**：`project/SConscript` 过滤旧版 `zephyr_bt/liblc3/*.c`，以工程局部高解析度 Google `liblc3` 替换，解锁 **标准 LC3**（8~48 kHz, 7.5/10 ms）与 **LC3plus-HR**（48/96 kHz, 5/10 ms, 24-bit, `LC3_HR_MAX_FRAME_BYTES=625`），`CONFIG_BT_ISO_RX_MTU=640` |
| **蓝牙双模切换与仲裁逻辑** | 1:1 完整复刻 | `src/bt_a2dp_sink_app.c`, `src/bt_le_audio_rx.c`, `src/audio_decoder_pipeline.c` | CoD `0x2C4404`（含 Bit 14 LE Audio）、统一设备名 `"SF32LB52 HiRes RX"`、BLE 扩展广播不置位 `BT_LE_AD_NO_BREDR`；BLE 推流抢占音频后端并静默关闭 Classic Scan，Classic 包静默丢弃；BLE 停流释放 LC3 内存并无缝回切仍在推流的 Classic A2DP（OPEN-015） |
| **纯 I2S Master TX 输出** | 已集成并上板实测 | `src/i2s_tx_output.c`, `inc/i2s_tx_output.h` | 针对 `SF32LB52-DEVKIT-NANO` 复用 J1 2.54 mm 排针上的 I2S1 AF3 引脚（`J1-06 PA30 LRCK`、`J1-10 PA29 BCK`、`J1-12 PA25 SDO`、`J1-15 PA24 MCLK`，避开仅连至 LCD FPC 的 `PA02..PA06`），输出 32-bit 槽位 / 24-bit 立体声数字音频直连 ADAU1466 ASRC；44.1/48 kHz 原生锁 Audio PLL，88.2/96 kHz 零改 SDK 切换 `DEBUG_LOOP.SP_CLK_DIV`（8→4）倍频输出，内置 440 Hz 立体声测试音 |
| **异步时钟追踪与定点 ASRC** | 1:1 完整复刻 | `src/audio_ring.c`, `src/audio_backend_a2dp_rx.c` | 64 KB SPSC 环形缓冲 + 32 ms 预填 + Q24 PI 异步频偏追踪（±1500 ppm）+ 同采样率直通 + 跨采样率 24-bit 4 点 Catmull-Rom 重采样 |
| **串口控制台（无 USB 依赖）** | 已集成并链接验证 | `src/rx_console.c` | 移除全部 CherryUSB 依赖，通过 UART1 RT-Thread MSH 提供 `rx <cmd>`，新增 `rx i2s [status\|rate\|tone\|native96]` |

---

## 2. 第一阶段问题解决状态（ISSUE-001 ~ ISSUE-003 均已突破）

### ISSUE-001（已消除）：USB Full-Speed 带宽瓶颈 → 改用纯 I2S Master TX
- **原限制**：SF32LB52 仅具备 USB 2.0 Full-Speed，不支持 96 kHz UAC2。
- **v2.0.0 方案**：按用户硬件测试链路（`ESP32-S31 TX Dongle -> SF32LB52-DEVKIT-NANO -> I2S -> ADAU1466 ASRC -> CH32V305 -> Line-In`）彻底移除 USB，采用 J1 排针 `PA30(LRCK)/PA29(BCK)/PA25(SDO)/PA24(MCLK)` I2S1 Master TX（32-bit/24-bit 立体声），并通过 `DEBUG_LOOP.SP_CLK_DIV=4` 原生支持 88.2/96 kHz。

### ISSUE-002（已零改 SDK 突破）：BTS2 协议栈支持 LDAC / LHDC-V5 / aptX-HD / aptX / aptX-LL
- **核心发现**：只读闭源库 `libbts2` 对 AVDTP 能力 TLV（`av_get_[all_]capabilities_rsp_acp(conn_id, tlabel, len, U8*)`）和原始媒体包（`AV_MTU_SIZE=1005`）完全透传，限制全部位于开源适配层 `bts2_app_av.c`。
- **v2.0.0 实现**：
  1. 在 `project/SConscript` 中利用 `Flatten(sdk_objs)` 按基名剔除 SDK 的 `bts2_app_av.c`，以工程局部 `src/bts2_app_av.c` 接管编译链接。
  2. 新增 `src/bt_a2dp_vendor_ext.c` 处理 5 个 Non-A2DP (`0xFF`) Sink SEID 的 `DISCOVER`、`GET_CAPABILITIES`、`GET_ALL_CAPABILITIES`、`SET_CONFIGURATION` 解析。
  3. 修正了原 SDK `BTS2MU_AV_STREAM_DATA_IND` 先调用 `bt_av_hdl_streamdata_ind()`（会 `bfree` 并忽略非 SBC/AAC 编码）再通知应用层的潜在 UAF/拦截缺陷：改为先将完整原始媒体帧投递给 `BT_NOTIFY_A2DP_DATA_IND`，再释放 `msg->data`。

### ISSUE-003（已零改 SDK 突破）：ZBT 模式下解锁高解析度 LC3plus-HR
- **核心发现**：SDK `external/liblc3` 本身就是支持 `LC3_HR_MAX_FRAME_BYTES=625`（48/96 kHz、5/10 ms、24-bit）的 Google liblc3，只是被 `zephyr_bt/liblc3` 旧版覆盖。
- **v2.0.0 实现**：在 `project/SConscript` 中剔除 `/zephyr_bt/liblc3/`，将高解析度 `liblc3` 拷贝至工程 `src/codecs/liblc3/`，并在 `src/SConscript` 中以 `LOCAL_CCFLAGS` 前置 `-I` 路径，同时在 `src/bt_le_audio_rx.c` 加入 `#ifndef LC3_HR_MAX_FRAME_BYTES #error` 编译期强校验。

### ISSUE-004 ~ ISSUE-005（保留观察与待上板实测项）
1. **BTS2 + ZBT 双协议栈 CTKD**：需实机与 Android 手机及 ESP32-S31 TX Dongle 联合验证配对与切换行为。
2. **LHDC-V5 96 kHz 单核 M33 实时算力预算**：SF32LB52 HCPU 为单核 240 MHz Cortex-M33（带 `fpv5-sp-d16` 单精度 FPU）。已去掉 `LHDC_HOST_BUILD` PC 调试钩子、全部高清解码库开启 `-O3 -fsingle-precision-constant`；96 kHz 5 ms 帧的实测单帧耗时需上板通过 `rx stats` 的 `DecTime (avg/max us)` 评估。
3. **88.2 / 96 kHz I2S `SP_CLK_DIV=4` 实机波形验证**：理论值基于 `drv_i2s_audio.c` 内置 `I2S_USE_DOUBLE_MCLK` 的 `SP_CLK_DIV=4`（`i2s_gclk = 12.288 / 11.2896 MHz`、`BCLK = 6.144 / 5.6448 MHz`、`LRCK = 96 / 88.2 kHz`）。上板后请用示波器或 ADAU1466 ASRC 锁定状态实测；如存在任何时序异常，可即时通过串口命令 `rx i2s native96 off` 切回 44.1/48 kHz + 软件定点 ASRC 兜底。
4. **BLE ISO MTU > 251 B（LC3plus-HR 高码率分片）**：HCPU 侧已配置 `CONFIG_BT_ISO_RX_MTU=640`，需上板确认 LCPU 控制器固件支持 ISO SDU 分片重组。
5. **aptX / aptX-LL 无 RTP 头实机验证**：部分发送端（如部分 Android / ESP32 TX）在 aptX/aptX-LL 下不加 12 字节 RTP 头、`bts2_app_av.c` 已直接把 `msg->data` 原样送入解码管线（`audio_decoder_pipeline.c` 按 `rtp_offset=0` 解码），上板实测时若对端带有 RTP 头需核对 `rx stats` 的同步字节统计。

---

## 3. v2.0.0 实机烧录与空口全链路实测报告（SF32LB52-DEVKIT-NANO）

- **目标板型**：`sf32lb52-nano_n16r16`（16 MB NOR Flash + 16 MB PSRAM，串口 `COM83`）
- **工具链**：EIDE ARM GCC `15.2.1` + `SiFli-SDK v2.5.2`（SDK 本体 **0 字节修改**）+ 官方 `sftool 0.2.5`
- **目录合规校验**（`validate_layout.py`）：`PASS (0 个错误, 0 个警告)`
- **三重构建判据**（`build_sf32lb52_project.py build --board sf32lb52-nano_n16r16 --toolchain gcc`）：`PASS`
  - **ROM**：`1,171,372 B / 7,340,032 B`（`16.0%`）| **RAM**：`180,972 B / 523,264 B`（`34.6%`）| **`main.bin`**：`1,172,748 B`（含 6,592 B 嵌入式 LCPU ZBT 双模固件）

### 3.1 零改 SDK 跨传输密钥派生（BR/EDR → ZBT BLE CTKD）实测
- **实现文件**：`src/bt_ctkd_bridge.c`、`inc/bt_ctkd_bridge.h`、`src/zbt_hci_sf.c`（`project/SConscript` 过滤 SDK 原版 `zbt_hci_sf`）。
- **核心机制**：双模栈就绪后写入控制器 Page 1 特性位 `0x0F`（`SSP=1, LE=1, Simul=1, SC=1`）；TX 侧补丁 `L2CAP_INFO_RSP(0x0002)` 置位 Bit 7；RX 侧直接截获 `L2CAP_INFO_REQ(0x0003)` 合成 24 B `L2CAP_INFO_RSP(Mask=0x82)` 开放 `CID 0x0007`；在 `sys_work` 上执行 Core Spec Vol 3 Part H 2.4.2.5（`h7("tmp2", LK)` + `h6(..., "brle")`）派生 16 字节 BLE LTK 并通过 `bt_keys_get_type()` / `bt_id_add()` / `bt_keys_store()` 注入 Zephyr 密钥库。
- **Android 手机实机联调结果**：**一次打通**（`info02_patch=1 | info03_rsp=1 | smp_rx=3 | ltk_ok=1 | irk_rx=1`），手机配对经典蓝牙后 74 ms 内自动建链 BLE 并用派生 LTK 完成加密认证（`BLE SEC lvl=2 err=0`），原生弹出 **“低功耗蓝牙音频 / LE Audio”开关**，经典蓝牙与 BLE Audio 双模切换丝滑无卡顿。

### 3.2 真实音乐（《一万次悲伤》）全编码 CPU 实测基准（240 MHz DWT 精确微秒计时 vs ESP32-S31 @ 360 MHz）

| 协议与参数 | ESP32-S31 @ 360 MHz (`bench_results.json`) | SF32LB52 @ 240 MHz（优化后，0 等待 SRAM + DWT） | 主频折算比 (SF32 / S31) | I2S1 + 硬件 AUDPLL SDM 闭环 |
|---|---:|---:|---:|---|
| **Classic LHDC-V5** 96 kHz 900k (5 ms) | `1,490 us` (**29.8%**) | **`2,235 us` (44.7%)**, max `2,642 us` | **1.50×**（与 360/240 精确一致） | `96000 Hz`, `SDIN=202366 (+121 ppm)`, `ovr=0` |
| **Classic LHDC-V5** 48 kHz 900k (5 ms) | `~1,000 us` (~20%) | **`1,493 us` (29.9%)**, max `1,642 us` | ~1.50× | `48000 Hz`, `ovr=0, und=0` |
| **Classic LDAC** 96 kHz HQ (2.67 ms) | `392 us` (**14.7%**) | **`683 us` (25.6%)**, max `810 us` | 1.74× | `96000 Hz`, `SDIN=200399 (-108 ppm)`, `ovr=0, und=0` |
| **Classic LDAC** 48 kHz HQ (2.67 ms) | `257 us` (**9.6%**) | **`382 us` (14.3%)**, max `490 us` | **1.49×** | `48000 Hz`, `SDIN=201550 (+26 ppm)`, `ovr=0, und=0` |
| **Classic aptX-HD** 48 kHz (8.33 ms) | `3,991 us` (**47.8%**) | **`3,331 us` (40.0%)**, max `3,910 us` | **0.83×（SF32 更快）** | `48000 Hz`, `SDIN=205261 (+458 ppm)`, `ovr=0, und=0` |
| **Classic aptX** 48 kHz (13.33 ms) | `6,185 us` (**46.3%**) | **`5,258 us` (39.4%)**, max `6,376 us` | **0.85×（SF32 更快）** | `48000 Hz`, `SDIN=203448 (+247 ppm)`, `ovr=0, und=0` |
| **Classic aptX-LL** 48 kHz (5 ms) | — | **`1,990 us` (39.8%)**, max `2,562 us` | — | `48000 Hz`, `SDIN=201533 (+24 ppm)`, `ovr=0, und=0` |
| **Classic SBC** 48 kHz bp53 JS | `112 us / 2,666` (**4.2%**) | **`1,576 us / 18,666` (8.4%)**, max `1,659 us` | 2.0×（SiFli 软 SBC） | `48000 Hz`, `SDIN=205037 (+432 ppm)`, `ovr=0, und=0` |
| **Classic AAC** 48 kHz 256k CBR | `10,799 us` (**50.6%**) | **`7,396 us` (34.7%)**, max `22,704 us`（首帧初始化） | **0.68×（SF32 更快）** | `48000 Hz`, `SDIN=205364 (+470 ppm)`, `0 错帧/0 溢/0 欠` |
| **BLE Audio LC3** 48 kHz 10 ms 192k | `1,033 us` (**10.3%**, 2 ch) | `1,951 us` (**19.5%**, 手机 2 ch) / `1,059 us` (**10.6%**, TX 1 ch) | ~1.89× | `48000 Hz`, `ovr=0, und=0` |
| **BLE Audio LC3plus-HR** 96 kHz 5 ms 480k | `1,630 us / 10ms` (**16.3%**, 2 ch) | **`793 us / 5ms` (15.9%, TX 1 ch)**（2 ch 约 ~31.8%） | ~1.95× | `96000 Hz`, `SDIN=199823 (-175 ppm)`, `ovr=0, und=0` |

### 3.3 已完成的架构升级与实机验证项
1. **彻底移除软件 ASRC + 启用硬件 20-bit AUDPLL SDM 闭环拉频**：[audio_backend_a2dp_rx.c](file:///c:/Users/lishuo/Documents/Antigravity/SF32/sf32lb52_a2dp_ble_rx/src/audio_backend_a2dp_rx.c) 改为 100% Bit-Perfect 1:1 PCM 直通 + PI 水位伺服，驱动 [i2s_tx_output.c](file:///c:/Users/lishuo/Documents/Antigravity/SF32/sf32lb52_a2dp_ble_rx/src/i2s_tx_output.c) 动态更新 `hwp_audcodec->PLL_CFG3.SDIN`（`0.116 ppm/LSB`，无 `RSTB` 无毛刺更新），全编码实测 **`ovr=0`**，直接输出原采样率对接 ADAU1466 硬件 ASRC（96 kHz 系统从机接收）。
2. **热解码器迁入 0 等待内部 SRAM**：`LHDC_HOT`（`esp_attr.h` -> `.l1_ret_text_lhdc`）与 `openaptx`（`.l1_ret_text_aptx` / `.l1_ret_rodata_aptx`）迁入内部 SRAM（RAM 总用 `200,956 / 523,264 B`，仍剩 `322 KB`），LHDC-V5 96 kHz 耗时由 `3,774 us (75.5%)` 降至 **`2,235 us (44.7%)`**。
3. **240 MHz DWT 硬件精确微秒计时**：[dwt_timer.h](file:///c:/Users/lishuo/Documents/Antigravity/SF32/sf32lb52_a2dp_ble_rx/inc/dwt_timer.h) 基于 `DWT->CYCCNT` 与 `HAL_RCC_GetHCLKFreq(CORE_ID_HCPU)`，消除 1 ms tick 量化误差。
4. **线程栈与 BLE 重配对加固**：`hci_rx_th` 扩至 `2048 B`（实测峰值水位由 `98%` 降至 `49%`）；开启 `CONFIG_BT_SMP_ALLOW_UNAUTH_OVERWRITE=y`。
5. **Classic AAC-LC 全链路打通（9/9 全编码达成）**：在 [audio_decoder_pipeline.c](file:///c:/Users/lishuo/Documents/Antigravity/SF32/sf32lb52_a2dp_ble_rx/src/audio_decoder_pipeline.c) 中实现 RFC 3016 LATM `AudioMuxElement` 拆包 + `NeAACDecInit2()`，并以 `PSRAM_DATA_START_ADDR (0x60200000)` 划出 `512 KB` 缓存 PSRAM `rt_memheap` 接管 `faad_malloc / faad_free`，彻底解决 FAAD2 `69.3 KB` 连续分配 OOM（AAC 播流时内部 SRAM 仍有 `130.8 KB` 富余，**34.7% CPU 反超 ESP32-S31 50.6%**）。
