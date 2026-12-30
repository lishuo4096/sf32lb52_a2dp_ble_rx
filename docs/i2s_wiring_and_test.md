# SF32LB52-DEVKIT-NANO I2S 接线与数字回环联调指南

本文档对应数字回环测试拓扑：

```text
PC 播放 -> ESP32-S31 USB Dongle (TX)
             │  [Classic A2DP: LDAC / LHDC-V5 / aptX-HD / aptX / aptX-LL / AAC / SBC]
             │  [BLE Audio: LC3 / LC3plus-HR]
             ▼
     SF32LB52-DEVKIT-NANO (RX, I2S1 Master TX, 32-bit slot / 24-bit stereo)
             │  [J1-10 PA29 BCK, J1-06 PA30 LRCK, J1-12 PA25 SDO, J1-07/14 GND (, 可选 J1-15 PA24 MCLK)]
             ▼
     ADAU1466 ASRC (I2S Slave RX) -> CH32V305 USB 声卡 -> PC 线路输入端点录音
```

---

## 1. SF32LB52-DEVKIT-NANO I2S1 引脚定义（J1 排针）

本工程使用 **J1 侧 2.54 mm 排针**上的第二组 **I2S1（AF3）** 复用引脚（`PA02..PA06` 在 DevKit-Nano 上接到了屏幕 FPC，不引出到排针）：

| 排针位置 | SF32LB52 引脚 | I2S1 复用功能 | 方向（Master TX） | 连接至 ADAU1466 ASRC 侧 | 说明 |
|---|---|---|---|---|---|
| **J1-10** | **PA29** | `I2S1_BCK` | 输出 | `BCLK_INx` | 位时钟，64×Fs（48k 时 3.072 MHz；96k 时 6.144 MHz） |
| **J1-06** | **PA30** | `I2S1_LRCK` | 输出 | `LRCLK_INx` | 帧时钟（标准 Philips I2S，低电平左声道、高电平右声道） |
| **J1-12** | **PA25** | `I2S1_SDO` | 输出 | `SDATA_INx` | 串行音频数据（32-bit 槽位，24-bit MSB 左对齐有效数据） |
| **J1-15** | **PA24** | `I2S1_MCLK` | 输出（可选） | 可悬空 | 48k 时 6.144 MHz，96k 时 12.288 MHz；ADAU1466 走 ASRC 时**无需连接 MCLK** |
| **J1-11** | **PA28** | `I2S1_SDI` | 输入（内部下拉） | 悬空 | 本工程仅用 TX，不需要接线 |
| **J1-07 / J1-14** | **GND** | `GND` | 共地 | `GND` | **必须就近共地**，线长尽量 < 15 cm 以保证 6.144 MHz BCLK 信号完整 |

> [!TIP]
> 串口日志与命令行（RT-Thread MSH）使用 `SF32LB52-DEVKIT-NANO` 板载 USB 转 UART1（默认 `1000000 bps 8N1`，具体以板载 `USART1` 配置为准）。

---

## 2. 第一步：无蓝牙单板 I2S 回环自检（强烈推荐先做）

在配对蓝牙前，先开启 SF32 板内 440 Hz 正弦波测试音，验证 `SF32LB52 -> ADAU1466 ASRC -> CH32V305 -> PC 录音` 整条数字回环通路正常：

```text
# 在 SF32LB52 UART1 MSH 终端输入：
rx i2s status
rx i2s rate 48000
rx i2s tone on
```

此时在 PC 端 `CH32V305` 线路输入端点应能直接录到干净的 **-6 dBFS、440 Hz 立体声正弦波**。接着验证 96 kHz 原生时钟：

```text
rx i2s rate 96000
rx i2s status
```

- 若 ADAU1466 ASRC 正常锁定 96 kHz 且录音仍为干净 440 Hz（无变调/爆音），说明 `SP_CLK_DIV=4` 硬件 2× 倍频工作完全正常。
- 若 96 kHz 出现异常，可执行 `rx i2s native96 off` 切回 48 kHz（自动启用软件 4 点 Catmull-Rom ASRC）并排查 BCLK/LRCK 示波器波形。
- 测试完毕后关闭测试音：

```text
rx i2s tone off
```

---

## 3. 第二步：ESP32-S31 USB Dongle (TX) 联调高清编码

打开 ESP32-S31 TX Dongle 的 USB CDC 虚拟串口（`VID:1209 PID:31B4`，例如 `COM75`，波特率任意，推荐 115200 8N1）。

### 3.1 扫描并连接 SF32LB52

```text
# ESP32-S31 TX 串口：
scan 10
list
# 找到名为 "SF32LB52 HiRes RX" 的条目（CoD=0x2C4404 [AUDIO]），记下序号或 MAC：
connect 0
info
```

等待 2~5 秒，看到 `A2DP Link : CONNECTED` 后查看 SF32 暴露的 7 路 Sink 编码能力：

```text
caps
```

预期可看到 `LDAC`、`LHDC-V5`（若 TX 支持识别厂商 ID `0x053A`）、`aptX-HD`、`aptX`、`aptX-LL`、`AAC-LC`、`SBC`。

### 3.2 逐项切换编码并走测试音 / PC 音频回环

```text
# 1) 先用 TX 板内 440 Hz 测试音跑通 LDAC 96 kHz HQ：
source tone
codec ldac 96000 hq
stream start
stats

# 2) 切换测试其他编码与采样率：
codec ldac 48000 hq
codec aac 48000
codec sbc 48000
codec auto

# 3) 切换为 PC USB 播放端点音频：
source usb
```

### 3.3 SF32LB52 侧同步观测命令（UART1 MSH）

```text
rx info        # 查看当前激活编码（LDAC / LHDC-V5 / aptX-HD / AAC / SBC / LC3 / LC3plus-HR）、采样率、双模状态
rx stats       # 查看收包、解码帧数、错误/丢包、单帧解码耗时 (avg/max us)、Ring 占用、ASRC ppm 与 I2S DMA 计数
rx i2s status  # 查看 I2S1 目标/实际采样率、native96 开关与 DMA 错误数
rx ble status  # 查看 BLE Audio (BAP/PACS/CIS/LC3/LC3plus-HR) 状态
rx clearbond   # 清空 Classic + BLE 绑定信息（重新配对时使用）
```

---

## 4. 烧录命令参考

已生成的烧录脚本位于 `project/build_sf32lb52-nano_n16r16_hcpu/download.bat`（配合 `sftool` 使用）：

```powershell
# 在工程编译目录执行（请确认 COM 号与开发板进入下载模式）：
cd c:\Users\lishuo\Documents\Antigravity\SF32\sf32lb52_a2dp_ble_rx\project\build_sf32lb52-nano_n16r16_hcpu
.\download.bat
```
