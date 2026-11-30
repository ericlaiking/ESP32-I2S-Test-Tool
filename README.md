# ESP32 Full-Duplex I2S / PCM / TDM Signal & Mic Test Tool (v2.0.0)

基於 ESP32 / ESP32-S3 原生 ESP-IDF v5+ 全雙工 I2S 驅動 (`driver/i2s_std.h` & `driver/i2s_tdm.h`) 開發的音訊介面測試工具，同時支援 **TX 下行放音測試** 與 **RX 上行 Mic 錄音 / 即時分析 / 鸚鵡模式 / Loopback**。

## 主要功能

### 1. 支援 8 種音訊序列格式 (TX & RX 共用同步時脈)
| 格式代碼 | 名稱 | WS (LRCK) 波形 | Data 位移 / 對齊 |
| :--- | :--- | :--- | :--- |
| `I2S` | **STD I2S (Philips)** | 50% Duty, Low = Left | 延遲 1 BCLK (Left-aligned) |
| `PCM_A` | **PCM-A (DSP-A Short)** | 1 BCLK 高脈衝 | 延遲 1 BCLK |
| `PCM_B` | **PCM-B (DSP-B Short)** | 1 BCLK 高脈衝 | 無延遲 (0 BCLK) |
| `LJ` | **Left-Justified** | 50% Duty, High = Left | 無延遲 (Left-aligned) |
| `RJ` | **Right-Justified** | 50% Duty, High = Left | 靠右對齊 Slot LSB (e.g. 16-in-32b) |
| `MSB` | **MSB-First (WS Low=L)** | 50% Duty, Low = Left | 無延遲 (0 BCLK) |
| `PCM_LA` | **PCM-A Long Sync** | 1 Slot 寬度高脈衝 | 延遲 1 BCLK |
| `PCM_LB` | **PCM-B Long Sync** | 1 Slot 寬度高脈衝 | 無延遲 (0 BCLK) |

### 2. 多樣化 BCLK 頻率控制（8/16/48 kHz 同源為主）
- **快速 SR 按鈕**：`8k / 16k / 24k / 32k / 48k / 96k / 192k Hz`（另含 44.1k 系列）
- **ESP32 Classic (Full-Duplex STD 2-Slot)**：`16FS / 32FS / 48FS / 64FS` (`128 kHz ~ 12.288 MHz`)
- **ESP32-S3 (Full-Duplex STD + TDM 2~16 Slots)**：`16FS ~ 512FS` (48kHz 同源下涵蓋 31 種 BCLK，最高 `24.576 MHz`)

### 3. 全方位 Mic 上行 (RX) 測試（四合一，避免 Echo 衝突）
- **A. 即時 RX 電平與頻率分析 (5 Hz)**：雙聲道 VU Meter (`RMS / Peak dBFS`)、`DC Offset`、ESP32 端 256-pt FFT 主頻偵測、`Raw Hex Sample`、**TDM Active Slot Bitmask (`S0..S15`)** 與 Clipping 警報。
- **B. WAV 錄音 + PC 播放 + 時域波形與 1024-pt FFT 頻譜**：錄音期間**強制將 TX 靜音（100% 零 Echo/嘯叫）**，錄完經 Base64 傳回 PC 存 `.wav`，直接用 PC 喇叭播放並於 Tool 檢視波形與頻譜峰值。
- **C. 鸚鵡模式 (Parrot Mode)**：先靜音錄音 1~4 秒到 ESP32 RAM/PSRAM，錄完再將聲音播回 DUT 喇叭（無同時收放回授問題）。
- **D. 即時 Loopback（耳機監聽專用）**：RX → 可調 Gain (`-24 ~ +12 dB`, 預設 `-6 dB`) + 聲道路由 → TX。

---

## 硬體接線 (Full-Duplex，可於 Tool 動態修改 GPIO)

| 訊號 | ESP32 (Classic) 預設 | ESP32-S3 預設 | 接到 DUT / Codec |
| :--- | :---: | :---: | :--- |
| **BCLK** | `GPIO 21` | `GPIO 5` | `I2S_BCLK / SCK (IN)` |
| **WS (LRCK)** | `GPIO 22` | `GPIO 6` | `I2S_WS / LRCK (IN)` |
| **DOUT (TX 下行)** | `GPIO 27` | `GPIO 7` | `I2S_DIN (Playback)` |
| **DIN (RX 上行 Mic)** | `GPIO 34` (純輸入腳) | `GPIO 17` | `I2S_DOUT (Mic Uplink)` |
| **MCLK (選用)** | `-1`（僅限 `GPIO 0`） | `-1`（任意 GPIO 如 `GPIO 4`） | `MCLK (Optional IN)` |
| **GND** | `GND` | `GND` | **`GND`（必須共地）** |

> 完整彩色接線圖已內嵌於 Tool 的 **`Wiring Guide (接線圖)`** 分頁中。

---

## 快速開始
1. 用 Arduino IDE（ESP32 Core 3.x）燒錄 `esp32_i2s_generator/esp32_i2s_generator.ino`（ESP32-S3 插原生 USB 孔時請開啟 `Tools → USB CDC On Boot: Enabled`）。
2. 直接執行 `dist\ESP32_I2S_Tool_v2.0.0.exe`（或 `run_tool.bat`），選擇 COM Port 連線即可開始上下行測試。
