<div align="center">

<img src="docs/app_icon.png" width="112" alt="ESP32 I2S Test Tool Icon" />

# ESP32 I2S Test Tool — Full-Duplex Audio Workbench

基於 **ESP32 / ESP32-S3**（ESP-IDF v5+ 原生 I2S 驅動）的全雙工多格式音訊測試工具與 PC GUI，專為 **Audio Codec / DSP / Bluetooth SoC (I2S / PCM / TDM Slave)** 的下行放音與上行麥克風驗證打造。  
A full-duplex multi-format I2S / PCM / TDM signal generator & zero-echo microphone uplink test workbench for **ESP32 / ESP32-S3**.

[![Hardware](https://img.shields.io/badge/Hardware-ESP32--S3%20%7C%20ESP32-0284c7?style=flat-square)](https://github.com/ericlaiking/ESP32-I2S-Test-Tool)
[![Firmware](https://img.shields.io/badge/Firmware-ESP--IDF%20v5%2B%20(Core%203.x)-6d28d9?style=flat-square)](esp32_i2s_generator/esp32_i2s_generator.ino)
[![PC Tool](https://img.shields.io/badge/PC%20Tool-Windows%20EXE%20%7C%20Python%203-0d9488?style=flat-square)](esp32_i2s_tool.py)
[![Release](https://img.shields.io/github/v/release/ericlaiking/ESP32-I2S-Test-Tool?style=flat-square&color=16a34a)](https://github.com/ericlaiking/ESP32-I2S-Test-Tool/releases/latest)
[![License](https://img.shields.io/badge/License-MIT-475569?style=flat-square)](LICENSE)

</div>

> **簡介 / Overview**：本工具將常見的 **I2S / PCM / TDM** 訊號產生器與 **無回音 Mic 錄音/頻譜分析儀** 整合至單片 ESP32 開發板，無需昂貴音訊儀器即可完成硬體端到端（Playback + Mic Uplink）驗證。所有測試功能皆具獨立開關，操作直覺且避免爆音與聲學回授。

---

## 介面預覽與操作 / Preview & GUI Guide

### 1. 主控台 (`Control Workbench`) — 時脈、TX 下行與 RX 即時測試
![Control Workbench GUI](docs/gui_workbench.png)

| 編號 | 區域 | 操作說明 |
| :---: | :--- | :--- |
| **①** | **連線與晶片狀態** | 選擇 ESP32 的 **COM Port** 點 **`Connect`**；連線後自動偵測晶片型號與支援上限（如 `ESP32-S3 \| TDM 16~128FS`）。 |
| **②** | **`⚡ I2S CLK` 總開關** | **僅控制 BCLK / WS (+ MCLK) 時脈輸出**；未啟用 TX 時 DOUT 輸出純靜音 `0x0000`，避免突發爆音。 |
| **③** | **Bus Clock & Format** | 可從上方 **`Preset`** 一鍵載入常用設定，或調整 `Format`、`Sample Rate`、`BCLK (at SR)`（自動過濾超出硬體上限選項）、`Slot/Data Bits`、`Inv` 與 `MCLK`；底部即時回報硬體 `Actual BCLK / ppm`。 |
| **④** | **Timing Diagram** | 隨參數即時繪製 Logic Analyzer 波形（BCLK / WS / Data 對齊與延遲），方便直接比對示波器。 |
| **⑤** | **TX Tone Generator** | 獨立開關下行測試音（Sine / Square / Triangle / Saw / Hex / Zero，支援雙頻、TDM All Slots 與 `-60 ~ 0 dBFS` 音量）。 |
| **⑥** | **RX Live Meter** | 獨立開關上行即時量測；可選監聽的 TDM **`Monitor Slots L / R`**，顯示雙聲道 VU、`RMS/Peak/DC`、主頻、`Raw Hex` 與 **`Active Slots`**。 |
| **⑦** | **Parrot Mode (鸚鵡)** | 點 **`▶ Run Parrot`** → 靜音錄下 DUT Mic 聲音（零回音）→ 錄完立刻從 DOUT 播回 DUT 喇叭；點 **`↻ Replay`** 可重播。 |
| **⑧** | **Live Loopback** | 將 DIN 即時轉發到 DOUT（可調 Gain 與聲道路由）。⚠️ **僅限耳機監聽**，外放喇叭會產生聲學嘯叫。 |

---

### 2. 無回音錄音與頻譜 (`WAV Recorder & FFT`) — Mic 深度分析
![WAV Recorder & FFT GUI](docs/gui_wav_fft.png)

| 編號 | 區域 | 操作說明 |
| :---: | :--- | :--- |
| **①** | **錄音參數** | 設定 `Duration (ms)` 與 `Mono / Stereo`（右側顯示目前取樣率下的最大緩衝長度）。 |
| **②** | **`● Record & Fetch WAV`** | 確認右上角 `⚡ I2S CLK` 已開啟後點擊；**錄音期間強制靜音 TX（100% 零回音）**，錄畢自動下載至 PC。 |
| **③** | **PC 播放與匯出** | 點 **`▶ Play on PC`** 直接用電腦試聽，點 **`💾 Save WAV As...`** 存成標準 `.wav`（底部狀態列顯示存檔路徑）。 |
| **④** | **波形與 1024-pt FFT** | 繪製時域波形與 Hann 窗 FFT 頻譜，自動標註 Peak 頻率與 dBFS，快速判別底噪、失真或雜訊。 |

---

### 3. 接線圖與動態改腳位 (`Wiring & GPIO Pins`) — 免重燒錄換腳位
![Wiring & GPIO Pins GUI](docs/gui_wiring.png)

- **① GPIO 即時指派**：直接修改 `BCLK / WS / DOUT / DIN / MCLK` 腳位（設 `-1` 關閉），點 **`Apply Pins`** 立即生效；點 **`Reset Board Defaults`** 還原預設值。
- **② 內建接線圖**：隨時切換檢視 **ESP32-S3** 與 **ESP32 Classic** 全雙工接線示意圖。
- **分頁 4 (`Serial Console`)**：檢視完整指令紀錄與手動下發除錯指令（如 `STATUS`、`HELP`）。

> [!TIP]
> **10 秒自我驗證（免接外部 Codec）**：用杜邦線短接 ESP32-S3 **`GPIO 7 (DOUT) ↔ GPIO 17 (DIN)`**（ESP32 為 `27 ↔ 34`），依序開啟 **`⚡ I2S CLK`**、**`TX Tone (1kHz, -6dBFS)`** 與 **`RX Live Meter`**，畫面會立即顯示 `RMS ≈ -9.0 dB`、`Freq ≈ 1000.0 Hz`，快速確認板子與格式正常！

---

## 核心特色 / Features

- **獨立開關引擎**：`I2S CLK` 總開關與 `TX Tone / RX Meter / WAV / Parrot / Loopback` 完全解耦，操作如專業儀器。
- **8 種序列格式**：`STD I2S`、`PCM-A`、`PCM-B`、`LJ`、`RJ`、`MSB-First`、`PCM-A/B Long Sync`，涵蓋 8 ~ 192 kHz（含 44.1 kHz 系列）與 `16FS ~ 128FS`。
- **完整全雙工 Mic 測試**：提供即時量測、無回音 WAV + 1024-pt FFT、Parrot 鸚鵡回放與耳機直通監聽四種模式。
- **跨晶片自動適配**：單一韌體同時支援 **ESP32-S3** 與 **ESP32 Classic**，連線自動偵測晶片能力與硬體時脈上限。

---

## 支援硬體與接線 / Hardware & Wiring

同一份 [esp32_i2s_generator.ino](esp32_i2s_generator/esp32_i2s_generator.ino) 可直接編譯燒錄至下列晶片：

| 型號 | 推薦度 | 模式與硬體上限 | 8 kHz / 48 kHz 最高 BCLK | 預設腳位 (`BCLK / WS / DOUT / DIN`) | 備註 |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **ESP32-S3** *(DevKitC-1 / N16R8)* | ⭐⭐⭐ **首推** | **STD + TDM (128FS)** | 1.024 MHz / 6.144 MHz | `5 / 6 / 7 / 17` | 支援 PSRAM 長錄音；原生 USB-C 下載 WAV < 1s |
| **ESP32 (Classic)** *(WROOM-32)* | ⭐⭐ 相容 | **STD (64FS)** | 512 kHz / 3.072 MHz | `21 / 22 / 27 / 34` | 支援 APLL 低誤差時脈；內建 SRAM |
| **ESP32-C3 / C6** | ⭐ 相容 | **STD + TDM (128FS)** | 1.024 MHz / 6.144 MHz | 可於 GUI 動態調整 | 內建 SRAM |

> [!WARNING]
> ESP32 / ESP32-S3 GPIO 皆為 **3.3V 邏輯電位**（若 DUT 為 1.8V 請務必加裝電平轉換器），且與 DUT **必須共地 (`GND`)**。  
> ESP32-S3 原生 I2S 暫存器（6-bit `tx_half_sample_bits`）單 Frame 硬體上限固定為 **128FS**，Tool 會自動過濾超限選項。

<details>
<summary><b>點擊展開：ESP32 Classic 完整接線圖</b></summary>

![ESP32 Classic Wiring](assets/wiring_esp32.png)

</details>

---

## 安裝與燒錄 / Quick Start

### 步驟 1：從 Releases 下載檔案
前往 [**GitHub Releases (v2.1.1)**](https://github.com/ericlaiking/ESP32-I2S-Test-Tool/releases/latest) 一次下載全部三個檔案：
- `esp32_i2s_generator.ino` — ESP32 / ESP32-S3 通用韌體
- `ESP32_I2S_Tool_v2.1.1.exe` — Windows 免安裝 PC 控制工具
- `config.json` — 預設 Presets 設定檔（請與 `.exe` 放在同一資料夾）

### 步驟 2：燒錄韌體（Arduino IDE 2.x）
1. 安裝 [**Arduino IDE 2.x**](https://www.arduino.cc/en/software)，於 `File → Preferences → Additional boards manager URLs` 加入：
   ```text
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```
2. 在 **Boards Manager** 安裝 **`esp32 by Espressif Systems` 3.x 版本**（使用 ESP-IDF v5+ API，不支援 2.x）。
3. 用 Arduino IDE 開啟 `esp32_i2s_generator.ino`（若提示建立同名資料夾請點確認），並設定 **`Tools`**：
   - **ESP32-S3**：選 `ESP32S3 Dev Module`；插原生 **`USB`** 口時**務必設 `USB CDC On Boot: Enabled`**；若帶 PSRAM 建議開 `OPI PSRAM`。
   - **ESP32 Classic**：選 `ESP32 Dev Module`。
4. 選擇正確 `Port` 後點擊 **Upload**。

### 步驟 3：啟動 PC Tool
- **Windows 免安裝版（推薦）**：雙擊 `ESP32_I2S_Tool_v2.1.1.exe` 即可使用。
- **從原始碼執行（Windows 一鍵腳本）**：安裝 Python 3.9+ 後雙擊 [run_tool.bat](run_tool.bat)（自動建 venv 與安裝 `pyserial`）。
- **跨平台指令（Win / macOS / Linux）**：`pip install -r requirements.txt && python esp32_i2s_tool.py`（自行打包 EXE 可執行 [build_exe.bat](build_exe.bat)）。

---

## 進階參考與 FAQ / Reference & FAQ

<details>
<summary><b>點擊展開：各取樣率 BCLK 速查表（48 kHz 同源系列）</b></summary>

| Sample Rate | 16FS (2×8b) | 32FS (2×16b) | 48FS (2×24b) | 64FS (2×32b) | 80FS* (5×16b) | 96FS* (4×24b) | 128FS* (4×32b / 8×16b) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **8 kHz** | 128 kHz | 256 kHz | 384 kHz | 512 kHz | 640 kHz | 768 kHz | **1.024 MHz** |
| **16 kHz** | 256 kHz | 512 kHz | 768 kHz | 1.024 MHz | 1.28 MHz | 1.536 MHz | **2.048 MHz** |
| **24 kHz** | 384 kHz | 768 kHz | 1.152 MHz | 1.536 MHz | 1.92 MHz | 2.304 MHz | **3.072 MHz** |
| **32 kHz** | 512 kHz | 1.024 MHz | 1.536 MHz | 2.048 MHz | 2.56 MHz | 3.072 MHz | **4.096 MHz** |
| **48 kHz** | 768 kHz | 1.536 MHz | 2.304 MHz | 3.072 MHz | 3.84 MHz | 4.608 MHz | **6.144 MHz** |
| **96 kHz** | 1.536 MHz | 3.072 MHz | 4.608 MHz | 6.144 MHz | 7.68 MHz | 9.216 MHz | **12.288 MHz** |
| **192 kHz** | 3.072 MHz | 6.144 MHz | 9.216 MHz | 12.288 MHz | 15.36 MHz | 18.432 MHz | **24.576 MHz** |

> `*` `80FS ~ 128FS` 需硬體 TDM 支援（如 ESP32-S3）。Tool 亦支援 44.1 kHz 系列與自訂 SR。

</details>

<details>
<summary><b>點擊展開：Serial 文字指令協定（115200 bps）</b></summary>

- `V` / `STATUS` / `HELP`：查詢版本能力、完整狀態、指令說明
- `CLK 1|0` / `TX_TONE 1|0` / `RX_METER 1|0` / `LOOPBACK 1|0`：獨立開關控制
- `CFG key=val ...`：更新格式/時脈/波形/腳位（例：`CFG FMT=PCM_A SR=8000 SLOTS=4 SLOT_BITS=32 DATA_BITS=16`）
- `REC_START [ms] [ch]` / `WAV_DUMP` / `REC_ABORT`：錄音、Base64 下載與中止
- `PARROT [ms] [ch]` / `PARROT_REPLAY` / `RESET_PINS`：鸚鵡模式與還原預設腳位

</details>

- **Arduino 上傳失敗 `Could not open COMx`**：先在 PC Tool 點 `Disconnect` 釋放埠，並確認 Arduino IDE 的 `Tools → Port`。
- **ESP32-S3 停在 `Handshaking...`**：插原生 USB-C 口時需開 `USB CDC On Boot: Enabled`；或改插標示 `UART` 的接口。
- **PCM-A / TDM 沒聲音或聲道錯位**：確認 DUT 為 `4×32b` 或 `8×16b`，試切 `WS Inv` / `BCLK Inv`，或開 `RX Live Meter` 檢視 `Active Slots`。
- **WAV 下載速度**：UART (115200) 下載 128 KB 約 15 秒；ESP32-S3 改插原生 USB-C (CDC) 可於 1 秒內完成。

---

## License
[MIT License](LICENSE)
