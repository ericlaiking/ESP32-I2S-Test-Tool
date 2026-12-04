# ESP32 Full-Duplex I2S / PCM / TDM Signal & Mic Test Tool

基於 **ESP32 / ESP32-S3**（ESP-IDF v5+ 原生 I2S 驅動）的全雙工音訊介面測試工具與 PC GUI，專為 **Audio Codec / DSP / Bluetooth SoC (I2S/PCM Slave)** 的**下行放音（Playback）**與**上行麥克風（Mic Uplink）**驗證設計。

---

## ✨ 核心特色 (Features)

- **獨立開關架構**：右上角 **`⚡ I2S CLK`** 僅控制 BCLK / WS (+ MCLK) 時脈輸出（未開 TX 時 DOUT 預設輸出純靜音 `0x0000`）；**TX 測試音、RX 量測、WAV 錄音、Parrot、Loopback** 皆可獨立開關。
- **8 種格式 + 即時時序圖**：支援 `STD I2S`、`PCM-A`、`PCM-B`、`LJ`、`RJ`、`MSB-First`、`PCM-A/B Long Sync`，切換即顯示 Logic Analyzer 預覽與硬體實測 `BCLK / MCLK / ppm`。
- **下行測試 (TX)**：Sine / Square / Triangle / Sawtooth / Fixed Hex / Zero，支援單雙聲道、雙頻（L ≠ R）、TDM All Slots 與 `-60 ~ 0 dBFS` 電平調整。
- **無回音上行測試 (RX / Mic)**：即時 VU Meter + FFT 主頻 + TDM Active Slots、靜音 TX 錄製 `.wav` 並於 PC 播放/看 1024-pt 頻譜、Parrot 鸚鵡模式（錄音→播回 DUT 喇叭）、Live Loopback（耳機監聽）。
- **免重燒錄改腳位**：內建開發板接線圖，可直接在介面即時修改並套用 GPIO。

---

## 🎛️ PC GUI 圖文操作指南

### 1. 主控台 (`Control Workbench`) — 時脈、TX 下行與 RX 即時測試
![Control Workbench GUI](docs/gui_workbench.png)

| 編號 | 區域 | 操作說明 |
| :---: | :--- | :--- |
| **①** | **連線與晶片狀態** | 選擇 ESP32 的 **COM Port** 並點 **`Connect`**；連線後自動偵測晶片型號與支援上限（如 `ESP32-S3 \| TDM 16~128FS`）。 |
| **②** | **`⚡ I2S CLK` 時脈總開關** | **僅控制 BCLK / WS (+ MCLK) 輸出**；未開 TX 功能時 DOUT 輸出純靜音，避免接上喇叭突發爆音。 |
| **③** | **Bus Clock & Format** | 可先從上方 **`Preset`** 快速載入常用組合，或自由調整 `Format`、`Sample Rate`、`BCLK (at SR)`（自動隱藏超過硬體上限的選項）、`Slot/Data Bits`、`Inv` 與 `MCLK`。下方即時回報硬體 `Actual BCLK / ppm`。 |
| **④** | **Timing Diagram Preview** | 隨參數即時繪製 Logic Analyzer 波形（BCLK / WS / Data 延遲與對齊），方便直接比對示波器。 |
| **⑤** | **TX Tone Generator** | 獨立開關下行測試音（選波形、聲道、L/R 頻率與 dBFS 音量），修改立即生效。 |
| **⑥** | **RX Uplink Live Meter** | 獨立開關上行即時量測；可指定監聽的 TDM **`Monitor Slots L / R`**，即時顯示 VU、`RMS/Peak/DC`、主頻、`Raw Hex` 與 **`Active Slots`**。 |
| **⑦** | **Parrot Mode (鸚鵡模式)** | 點 **`▶ Run Parrot`** → 靜音錄下 DUT Mic 聲音（零回音）→ 錄完立刻從 DOUT 播回 DUT 喇叭；點 **`↻ Replay`** 可重播。 |
| **⑧** | **Live Loopback (即時直通)** | 將上行 DIN 直接轉發到下行 DOUT（可調 Gain 與路由）。⚠️ **僅限耳機使用**，外放喇叭會造成聲學嘯叫。 |

---

### 2. 無回音錄音與頻譜 (`WAV Recorder & FFT`) — 上行 Mic 深度分析
![WAV Recorder & FFT GUI](docs/gui_wav_fft.png)

| 編號 | 區域 | 操作說明 |
| :---: | :--- | :--- |
| **①** | **錄音參數** | 設定錄音長度 `Duration (ms)` 與 `Mono / Stereo`（右側會顯示目前取樣率下的最長可錄時間）。 |
| **②** | **`● Record & Fetch WAV`** | 確認右上角 `⚡ I2S CLK` 已開啟後點擊；**錄音期間強制靜音 TX（100% 零回音）**，錄畢自動下載至 PC。 |
| **③** | **PC 播放與匯出** | 點 **`▶ Play on PC`** 直接用電腦喇叭試聽，點 **`💾 Save WAV As...`** 存成標準 `.wav`（底部狀態列會顯示存檔路徑）。 |
| **④** | **波形與 1024-pt FFT 頻譜** | 自動繪製時域波形與 Hann 窗 FFT 頻譜，並標註最高峰值頻率與電平（dBFS），一眼判別底噪、失真或雜訊。 |

---

### 3. 接線圖與動態改腳位 (`Wiring & GPIO Pins`) — 免重燒錄換腳位
![Wiring & GPIO Pins GUI](docs/gui_wiring.png)

- **① GPIO 即時指派**：直接輸入欲使用的 `BCLK / WS / DOUT / DIN / MCLK` GPIO 編號（設 `-1` 可關閉），按 **`Apply Pins`** 立即生效；按 **`Reset Board Defaults`** 恢復晶片預設值。
- **② 內建接線圖**：可切換檢視 **ESP32-S3** 與 **ESP32 Classic** 全雙工接線示意圖。
- **分頁 4 (`Serial Console`)**：檢視完整指令紀錄與手動輸入除錯指令（如 `STATUS`、`HELP`）。

### 💡 三個常用實測流程
- **10 秒自我驗證（免接外部 Codec）**：用杜邦線短接 ESP32-S3 **`GPIO 7 (DOUT) ↔ GPIO 17 (DIN)`**（ESP32 為 `27 ↔ 34`）→ 開 **`⚡ I2S CLK`** + **`TX Tone (1kHz, -6dBFS)`** + **`RX Live Meter`** → 立即看到 `RMS ≈ -9.0 dB`、`Freq ≈ 1000.0 Hz`。
- **測 DUT 下行放音**：接妥 BCLK/WS/DOUT/GND → 設 Format/SR/BCLK → 開 **`⚡ I2S CLK`** → 開 **`TX Tone`**。
- **測 DUT 上行 Mic（無回音）**：開 **`⚡ I2S CLK`**（關閉 TX Tone）→ 先看 **`RX Live Meter`** 確認 `Active Slots` 與電平，再切到 **`WAV Recorder & FFT`** 錄音並在電腦試聽與看頻譜。

---

## 🔧 支援開發板型號與硬體須知

同一份 [esp32_i2s_generator.ino](esp32_i2s_generator/esp32_i2s_generator.ino) 適用以下型號，連線後 Tool 會自動鎖定該晶片上限：

| 型號 | 推薦度 | 模式與硬體上限 | 8 kHz / 48 kHz 最高 BCLK | 預設腳位 (`BCLK / WS / DOUT / DIN`) | 備註 |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **ESP32-S3** *(DevKitC-1 / N16R8)* | ⭐⭐⭐ **首推** | **STD + TDM (128FS)** | 1.024 MHz / 6.144 MHz | `5 / 6 / 7 / 17` | 支援 PSRAM 長錄音；原生 USB-C 下載 WAV < 1s |
| **ESP32 (Classic)** *(WROOM-32)* | ⭐⭐ 相容 | **STD (64FS)** | 512 kHz / 3.072 MHz | `21 / 22 / 27 / 34` | 支援 APLL 低誤差時脈；內建 SRAM |
| **ESP32-C3 / C6** | ⭐ 相容 | **STD + TDM (128FS)** | 1.024 MHz / 6.144 MHz | 可於 GUI 動態調整 | 內建 SRAM |

> ⚠️ **硬體注意**：ESP32 GPIO 皆為 **3.3V**（若 DUT 為 1.8V 請加電平轉換），且與 DUT **務必共地 (`GND`)**。ESP32-S3 原生 I2S 暫存器（6-bit `tx_half_sample_bits`）單 Frame 上限固定為 **128FS**。

<details>
<summary><b>點擊展開：ESP32 Classic 完整接線圖</b></summary>

![ESP32 Classic Wiring](assets/wiring_esp32.png)

</details>

---

## ⚡ 環境準備與安裝

### 1. 燒錄韌體（Arduino IDE）
1. 安裝 [**Arduino IDE 2.x**](https://www.arduino.cc/en/software)，於 `File → Preferences → Additional boards manager URLs` 加入：
   ```text
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```
2. 在 **Boards Manager** 安裝 **`esp32 by Espressif Systems` 3.x 版本**（使用 ESP-IDF v5+ API，不支援 2.x）。
3. 開啟 [esp32_i2s_generator.ino](esp32_i2s_generator/esp32_i2s_generator.ino)，設定 **`Tools`**：
   - **ESP32-S3**：選 `ESP32S3 Dev Module`；插原生 **`USB`** 口時**務必設 `USB CDC On Boot: Enabled`**；若帶 PSRAM 建議開 `OPI PSRAM`。
   - **ESP32 Classic**：選 `ESP32 Dev Module`。
4. 選擇正確 `Port` 點擊 **Upload**。

### 2. 啟動 PC Tool（三選一）
- **Windows 免安裝版**：至 **GitHub Releases** 下載 `ESP32_I2S_Tool_v2.1.1.exe` 與 `config.json`（同資料夾），雙擊執行。
- **Windows 一鍵腳本**：安裝 Python 3.9+ 後雙擊 [run_tool.bat](run_tool.bat)（自動建 venv 與安裝 `pyserial`）。
- **指令執行（Win / macOS / Linux）**：`pip install -r requirements.txt && python esp32_i2s_tool.py`（自行打包 EXE 可執行 [build_exe.bat](build_exe.bat)）。

---

## 📚 進階參考與 FAQ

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

## 📄 License
[MIT License](LICENSE)
