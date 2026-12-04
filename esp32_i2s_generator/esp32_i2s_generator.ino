// ============================================================================
// ESP32 / ESP32-S3 Full-Duplex I2S / PCM / TDM Signal & Mic Test Tool (v2.1.2)
// Uses modern ESP-IDF v5+ native I2S driver (driver/i2s_std.h & i2s_tdm.h)
//
// Independent Switch Architecture:
//   - I2S CLK  (CLK 1/0)      : Master bus clock switch ONLY (BCLK/WS/MCLK).
//                               When ON with no TX feature enabled -> DOUT = 0.
//   - TX Tone  (TX_TONE 1/0)  : Independent TX waveform generator switch.
//   - RX Meter (RX_METER 1/0) : Independent RX live VU / FFT / Hex / Slot monitor.
//   - Loopback (LOOPBACK 1/0) : Independent RX -> Gain -> TX switch (headphone).
//   - WAV Rec  (REC_START)    : One-shot RX capture (forces TX silent while rec).
//   - Parrot   (PARROT)       : One-shot Rec (TX silent) -> Replay to DUT TX.
// ============================================================================

#include <Arduino.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

#include "soc/soc_caps.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "driver/i2s_std.h"
#if SOC_I2S_SUPPORTS_TDM
#include "driver/i2s_tdm.h"
#endif

#define FW_VERSION "v2.1.2"

// Hardware maximum BCLK/SR ratio (total_slots * slot_bit_width):
// - ESP32-S3/C3/C6 TDM: tx_half_sample_bits is 6-bit (max 64) -> max 128 BCLKs/frame (128FS)
// - ESP32 Classic STD : 2 slots * max 32-bit -> max 64 BCLKs/frame (64FS)
#if SOC_I2S_SUPPORTS_TDM
  #define MAX_BCLK_RATIO 128
#else
  #define MAX_BCLK_RATIO 64
#endif

// ==================== Chip-Specific Defaults ====================
#if CONFIG_IDF_TARGET_ESP32S3
  #define CHIP_NAME        "ESP32-S3"
  #define DEFAULT_PIN_BCLK 5
  #define DEFAULT_PIN_WS   6
  #define DEFAULT_PIN_DOUT 7
  #define DEFAULT_PIN_DIN  17
  #define DEFAULT_PIN_MCLK -1
#elif CONFIG_IDF_TARGET_ESP32
  #define CHIP_NAME        "ESP32"
  #define DEFAULT_PIN_BCLK 21
  #define DEFAULT_PIN_WS   22
  #define DEFAULT_PIN_DOUT 27
  #define DEFAULT_PIN_DIN  34
  #define DEFAULT_PIN_MCLK -1
#elif CONFIG_IDF_TARGET_ESP32C3
  #define CHIP_NAME        "ESP32-C3"
  #define DEFAULT_PIN_BCLK 4
  #define DEFAULT_PIN_WS   5
  #define DEFAULT_PIN_DOUT 6
  #define DEFAULT_PIN_DIN  7
  #define DEFAULT_PIN_MCLK -1
#elif CONFIG_IDF_TARGET_ESP32C6
  #define CHIP_NAME        "ESP32-C6"
  #define DEFAULT_PIN_BCLK 4
  #define DEFAULT_PIN_WS   5
  #define DEFAULT_PIN_DOUT 6
  #define DEFAULT_PIN_DIN  7
  #define DEFAULT_PIN_MCLK -1
#else
  #define CHIP_NAME        "ESP32-GEN"
  #define DEFAULT_PIN_BCLK 21
  #define DEFAULT_PIN_WS   22
  #define DEFAULT_PIN_DOUT 27
  #define DEFAULT_PIN_DIN  34
  #define DEFAULT_PIN_MCLK -1
#endif

#ifndef SOC_I2S_SUPPORTS_TDM
  #define SOC_I2S_SUPPORTS_TDM 0
#endif
#ifndef SOC_I2S_SUPPORTS_APLL
  #define SOC_I2S_SUPPORTS_APLL 0
#endif
#ifndef SOC_I2S_SUPPORTS_XTAL
  #define SOC_I2S_SUPPORTS_XTAL 0
#endif

#ifndef M_PI
  #define M_PI 3.14159265358979323846
#endif

// ==================== Enums ====================
enum AudioFormat {
    FMT_I2S = 0,
    FMT_LJ,
    FMT_MSB,
    FMT_RJ,
    FMT_PCM_A,
    FMT_PCM_B,
    FMT_PCM_LA,
    FMT_PCM_LB
};

enum WaveType {
    WAVE_SINE = 0,
    WAVE_SQUARE,
    WAVE_TRIANGLE,
    WAVE_SAW,
    WAVE_PATTERN,
    WAVE_ZERO
};

enum ChannelMode {
    CH_STEREO = 0,
    CH_LEFT,
    CH_RIGHT,
    CH_DUAL,
    CH_ALL_SLOTS
};

enum ClockSrcPref {
    CLK_AUTO = 0,
    CLK_PLL,
    CLK_APLL,
    CLK_XTAL
};

enum LoopChMode {
    LOOP_STEREO = 0,
    LOOP_LEFT,
    LOOP_RIGHT
};

enum RecState {
    REC_IDLE = 0,
    REC_WAV,
    REC_PARROT_CAPTURE,
    REC_PARROT_PLAY
};

// ==================== Runtime Configuration ====================
struct I2SGenConfig {
    // Bus & Clock Settings
    AudioFormat  fmt;
    uint32_t     sample_rate;
    uint8_t      slots;          // 2 (STD) or 2..16 (TDM)
    uint8_t      slot_bits;      // 8, 16, 24, 32
    uint8_t      data_bits;      // 8, 16, 24, 32 (<= slot_bits)
    bool         mclk_en;
    uint16_t     mclk_mult;      // 0 = AUTO, or 128..1152
    ClockSrcPref clk_src;
    bool         bclk_inv;
    bool         ws_inv;

    // Independent Function Switches
    bool         tx_tone_en;     // Default OFF -> CLK ON outputs silent clocks!
    bool         rx_meter_en;    // Independent RX live analyzer switch
    bool         loopback_en;    // Independent RX->TX loopback switch (mutually exclusive with tx_tone)

    // TX Tone Parameters
    WaveType     wave;
    float        freq_l;
    float        freq_r;
    float        amp_db;
    ChannelMode  ch_mode;
    uint32_t     pattern;

    // RX / Loopback / Parrot Parameters
    uint8_t      rx_slot_l;
    uint8_t      rx_slot_r;
    float        loop_gain_db;
    LoopChMode   loop_ch;
    float        parrot_gain_db;

    // GPIO Pins
    int          pin_bclk;
    int          pin_ws;
    int          pin_dout;
    int          pin_din;        // -1 = RX disabled
    int          pin_mclk;
};

static I2SGenConfig g_cfg = {
    .fmt            = FMT_I2S,
    .sample_rate    = 48000,
    .slots          = 2,
    .slot_bits      = 32,
    .data_bits      = 16,
    .mclk_en        = false,
    .mclk_mult      = 0,
    .clk_src        = CLK_AUTO,
    .bclk_inv       = false,
    .ws_inv         = false,
    .tx_tone_en     = false,     // Independent switch: default OFF
    .rx_meter_en    = false,     // Independent switch: default OFF
    .loopback_en    = false,     // Independent switch: default OFF
    .wave           = WAVE_SINE,
    .freq_l         = 1000.0f,
    .freq_r         = 2000.0f,
    .amp_db         = -6.0f,
    .ch_mode        = CH_STEREO,
    .pattern        = 0x55AA,
    .rx_slot_l      = 0,
    .rx_slot_r      = 1,
    .loop_gain_db   = -6.0f,
    .loop_ch        = LOOP_STEREO,
    .parrot_gain_db = 0.0f,
    .pin_bclk       = DEFAULT_PIN_BCLK,
    .pin_ws         = DEFAULT_PIN_WS,
    .pin_dout       = DEFAULT_PIN_DOUT,
    .pin_din        = DEFAULT_PIN_DIN,
    .pin_mclk       = DEFAULT_PIN_MCLK
};

// ==================== Driver & RTOS State ====================
static i2s_chan_handle_t g_tx_chan = NULL;
static i2s_chan_handle_t g_rx_chan = NULL;
static bool g_using_tdm = false;
static uint32_t g_frames_per_buf = 240;

static volatile bool g_clk_running = false;   // Master I2S CLK ON/OFF ONLY
static volatile bool g_pause_req = false;
static volatile bool g_task_paused = true;
static volatile bool g_rx_flush_req = false;
static volatile RecState g_rec_state = REC_IDLE;
static volatile bool g_wav_dumping = false;

static uint32_t g_act_bclk_hz = 0;
static uint32_t g_act_mclk_hz = 0;
static uint32_t g_act_sclk_hz = 0;
static uint16_t g_act_mclk_mult = 256;
static const char* g_act_clk_name = "PLL";

// High-speed 32-bit DDS phase accumulators + 1024-pt float Sine LUT (hardware FPU)
#define SINE_LUT_BITS 10
#define SINE_LUT_SIZE (1U << SINE_LUT_BITS)
static float    g_sine_lut[SINE_LUT_SIZE + 1];
static uint32_t g_phase_l = 0;
static uint32_t g_phase_r = 0;

static uint8_t g_tx_buf[8192];
static uint8_t g_rx_buf[8192];

static void init_sine_lut() {
    for (uint32_t i = 0; i <= SINE_LUT_SIZE; i++) {
        g_sine_lut[i] = sinf(2.0f * (float)M_PI * (float)i / (float)SINE_LUT_SIZE);
    }
    g_sine_lut[SINE_LUT_SIZE] = g_sine_lut[0];
}

// ==================== Recording / Parrot Buffer ====================
static int16_t* g_rec_buf = NULL;
static uint32_t g_rec_cap_bytes = 0;
static volatile uint32_t g_rec_target_frames = 0;
static volatile uint32_t g_rec_written_frames = 0;
static volatile uint32_t g_rec_play_idx = 0;
static uint32_t g_rec_sr = 48000;
static uint8_t  g_rec_ch = 2;

static volatile bool g_evt_rec_done = false;
static volatile bool g_evt_parrot_play = false;
static volatile bool g_evt_parrot_done = false;

// ==================== Live RX Analyzer & 256-pt FFT ====================
#define FFT_N 256

static float    g_acc_sq_l = 0.0f, g_acc_sq_r = 0.0f;
static float    g_acc_sum_l = 0.0f, g_acc_sum_r = 0.0f;
static float    g_acc_pk_l = 0.0f, g_acc_pk_r = 0.0f;
static uint32_t g_acc_count = 0;
static uint32_t g_acc_hex_l = 0, g_acc_hex_r = 0;
static uint16_t g_acc_slot_mask = 0;
static bool     g_acc_clipped = false;
static float    g_last_freq_l = 0.0f, g_last_freq_r = 0.0f;

static float    g_fft_cap_l[FFT_N];
static float    g_fft_cap_r[FFT_N];
static volatile uint16_t g_fft_fill_idx = 0;
static volatile bool g_fft_buf_ready = false;

static float    g_fft_re[FFT_N];
static float    g_fft_im[FFT_N];

// ==================== String Conversions ====================
const char* fmt_to_str(AudioFormat f) {
    switch (f) {
        case FMT_I2S:    return "I2S";
        case FMT_LJ:     return "LJ";
        case FMT_MSB:    return "MSB";
        case FMT_RJ:     return "RJ";
        case FMT_PCM_A:  return "PCM_A";
        case FMT_PCM_B:  return "PCM_B";
        case FMT_PCM_LA: return "PCM_LA";
        case FMT_PCM_LB: return "PCM_LB";
        default:         return "I2S";
    }
}

bool str_to_fmt(const String& s, AudioFormat& out) {
    String u = s; u.toUpperCase();
    if (u == "I2S" || u == "STD" || u == "PHILIPS") { out = FMT_I2S; return true; }
    if (u == "LJ" || u == "LEFT_JUSTIFIED")         { out = FMT_LJ; return true; }
    if (u == "MSB")                                 { out = FMT_MSB; return true; }
    if (u == "RJ" || u == "RIGHT_JUSTIFIED")        { out = FMT_RJ; return true; }
    if (u == "PCM_A" || u == "PCMA" || u == "DSP_A"){ out = FMT_PCM_A; return true; }
    if (u == "PCM_B" || u == "PCMB" || u == "DSP_B"){ out = FMT_PCM_B; return true; }
    if (u == "PCM_LA" || u == "PCM_LONG_A")         { out = FMT_PCM_LA; return true; }
    if (u == "PCM_LB" || u == "PCM_LONG_B")         { out = FMT_PCM_LB; return true; }
    return false;
}

const char* wave_to_str(WaveType w) {
    switch (w) {
        case WAVE_SINE:     return "SINE";
        case WAVE_SQUARE:   return "SQUARE";
        case WAVE_TRIANGLE: return "TRIANGLE";
        case WAVE_SAW:      return "SAW";
        case WAVE_PATTERN:  return "PATTERN";
        case WAVE_ZERO:     return "ZERO";
        default:            return "SINE";
    }
}

bool str_to_wave(const String& s, WaveType& out) {
    String u = s; u.toUpperCase();
    if (u == "SINE")     { out = WAVE_SINE; return true; }
    if (u == "SQUARE")   { out = WAVE_SQUARE; return true; }
    if (u == "TRIANGLE") { out = WAVE_TRIANGLE; return true; }
    if (u == "SAW")      { out = WAVE_SAW; return true; }
    if (u == "PATTERN")  { out = WAVE_PATTERN; return true; }
    if (u == "ZERO" || u == "SILENCE") { out = WAVE_ZERO; return true; }
    return false;
}

const char* ch_to_str(ChannelMode c) {
    switch (c) {
        case CH_STEREO:    return "STEREO";
        case CH_LEFT:      return "LEFT";
        case CH_RIGHT:     return "RIGHT";
        case CH_DUAL:      return "DUAL";
        case CH_ALL_SLOTS: return "ALL_SLOTS";
        default:           return "STEREO";
    }
}

bool str_to_ch(const String& s, ChannelMode& out) {
    String u = s; u.toUpperCase();
    if (u == "STEREO")    { out = CH_STEREO; return true; }
    if (u == "LEFT")      { out = CH_LEFT; return true; }
    if (u == "RIGHT")     { out = CH_RIGHT; return true; }
    if (u == "DUAL")      { out = CH_DUAL; return true; }
    if (u == "ALL_SLOTS") { out = CH_ALL_SLOTS; return true; }
    return false;
}

const char* clk_to_str(ClockSrcPref c) {
    switch (c) {
        case CLK_AUTO: return "AUTO";
        case CLK_PLL:  return "PLL";
        case CLK_APLL: return "APLL";
        case CLK_XTAL: return "XTAL";
        default:       return "AUTO";
    }
}

bool str_to_clk(const String& s, ClockSrcPref& out) {
    String u = s; u.toUpperCase();
    if (u == "AUTO") { out = CLK_AUTO; return true; }
    if (u == "PLL")  { out = CLK_PLL; return true; }
    if (u == "APLL") { out = CLK_APLL; return true; }
    if (u == "XTAL") { out = CLK_XTAL; return true; }
    return false;
}

const char* loop_ch_to_str(LoopChMode c) {
    switch (c) {
        case LOOP_STEREO: return "STEREO";
        case LOOP_LEFT:   return "LEFT";
        case LOOP_RIGHT:  return "RIGHT";
        default:          return "STEREO";
    }
}

bool str_to_loop_ch(const String& s, LoopChMode& out) {
    String u = s; u.toUpperCase();
    if (u == "STEREO") { out = LOOP_STEREO; return true; }
    if (u == "LEFT")   { out = LOOP_LEFT; return true; }
    if (u == "RIGHT")  { out = LOOP_RIGHT; return true; }
    return false;
}

const char* rec_state_to_str(RecState st) {
    switch (st) {
        case REC_IDLE:           return "IDLE";
        case REC_WAV:            return "REC_WAV";
        case REC_PARROT_CAPTURE: return "PARROT_REC";
        case REC_PARROT_PLAY:    return "PARROT_PLAY";
        default:                 return "IDLE";
    }
}

static i2s_data_bit_width_t bits_to_data_enum(uint8_t bits) {
    switch (bits) {
        case 8:  return I2S_DATA_BIT_WIDTH_8BIT;
        case 16: return I2S_DATA_BIT_WIDTH_16BIT;
        case 24: return I2S_DATA_BIT_WIDTH_24BIT;
        case 32: return I2S_DATA_BIT_WIDTH_32BIT;
        default: return I2S_DATA_BIT_WIDTH_32BIT;
    }
}

static i2s_slot_bit_width_t bits_to_slot_enum(uint8_t bits) {
    switch (bits) {
        case 8:  return I2S_SLOT_BIT_WIDTH_8BIT;
        case 16: return I2S_SLOT_BIT_WIDTH_16BIT;
        case 24: return I2S_SLOT_BIT_WIDTH_24BIT;
        case 32: return I2S_SLOT_BIT_WIDTH_32BIT;
        default: return I2S_SLOT_BIT_WIDTH_32BIT;
    }
}

// ==================== MCLK Multiple Selection ====================
static i2s_mclk_multiple_t select_mclk_multiple(uint32_t sr, uint32_t bclk_ratio, uint16_t user_mult) {
    static const i2s_mclk_multiple_t kMults[] = {
        I2S_MCLK_MULTIPLE_128, I2S_MCLK_MULTIPLE_192, I2S_MCLK_MULTIPLE_256,
        I2S_MCLK_MULTIPLE_384, I2S_MCLK_MULTIPLE_512, I2S_MCLK_MULTIPLE_576,
        I2S_MCLK_MULTIPLE_768, I2S_MCLK_MULTIPLE_1024, I2S_MCLK_MULTIPLE_1152
    };

    if (user_mult != 0) {
        for (size_t i = 0; i < sizeof(kMults) / sizeof(kMults[0]); i++) {
            if ((uint16_t)kMults[i] == user_mult) return kMults[i];
        }
    }

    // Pass 1 (Preferred): bclk_div >= 4 (e.g. 256FS for 64FS, 512FS for 128FS) with MCLK <= 52 MHz.
    // Higher MCLK/BCLK ratio minimizes BCLK/WS jitter and keeps ESP32 full-duplex RX oversampling stable.
    i2s_mclk_multiple_t best = I2S_MCLK_MULTIPLE_256;
    bool found = false;
    for (size_t i = 0; i < sizeof(kMults) / sizeof(kMults[0]); i++) {
        uint32_t m = (uint32_t)kMults[i];
        if (m < bclk_ratio * 4 || (m % bclk_ratio) != 0) continue;
        if ((m / bclk_ratio) > 60) continue;
        uint64_t mclk = (uint64_t)sr * m;
        if (mclk < 700000ULL || mclk > 52000000ULL) continue;
        best = kMults[i];
        found = true;
        if (m >= 256) break;
    }
    if (found) return best;

    // Pass 2: bclk_div >= 2 with MCLK <= 52 MHz (e.g. 192 kHz 128FS TDM -> 256FS)
    for (size_t i = 0; i < sizeof(kMults) / sizeof(kMults[0]); i++) {
        uint32_t m = (uint32_t)kMults[i];
        if (m < bclk_ratio * 2 || (m % bclk_ratio) != 0) continue;
        if ((m / bclk_ratio) > 60) continue;
        uint64_t mclk = (uint64_t)sr * m;
        if (mclk < 700000ULL || mclk > 52000000ULL) continue;
        return kMults[i];
    }

    // Pass 3: relaxed integer divider fallback
    for (size_t i = 0; i < sizeof(kMults) / sizeof(kMults[0]); i++) {
        uint32_t m = (uint32_t)kMults[i];
        if (m < bclk_ratio || (m % bclk_ratio) != 0 || (m / bclk_ratio) > 63) continue;
        if ((uint64_t)sr * m <= 64000000ULL) return kMults[i];
    }

    for (size_t i = 0; i < sizeof(kMults) / sizeof(kMults[0]); i++) {
        uint32_t m = (uint32_t)kMults[i];
        if (m >= bclk_ratio && (uint64_t)sr * m <= 52000000ULL) return kMults[i];
    }
    return (bclk_ratio % 3 == 0) ? I2S_MCLK_MULTIPLE_384 : I2S_MCLK_MULTIPLE_256;
}

// ==================== Task Control Helpers ====================
static void pause_audio_task() {
    g_pause_req = true;
    uint32_t t0 = millis();
    while (!g_task_paused && (millis() - t0) < 500) delay(2);
}

static void resume_audio_task() {
    g_pause_req = false;
}

static void reset_rx_accumulators() {
    g_acc_sq_l = 0.0f; g_acc_sq_r = 0.0f;
    g_acc_sum_l = 0.0f; g_acc_sum_r = 0.0f;
    g_acc_pk_l = 0.0f; g_acc_pk_r = 0.0f;
    g_acc_count = 0;
    g_acc_hex_l = 0; g_acc_hex_r = 0;
    g_acc_slot_mask = 0;
    g_acc_clipped = false;
    g_fft_fill_idx = 0;
    g_fft_buf_ready = false;
}

// ==================== I2S Channel Teardown & Init ====================
static void i2s_teardown() {
    if (g_rx_chan != NULL) {
        i2s_chan_info_t info;
        if (i2s_channel_get_info(g_rx_chan, &info) == ESP_OK && info.is_enabled) {
            i2s_channel_disable(g_rx_chan);
        }
        i2s_del_channel(g_rx_chan);
        g_rx_chan = NULL;
    }
    if (g_tx_chan != NULL) {
        i2s_chan_info_t info;
        if (i2s_channel_get_info(g_tx_chan, &info) == ESP_OK && info.is_enabled) {
            i2s_channel_disable(g_tx_chan);
        }
        i2s_del_channel(g_tx_chan);
        g_tx_chan = NULL;
    }
    g_act_bclk_hz = 0;
    g_act_mclk_hz = 0;
    g_act_sclk_hz = 0;
}

static esp_err_t i2s_try_init_with_clk(const I2SGenConfig& cfg, i2s_clock_src_t clk_src, i2s_mclk_multiple_t mclk_mult) {
    i2s_teardown();

    uint32_t bytes_per_frame = (uint32_t)cfg.slots * (cfg.slot_bits / 8);
    // Keep each DMA descriptor <= 4080 bytes (hardware 12-bit DMA limit is 4092 bytes)
    // and scale frames upward for >= 88.2 kHz to reduce interrupt & context-switch overhead.
    uint32_t target_frames = (cfg.sample_rate >= 176400) ? 510 : ((cfg.sample_rate >= 88200) ? 480 : 240);
    uint32_t max_desc_frames = 4080 / bytes_per_frame;
    uint32_t max_buf_frames  = (uint32_t)sizeof(g_tx_buf) / bytes_per_frame;
    uint32_t frames = target_frames;
    if (frames > max_desc_frames) frames = max_desc_frames;
    if (frames > max_buf_frames)  frames = max_buf_frames;
    frames = (frames / 3) * 3;
    if (frames < 24) frames = 24;
    while (frames * bytes_per_frame > sizeof(g_tx_buf) && frames > 6) frames -= 3;
    g_frames_per_buf = frames;

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = 8;
    chan_cfg.dma_frame_num = g_frames_per_buf;
    chan_cfg.auto_clear = true;

    bool enable_rx = (cfg.pin_din >= 0);
    esp_err_t err = i2s_new_channel(&chan_cfg, &g_tx_chan, enable_rx ? &g_rx_chan : NULL);
    if (err != ESP_OK) return err;

    i2s_data_bit_width_t hw_data_bits = bits_to_data_enum(cfg.slot_bits);
    i2s_slot_bit_width_t hw_slot_bits = bits_to_slot_enum(cfg.slot_bits);
    gpio_num_t mclk_gpio = (cfg.mclk_en && cfg.pin_mclk >= 0) ? (gpio_num_t)cfg.pin_mclk : I2S_GPIO_UNUSED;
    gpio_num_t din_gpio  = enable_rx ? (gpio_num_t)cfg.pin_din : I2S_GPIO_UNUSED;

    if (cfg.slots <= 2) {
        g_using_tdm = false;
        i2s_std_config_t std_cfg;
        memset(&std_cfg, 0, sizeof(std_cfg));

        i2s_std_clk_config_t clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(cfg.sample_rate);
        clk_cfg.clk_src = clk_src;
        clk_cfg.mclk_multiple = mclk_mult;
        std_cfg.clk_cfg = clk_cfg;

        i2s_std_slot_config_t slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(hw_data_bits, I2S_SLOT_MODE_STEREO);
        slot_cfg.slot_bit_width = hw_slot_bits;
        slot_cfg.slot_mask = I2S_STD_SLOT_BOTH;

        switch (cfg.fmt) {
            case FMT_I2S:    slot_cfg.ws_width = cfg.slot_bits; slot_cfg.ws_pol = false; slot_cfg.bit_shift = true;  break;
            case FMT_LJ:
            case FMT_RJ:     slot_cfg.ws_width = cfg.slot_bits; slot_cfg.ws_pol = true;  slot_cfg.bit_shift = false; break;
            case FMT_MSB:    slot_cfg.ws_width = cfg.slot_bits; slot_cfg.ws_pol = false; slot_cfg.bit_shift = false; break;
            case FMT_PCM_A:  slot_cfg.ws_width = 1;             slot_cfg.ws_pol = true;  slot_cfg.bit_shift = true;  break;
            case FMT_PCM_B:  slot_cfg.ws_width = 1;             slot_cfg.ws_pol = true;  slot_cfg.bit_shift = false; break;
            case FMT_PCM_LA: slot_cfg.ws_width = cfg.slot_bits; slot_cfg.ws_pol = true;  slot_cfg.bit_shift = true;  break;
            case FMT_PCM_LB: slot_cfg.ws_width = cfg.slot_bits; slot_cfg.ws_pol = true;  slot_cfg.bit_shift = false; break;
        }
        std_cfg.slot_cfg = slot_cfg;
        std_cfg.gpio_cfg.mclk = mclk_gpio;
        std_cfg.gpio_cfg.bclk = (gpio_num_t)cfg.pin_bclk;
        std_cfg.gpio_cfg.ws   = (gpio_num_t)cfg.pin_ws;
        std_cfg.gpio_cfg.dout = (gpio_num_t)cfg.pin_dout;
        std_cfg.gpio_cfg.din  = din_gpio;
        std_cfg.gpio_cfg.invert_flags.mclk_inv = 0;
        std_cfg.gpio_cfg.invert_flags.bclk_inv = cfg.bclk_inv ? 1 : 0;
        std_cfg.gpio_cfg.invert_flags.ws_inv   = cfg.ws_inv ? 1 : 0;

        err = i2s_channel_init_std_mode(g_tx_chan, &std_cfg);
        if (err == ESP_OK && g_rx_chan != NULL) err = i2s_channel_init_std_mode(g_rx_chan, &std_cfg);
    } else {
#if SOC_I2S_SUPPORTS_TDM
        g_using_tdm = true;
        i2s_tdm_config_t tdm_cfg;
        memset(&tdm_cfg, 0, sizeof(tdm_cfg));

        i2s_tdm_clk_config_t clk_cfg = I2S_TDM_CLK_DEFAULT_CONFIG(cfg.sample_rate);
        clk_cfg.clk_src = clk_src;
        clk_cfg.mclk_multiple = mclk_mult;
        tdm_cfg.clk_cfg = clk_cfg;

        uint32_t mask_val = (cfg.slots >= 16) ? 0xFFFFU : ((1U << cfg.slots) - 1U);
        i2s_tdm_slot_mask_t slot_mask = (i2s_tdm_slot_mask_t)mask_val;
        i2s_tdm_slot_config_t slot_cfg = I2S_TDM_PHILIPS_SLOT_DEFAULT_CONFIG(hw_data_bits, I2S_SLOT_MODE_STEREO, slot_mask);
        slot_cfg.slot_bit_width = hw_slot_bits;
        slot_cfg.total_slot = cfg.slots;
        slot_cfg.skip_mask = false;
        slot_cfg.left_align = true;

        switch (cfg.fmt) {
            case FMT_I2S:    slot_cfg.ws_width = I2S_TDM_AUTO_WS_WIDTH; slot_cfg.ws_pol = false; slot_cfg.bit_shift = true;  break;
            case FMT_LJ:
            case FMT_RJ:     slot_cfg.ws_width = I2S_TDM_AUTO_WS_WIDTH; slot_cfg.ws_pol = true;  slot_cfg.bit_shift = false; break;
            case FMT_MSB:    slot_cfg.ws_width = I2S_TDM_AUTO_WS_WIDTH; slot_cfg.ws_pol = false; slot_cfg.bit_shift = false; break;
            case FMT_PCM_A:  slot_cfg.ws_width = 1;                     slot_cfg.ws_pol = true;  slot_cfg.bit_shift = true;  break;
            case FMT_PCM_B:  slot_cfg.ws_width = 1;                     slot_cfg.ws_pol = true;  slot_cfg.bit_shift = false; break;
            case FMT_PCM_LA: slot_cfg.ws_width = cfg.slot_bits;         slot_cfg.ws_pol = true;  slot_cfg.bit_shift = true;  break;
            case FMT_PCM_LB: slot_cfg.ws_width = cfg.slot_bits;         slot_cfg.ws_pol = true;  slot_cfg.bit_shift = false; break;
        }
        tdm_cfg.slot_cfg = slot_cfg;
        tdm_cfg.gpio_cfg.mclk = mclk_gpio;
        tdm_cfg.gpio_cfg.bclk = (gpio_num_t)cfg.pin_bclk;
        tdm_cfg.gpio_cfg.ws   = (gpio_num_t)cfg.pin_ws;
        tdm_cfg.gpio_cfg.dout = (gpio_num_t)cfg.pin_dout;
        tdm_cfg.gpio_cfg.din  = din_gpio;
        tdm_cfg.gpio_cfg.invert_flags.mclk_inv = 0;
        tdm_cfg.gpio_cfg.invert_flags.bclk_inv = cfg.bclk_inv ? 1 : 0;
        tdm_cfg.gpio_cfg.invert_flags.ws_inv   = cfg.ws_inv ? 1 : 0;

        err = i2s_channel_init_tdm_mode(g_tx_chan, &tdm_cfg);
        if (err == ESP_OK && g_rx_chan != NULL) err = i2s_channel_init_tdm_mode(g_rx_chan, &tdm_cfg);
#else
        err = ESP_ERR_NOT_SUPPORTED;
#endif
    }

    if (err != ESP_OK) {
        i2s_teardown();
        return err;
    }

    i2s_chan_info_t info;
    if (i2s_channel_get_info(g_tx_chan, &info) == ESP_OK) {
        g_act_bclk_hz = info.bclk_hz;
        g_act_mclk_hz = info.mclk_hz;
        g_act_sclk_hz = info.sclk_hz;
    }
    g_act_mclk_mult = (uint16_t)mclk_mult;
    return ESP_OK;
}

static esp_err_t i2s_enable_channels_locked() {
    if (g_tx_chan == NULL) return ESP_ERR_INVALID_STATE;
    size_t chunk_bytes = g_frames_per_buf * (size_t)g_cfg.slots * (g_cfg.slot_bits / 8);
    if (chunk_bytes > sizeof(g_tx_buf)) chunk_bytes = sizeof(g_tx_buf);
    memset(g_tx_buf, 0, chunk_bytes);
    size_t loaded = 0;
    i2s_channel_preload_data(g_tx_chan, g_tx_buf, chunk_bytes, &loaded);
    i2s_channel_preload_data(g_tx_chan, g_tx_buf, chunk_bytes, &loaded);
    i2s_channel_preload_data(g_tx_chan, g_tx_buf, chunk_bytes, &loaded);

    esp_err_t err = i2s_channel_enable(g_tx_chan);
    if (err != ESP_OK) return err;
    if (g_rx_chan != NULL) {
        err = i2s_channel_enable(g_rx_chan);
        if (err != ESP_OK) {
            i2s_channel_disable(g_tx_chan);
            return err;
        }
    }
    return ESP_OK;
}

static esp_err_t i2s_apply_hardware_config(const I2SGenConfig& cfg, bool restart_if_running) {
    pause_audio_task();
    g_rec_state = REC_IDLE;
    reset_rx_accumulators();

    uint32_t bclk_ratio = (uint32_t)cfg.slots * (uint32_t)cfg.slot_bits;
    i2s_mclk_multiple_t mclk_mult = select_mclk_multiple(cfg.sample_rate, bclk_ratio, cfg.mclk_mult);
    esp_err_t err = ESP_FAIL;

    if (cfg.clk_src == CLK_APLL) {
#if SOC_I2S_SUPPORTS_APLL
        err = i2s_try_init_with_clk(cfg, I2S_CLK_SRC_APLL, mclk_mult);
        if (err == ESP_OK) g_act_clk_name = "APLL";
#else
        err = ESP_ERR_NOT_SUPPORTED;
#endif
    } else if (cfg.clk_src == CLK_XTAL) {
#if SOC_I2S_SUPPORTS_XTAL
        err = i2s_try_init_with_clk(cfg, I2S_CLK_SRC_XTAL, mclk_mult);
        if (err == ESP_OK) g_act_clk_name = "XTAL";
#else
        err = ESP_ERR_NOT_SUPPORTED;
#endif
    } else if (cfg.clk_src == CLK_PLL) {
        err = i2s_try_init_with_clk(cfg, I2S_CLK_SRC_DEFAULT, mclk_mult);
        if (err == ESP_OK) g_act_clk_name = "PLL";
    } else {
#if SOC_I2S_SUPPORTS_APLL
        if ((uint64_t)cfg.sample_rate * (uint32_t)mclk_mult >= 4000000ULL) {
            err = i2s_try_init_with_clk(cfg, I2S_CLK_SRC_APLL, mclk_mult);
            if (err == ESP_OK) g_act_clk_name = "APLL";
        }
#endif
        if (err != ESP_OK) {
            err = i2s_try_init_with_clk(cfg, I2S_CLK_SRC_DEFAULT, mclk_mult);
            if (err == ESP_OK) g_act_clk_name = "PLL";
        }
#if SOC_I2S_SUPPORTS_XTAL
        if (err != ESP_OK) {
            err = i2s_try_init_with_clk(cfg, I2S_CLK_SRC_XTAL, mclk_mult);
            if (err == ESP_OK) g_act_clk_name = "XTAL";
        }
#endif
    }

    if (err == ESP_OK && restart_if_running && g_clk_running && g_tx_chan != NULL) {
        err = i2s_enable_channels_locked();
        if (err != ESP_OK) g_clk_running = false;
    }

    resume_audio_task();
    return err;
}

static esp_err_t i2s_set_clk_running(bool en) {
    if (en) {
        if (g_tx_chan == NULL) {
            esp_err_t err = i2s_apply_hardware_config(g_cfg, false);
            if (err != ESP_OK) return err;
        }
        if (!g_clk_running) {
            pause_audio_task();
            g_phase_l = 0;
            g_phase_r = 0;
            g_rx_flush_req = true;
            reset_rx_accumulators();
            esp_err_t err = i2s_enable_channels_locked();
            if (err == ESP_OK) g_clk_running = true;
            resume_audio_task();
            return err;
        }
    } else {
        if (g_clk_running) {
            pause_audio_task();
            g_clk_running = false;
            g_rec_state = REC_IDLE;
            if (g_rx_chan != NULL) i2s_channel_disable(g_rx_chan);
            if (g_tx_chan != NULL) i2s_channel_disable(g_tx_chan);
            resume_audio_task();
        }
    }
    return ESP_OK;
}

// ==================== Fast Single-Precision DDS & Packing ====================
static inline float eval_wave_fast(WaveType wave, uint32_t phase) {
    switch (wave) {
        case WAVE_SINE: {
            const uint32_t shift = 32U - SINE_LUT_BITS;
            const uint32_t idx   = phase >> shift;
            const float    frac  = (float)(phase & ((1UL << shift) - 1UL)) * (1.0f / (float)(1UL << shift));
            const float    a     = g_sine_lut[idx];
            return a + frac * (g_sine_lut[idx + 1] - a);
        }
        case WAVE_SQUARE:
            return (phase < 0x80000000UL) ? 1.0f : -1.0f;
        case WAVE_TRIANGLE: {
            const float p = (float)phase * (1.0f / 4294967296.0f);
            return (p < 0.25f) ? (4.0f * p) : ((p < 0.75f) ? (2.0f - 4.0f * p) : (4.0f * p - 4.0f));
        }
        case WAVE_SAW:
            return (float)phase * (2.0f / 4294967296.0f) - 1.0f;
        default:
            return 0.0f;
    }
}

static inline float data_bits_max_float(uint8_t data_bits) {
    switch (data_bits) {
        case 8:  return 127.0f;
        case 16: return 32767.0f;
        case 24: return 8388607.0f;
        default: return 2147483520.0f; // Largest float strictly < 2^31
    }
}

static inline uint32_t quantize_to_slot(float scaled, uint8_t data_bits, uint8_t shift, float max_int) {
    if (scaled > max_int) scaled = max_int;
    else if (scaled < -max_int) scaled = -max_int;
    int32_t q = (int32_t)(scaled >= 0.0f ? (scaled + 0.5f) : (scaled - 0.5f));
    uint32_t raw_u;
    switch (data_bits) {
        case 8:  raw_u = (uint8_t)(int8_t)q; break;
        case 16: raw_u = (uint16_t)(int16_t)q; break;
        case 24: raw_u = ((uint32_t)q) & 0x00FFFFFFUL; break;
        default: raw_u = (uint32_t)q; break;
    }
    return raw_u << shift;
}

static inline uint32_t encode_pattern_to_slot(uint32_t pat, uint8_t data_bits, uint8_t shift) {
    uint32_t mask = (data_bits >= 32) ? 0xFFFFFFFFUL : ((1UL << data_bits) - 1UL);
    return (pat & mask) << shift;
}

static inline void write_slot_bytes(uint8_t* dst, uint32_t slot_word, uint8_t slot_bits) {
    dst[0] = (uint8_t)(slot_word & 0xFF);
    if (slot_bits >= 16) dst[1] = (uint8_t)((slot_word >> 8) & 0xFF);
    if (slot_bits >= 24) dst[2] = (uint8_t)((slot_word >> 16) & 0xFF);
    if (slot_bits >= 32) dst[3] = (uint8_t)((slot_word >> 24) & 0xFF);
}

static inline uint32_t read_slot_bytes(const uint8_t* src, uint8_t slot_bits) {
    uint32_t v = src[0];
    if (slot_bits >= 16) v |= ((uint32_t)src[1] << 8);
    if (slot_bits >= 24) v |= ((uint32_t)src[2] << 16);
    if (slot_bits >= 32) v |= ((uint32_t)src[3] << 24);
    return v;
}

static inline float decode_slot_to_norm(uint32_t slot_word, uint8_t data_bits, uint8_t slot_bits, bool right_justified) {
    uint32_t raw_u = right_justified ? slot_word : (slot_word >> ((slot_bits > data_bits) ? (slot_bits - data_bits) : 0));
    switch (data_bits) {
        case 8:  return (float)((int8_t)(raw_u & 0xFF)) / 128.0f;
        case 16: return (float)((int16_t)(raw_u & 0xFFFF)) / 32768.0f;
        case 24: {
            uint32_t v24 = raw_u & 0x00FFFFFFUL;
            if (v24 & 0x00800000UL) v24 |= 0xFF000000UL;
            return (float)((int32_t)v24) / 8388608.0f;
        }
        default: return (float)((int32_t)raw_u) / 2147483648.0f;
    }
}

// ==================== TX Fill & RX Processing (Hardware Float Fast Path) ====================
static void fill_tx_generator(uint32_t frames) {
    const uint32_t sr         = g_cfg.sample_rate;
    const uint8_t  slots      = g_cfg.slots;
    const uint8_t  slot_bits  = g_cfg.slot_bits;
    const uint8_t  data_bits  = g_cfg.data_bits;
    const bool     is_rj      = (g_cfg.fmt == FMT_RJ);
    const uint8_t  shift      = is_rj ? 0 : ((slot_bits > data_bits) ? (slot_bits - data_bits) : 0);
    const WaveType wave       = g_cfg.wave;
    const ChannelMode ch_mode = g_cfg.ch_mode;
    const uint8_t  slot_bytes = slot_bits / 8;
    uint8_t* ptr = g_tx_buf;

    if (wave == WAVE_ZERO) {
        memset(ptr, 0, (size_t)frames * (size_t)slots * (size_t)slot_bytes);
        return;
    }

    const bool is_pat  = (wave == WAVE_PATTERN);
    const bool is_dual = (ch_mode == CH_DUAL || ch_mode == CH_ALL_SLOTS);
    const uint32_t pat_word = is_pat ? encode_pattern_to_slot(g_cfg.pattern, data_bits, shift) : 0;
    const float max_int = data_bits_max_float(data_bits);
    const float scale   = powf(10.0f, g_cfg.amp_db * 0.05f) * max_int;

    const uint32_t inc_l = (uint32_t)llround(((double)g_cfg.freq_l / (double)sr) * 4294967296.0);
    const uint32_t inc_r = is_dual ? (uint32_t)llround(((double)g_cfg.freq_r / (double)sr) * 4294967296.0) : inc_l;
    uint32_t ph_l = g_phase_l;
    uint32_t ph_r = g_phase_r;

    for (uint32_t f = 0; f < frames; f++) {
        uint32_t wl, wr;
        if (is_pat) {
            wl = pat_word;
            wr = pat_word;
        } else {
            wl = quantize_to_slot(eval_wave_fast(wave, ph_l) * scale, data_bits, shift, max_int);
            ph_l += inc_l;
            if (is_dual) {
                wr = quantize_to_slot(eval_wave_fast(wave, ph_r) * scale, data_bits, shift, max_int);
                ph_r += inc_r;
            } else {
                wr = wl;
            }
        }

        if (slots == 2) {
            uint32_t w0 = 0, w1 = 0;
            switch (ch_mode) {
                case CH_STEREO:    w0 = wl; w1 = wl; break;
                case CH_LEFT:      w0 = wl; w1 = 0;  break;
                case CH_RIGHT:     w0 = 0;  w1 = wr; break;
                case CH_DUAL:
                case CH_ALL_SLOTS: w0 = wl; w1 = wr; break;
            }
            write_slot_bytes(ptr, w0, slot_bits);
            ptr += slot_bytes;
            write_slot_bytes(ptr, w1, slot_bits);
            ptr += slot_bytes;
        } else {
            for (uint8_t s = 0; s < slots; s++) {
                uint32_t w = 0;
                switch (ch_mode) {
                    case CH_STEREO:    w = (s == 0 || s == 1) ? wl : 0; break;
                    case CH_LEFT:      w = (s == 0) ? wl : 0; break;
                    case CH_RIGHT:     w = (s == 1) ? wr : 0; break;
                    case CH_DUAL:      w = (s == 0) ? wl : (s == 1 ? wr : 0); break;
                    case CH_ALL_SLOTS: w = ((s & 1) == 0) ? wl : wr; break;
                }
                write_slot_bytes(ptr, w, slot_bits);
                ptr += slot_bytes;
            }
        }
    }
    g_phase_l = ph_l;
    g_phase_r = is_dual ? ph_r : ph_l;
}

static void fill_tx_parrot_playback(uint32_t frames) {
    const uint8_t slots      = g_cfg.slots;
    const uint8_t slot_bits  = g_cfg.slot_bits;
    const uint8_t data_bits  = g_cfg.data_bits;
    const bool    is_rj      = (g_cfg.fmt == FMT_RJ);
    const uint8_t shift      = is_rj ? 0 : ((slot_bits > data_bits) ? (slot_bits - data_bits) : 0);
    const uint8_t slot_bytes = slot_bits / 8;
    const float   max_int    = data_bits_max_float(data_bits);
    const float   scale      = (powf(10.0f, g_cfg.parrot_gain_db * 0.05f) / 32768.0f) * max_int;
    uint8_t* ptr = g_tx_buf;
    uint32_t total = g_rec_written_frames;

    for (uint32_t f = 0; f < frames; f++) {
        float vl = 0.0f, vr = 0.0f;
        if (g_rec_buf != NULL && g_rec_play_idx < total) {
            if (g_rec_ch == 1) {
                float s = (float)g_rec_buf[g_rec_play_idx] * scale;
                vl = s; vr = s;
            } else {
                vl = (float)g_rec_buf[g_rec_play_idx * 2] * scale;
                vr = (float)g_rec_buf[g_rec_play_idx * 2 + 1] * scale;
            }
            g_rec_play_idx = g_rec_play_idx + 1;
        }
        uint32_t wl = quantize_to_slot(vl, data_bits, shift, max_int);
        uint32_t wr = (g_rec_ch == 1) ? wl : quantize_to_slot(vr, data_bits, shift, max_int);
        for (uint8_t s = 0; s < slots; s++) {
            uint32_t w = (s == 0) ? wl : (s == 1 ? wr : 0);
            write_slot_bytes(ptr, w, slot_bits);
            ptr += slot_bytes;
        }
    }
    if (g_rec_play_idx >= total) {
        g_rec_state = REC_IDLE;
        g_evt_parrot_done = true;
    }
}

static void process_rx_buffer(uint32_t frames, bool build_loopback_tx) {
    const uint8_t slots      = g_cfg.slots;
    const uint8_t slot_bits  = g_cfg.slot_bits;
    const uint8_t data_bits  = g_cfg.data_bits;
    const bool    is_rj      = (g_cfg.fmt == FMT_RJ);
    const uint8_t shift      = is_rj ? 0 : ((slot_bits > data_bits) ? (slot_bits - data_bits) : 0);
    const uint8_t slot_bytes = slot_bits / 8;
    const uint8_t sl_l       = (g_cfg.rx_slot_l < slots) ? g_cfg.rx_slot_l : 0;
    const uint8_t sl_r       = (g_cfg.rx_slot_r < slots) ? g_cfg.rx_slot_r : (slots > 1 ? 1 : 0);

    const RecState rs        = g_rec_state;
    const bool recording     = (rs == REC_WAV || rs == REC_PARROT_CAPTURE) && (g_rec_buf != NULL);
    const bool meter_on      = g_cfg.rx_meter_en;
    const float max_int      = data_bits_max_float(data_bits);
    const float loop_scale   = build_loopback_tx ? (powf(10.0f, g_cfg.loop_gain_db * 0.05f) * max_int) : max_int;
    const LoopChMode lch     = g_cfg.loop_ch;

    if (!recording && !meter_on && !build_loopback_tx) return;

    const uint8_t* rptr = g_rx_buf;
    uint8_t* tptr = g_tx_buf;

    for (uint32_t f = 0; f < frames; f++) {
        uint32_t raw_l = 0, raw_r = 0;
        for (uint8_t s = 0; s < slots; s++) {
            uint32_t w = read_slot_bytes(rptr + s * slot_bytes, slot_bits);
            if (meter_on && w != 0 && w != 0xFFFFFFFFUL) {
                g_acc_slot_mask |= (uint16_t)(1U << (s & 15));
            }
            if (s == sl_l) raw_l = w;
            if (s == sl_r) raw_r = w;
        }
        rptr += (size_t)slots * slot_bytes;

        float fl = decode_slot_to_norm(raw_l, data_bits, slot_bits, is_rj);
        float fr = decode_slot_to_norm(raw_r, data_bits, slot_bits, is_rj);

        if (meter_on) {
            float al = fabsf(fl), ar = fabsf(fr);
            if (al > g_acc_pk_l) g_acc_pk_l = al;
            if (ar > g_acc_pk_r) g_acc_pk_r = ar;
            if (al >= 0.995f || ar >= 0.995f) g_acc_clipped = true;
            g_acc_sq_l += fl * fl;
            g_acc_sq_r += fr * fr;
            g_acc_sum_l += fl;
            g_acc_sum_r += fr;
            g_acc_hex_l = raw_l;
            g_acc_hex_r = raw_r;
            g_acc_count++;

            if (!g_fft_buf_ready && g_fft_fill_idx < FFT_N) {
                g_fft_cap_l[g_fft_fill_idx] = fl;
                g_fft_cap_r[g_fft_fill_idx] = fr;
                g_fft_fill_idx = g_fft_fill_idx + 1;
                if (g_fft_fill_idx >= FFT_N) g_fft_buf_ready = true;
            }
        }

        if (recording && g_rec_written_frames < g_rec_target_frames) {
            int32_t il = (int32_t)(fl * 32767.0f);
            if (il > 32767) il = 32767; else if (il < -32768) il = -32768;
            if (g_rec_ch == 1) {
                g_rec_buf[g_rec_written_frames] = (int16_t)il;
            } else {
                int32_t ir = (int32_t)(fr * 32767.0f);
                if (ir > 32767) ir = 32767; else if (ir < -32768) ir = -32768;
                g_rec_buf[g_rec_written_frames * 2]     = (int16_t)il;
                g_rec_buf[g_rec_written_frames * 2 + 1] = (int16_t)ir;
            }
            g_rec_written_frames = g_rec_written_frames + 1;
        }

        if (build_loopback_tx) {
            float out_l = (lch == LOOP_RIGHT ? fr : fl) * loop_scale;
            float out_r = (lch == LOOP_LEFT  ? fl : fr) * loop_scale;
            uint32_t wl = quantize_to_slot(out_l, data_bits, shift, max_int);
            uint32_t wr = quantize_to_slot(out_r, data_bits, shift, max_int);
            for (uint8_t s = 0; s < slots; s++) {
                uint32_t w = (s == 0) ? wl : (s == 1 ? wr : 0);
                write_slot_bytes(tptr, w, slot_bits);
                tptr += slot_bytes;
            }
        }
    }

    if (recording && g_rec_written_frames >= g_rec_target_frames) {
        if (rs == REC_WAV) {
            g_rec_state = REC_IDLE;
            g_evt_rec_done = true;
        } else if (rs == REC_PARROT_CAPTURE) {
            g_rec_play_idx = 0;
            g_rec_state = REC_PARROT_PLAY;
            g_evt_parrot_play = true;
        }
    }
}

// ==================== Real-Time Audio Task (Core 0 Isolated, Anti-Starvation) ====================
static void i2s_audio_task(void* param) {
    bool rx_was_active = false;
    uint8_t fast_spin_cnt = 0;

    while (true) {
        if (g_pause_req || !g_clk_running || g_tx_chan == NULL) {
            g_task_paused = true;
            rx_was_active = false;
            fast_spin_cnt = 0;
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        g_task_paused = false;

        const int64_t t_start = esp_timer_get_time();
        const uint32_t frames = g_frames_per_buf;
        const size_t chunk_bytes = (size_t)frames * (size_t)g_cfg.slots * (g_cfg.slot_bits / 8);

        RecState rs = g_rec_state;
        const bool need_rx = (g_rx_chan != NULL) &&
                             (g_cfg.rx_meter_en || g_cfg.loopback_en || rs == REC_WAV || rs == REC_PARROT_CAPTURE);

        bool rx_ok = false;
        if (need_rx) {
            // Drain stale RX DMA buffers when transitioning from RX-idle -> RX-active
            if (!rx_was_active || g_rx_flush_req) {
                g_rx_flush_req = false;
                size_t dummy = 0;
                for (int d = 0; d < 4; d++) {
                    if (i2s_channel_read(g_rx_chan, g_rx_buf, chunk_bytes, &dummy, 0) != ESP_OK) break;
                }
            }
            size_t bytes_read = 0;
            if (i2s_channel_read(g_rx_chan, g_rx_buf, chunk_bytes, &bytes_read, 100) == ESP_OK && bytes_read == chunk_bytes) {
                rx_ok = true;
            }
        }
        rx_was_active = need_rx;

        bool do_loopback = (rs == REC_IDLE) && g_cfg.loopback_en && rx_ok;
        if (rx_ok) {
            process_rx_buffer(frames, do_loopback);
            rs = g_rec_state;
        }

        // Crystal-clear TX DOUT priority:
        if (rs == REC_WAV || rs == REC_PARROT_CAPTURE) {
            memset(g_tx_buf, 0, chunk_bytes);           // Recording -> forced silence (zero echo)
        } else if (rs == REC_PARROT_PLAY) {
            fill_tx_parrot_playback(frames);            // Parrot replay
        } else if (g_cfg.loopback_en) {
            if (!do_loopback) memset(g_tx_buf, 0, chunk_bytes);
        } else if (g_cfg.tx_tone_en) {
            fill_tx_generator(frames);                  // Fast DDS TX Tone Generator
        } else {
            memset(g_tx_buf, 0, chunk_bytes);           // I2S CLK Only -> clean silence on DOUT
        }

        size_t written = 0;
        esp_err_t werr = i2s_channel_write(g_tx_chan, g_tx_buf, chunk_bytes, &written, 100);
        if (werr != ESP_OK && werr != ESP_ERR_TIMEOUT) {
            vTaskDelay(pdMS_TO_TICKS(5));
            fast_spin_cnt = 0;
        } else {
            // Anti-starvation guard: if neither read nor write blocked, yield briefly so WDT/Serial never freeze
            if ((esp_timer_get_time() - t_start) < 200) {
                if (++fast_spin_cnt >= 8) {
                    vTaskDelay(1);
                    fast_spin_cnt = 0;
                }
            } else {
                fast_spin_cnt = 0;
            }
        }
    }
}

// ==================== 256-pt Radix-2 FFT & Telemetry ====================
static float estimate_dominant_freq(const float* samples, uint32_t sr) {
    float mean = 0.0f;
    for (int i = 0; i < FFT_N; i++) mean += samples[i];
    mean /= (float)FFT_N;

    float energy = 0.0f;
    for (int i = 0; i < FFT_N; i++) {
        float w = 0.5f * (1.0f - cosf(2.0f * (float)M_PI * i / (float)(FFT_N - 1)));
        float x = (samples[i] - mean) * w;
        g_fft_re[i] = x; g_fft_im[i] = 0.0f;
        energy += x * x;
    }
    if (energy < 1e-7f) return 0.0f;

    int j = 0;
    for (int i = 1; i < FFT_N; i++) {
        int bit = FFT_N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { float tr = g_fft_re[i]; g_fft_re[i] = g_fft_re[j]; g_fft_re[j] = tr; }
    }
    for (int len = 2; len <= FFT_N; len <<= 1) {
        float ang = -2.0f * (float)M_PI / (float)len;
        float wlen_r = cosf(ang), wlen_i = sinf(ang);
        int half = len >> 1;
        for (int i = 0; i < FFT_N; i += len) {
            float wr = 1.0f, wi = 0.0f;
            for (int k = 0; k < half; k++) {
                int u = i + k, v = u + half;
                float vr = g_fft_re[v] * wr - g_fft_im[v] * wi;
                float vi = g_fft_re[v] * wi + g_fft_im[v] * wr;
                g_fft_re[v] = g_fft_re[u] - vr; g_fft_im[v] = g_fft_im[u] - vi;
                g_fft_re[u] += vr; g_fft_im[u] += vi;
                float nwr = wr * wlen_r - wi * wlen_i;
                wi = wr * wlen_i + wi * wlen_r; wr = nwr;
            }
        }
    }

    int best_k = 1;
    float best_mag2 = 0.0f;
    for (int k = 1; k < FFT_N / 2; k++) {
        float m2 = g_fft_re[k] * g_fft_re[k] + g_fft_im[k] * g_fft_im[k];
        if (m2 > best_mag2) { best_mag2 = m2; best_k = k; }
    }
    float delta = 0.0f;
    if (best_k > 1 && best_k < (FFT_N / 2 - 1)) {
        float m_l = sqrtf(g_fft_re[best_k - 1] * g_fft_re[best_k - 1] + g_fft_im[best_k - 1] * g_fft_im[best_k - 1]);
        float m_c = sqrtf(best_mag2);
        float m_r = sqrtf(g_fft_re[best_k + 1] * g_fft_re[best_k + 1] + g_fft_im[best_k + 1] * g_fft_im[best_k + 1]);
        float denom = (m_l - 2.0f * m_c + m_r);
        if (fabsf(denom) > 1e-9f) {
            delta = 0.5f * (m_l - m_r) / denom;
            if (delta < -0.5f) delta = -0.5f;
            if (delta > 0.5f)  delta = 0.5f;
        }
    }
    return ((float)best_k + delta) * ((float)sr / (float)FFT_N);
}

static float lin_to_dbfs(float v) {
    if (v <= 1e-5f) return -96.0f;
    float db = 20.0f * log10f(v);
    return (db < -96.0f) ? -96.0f : db;
}

static void publish_rx_meter_if_due() {
    static uint32_t last_ms = 0;
    if (!g_cfg.rx_meter_en || !g_clk_running || g_rx_chan == NULL || g_wav_dumping) return;
    uint32_t now = millis();
    if (now - last_ms < 200) return;
    last_ms = now;

    uint32_t cnt = g_acc_count;
    if (cnt == 0) return;

    float sq_l = g_acc_sq_l, sq_r = g_acc_sq_r;
    float sum_l = g_acc_sum_l, sum_r = g_acc_sum_r;
    float pk_l = g_acc_pk_l, pk_r = g_acc_pk_r;
    uint32_t hl = g_acc_hex_l, hr = g_acc_hex_r;
    uint16_t mask = g_acc_slot_mask;
    bool clip = g_acc_clipped;

    g_acc_sq_l = 0.0f; g_acc_sq_r = 0.0f; g_acc_sum_l = 0.0f; g_acc_sum_r = 0.0f;
    g_acc_pk_l = 0.0f; g_acc_pk_r = 0.0f; g_acc_count = 0; g_acc_slot_mask = 0; g_acc_clipped = false;

    if (g_fft_buf_ready) {
        g_last_freq_l = estimate_dominant_freq(g_fft_cap_l, g_cfg.sample_rate);
        g_last_freq_r = estimate_dominant_freq(g_fft_cap_r, g_cfg.sample_rate);
        g_fft_fill_idx = 0;
        g_fft_buf_ready = false;
    }

    const float inv_cnt = 1.0f / (float)cnt;
    Serial.printf(
        "RX_STAT RMS_L=%.1f PK_L=%.1f DC_L=%.4f FREQ_L=%.1f HEX_L=%08lX "
        "RMS_R=%.1f PK_R=%.1f DC_R=%.4f FREQ_R=%.1f HEX_R=%08lX CLIP=%d ACT_MASK=%04X\n",
        lin_to_dbfs(sqrtf(sq_l * inv_cnt)), lin_to_dbfs(pk_l), sum_l * inv_cnt, g_last_freq_l, (unsigned long)hl,
        lin_to_dbfs(sqrtf(sq_r * inv_cnt)), lin_to_dbfs(pk_r), sum_r * inv_cnt, g_last_freq_r, (unsigned long)hr,
        clip ? 1 : 0, (unsigned)mask
    );
}

// ==================== Recording & Base64 WAV Dump ====================
static uint32_t get_max_rec_bytes_available() {
    size_t psram_largest = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
    if (psram_largest >= 262144) {
        size_t cap = psram_largest - 131072;
        if (cap > 2 * 1024 * 1024) cap = 2 * 1024 * 1024;
        return (uint32_t)cap;
    }
    size_t int_largest = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    if (int_largest > 73728) {
        size_t cap = int_largest - 65536;
        if (cap > 163840) cap = 163840;
        return (uint32_t)cap;
    }
    return 0;
}

static bool start_recording_op(RecState target_st, uint32_t req_ms, uint8_t req_ch) {
    if (!g_clk_running) {
        Serial.println("ERR CLK_IS_OFF (turn ON I2S CLK first)");
        return false;
    }
    if (g_cfg.pin_din < 0 || g_rx_chan == NULL) {
        Serial.println("ERR RX_DISABLED (set PIN_DIN >= 0)");
        return false;
    }
    if (req_ch != 1 && req_ch != 2) req_ch = 2;
    if (req_ms < 200) req_ms = 200;
    if (req_ms > 10000) req_ms = 10000;

    pause_audio_task();
    // Mute TX tone & loopback switches so speaker is silent during & after capture
    g_cfg.tx_tone_en = false;
    g_cfg.loopback_en = false;

    if (g_rec_buf != NULL) {
        heap_caps_free(g_rec_buf);
        g_rec_buf = NULL;
        g_rec_cap_bytes = 0;
    }

    uint32_t bpf = (uint32_t)req_ch * 2;
    uint32_t req_frames = (uint32_t)(((uint64_t)g_cfg.sample_rate * req_ms) / 1000ULL);
    uint32_t req_bytes = req_frames * bpf;
    uint32_t max_bytes = get_max_rec_bytes_available();
    if (max_bytes < bpf * 100) {
        resume_audio_task();
        Serial.println("ERR REC_NO_MEM");
        return false;
    }
    if (req_bytes > max_bytes) {
        req_bytes = (max_bytes / bpf) * bpf;
        req_frames = req_bytes / bpf;
    }

    g_rec_buf = (int16_t*)heap_caps_malloc(req_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (g_rec_buf == NULL) g_rec_buf = (int16_t*)heap_caps_malloc(req_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (g_rec_buf == NULL) {
        resume_audio_task();
        Serial.println("ERR REC_MALLOC_FAILED");
        return false;
    }

    g_rec_cap_bytes = req_bytes;
    g_rec_target_frames = req_frames;
    g_rec_written_frames = 0;
    g_rec_play_idx = 0;
    g_rec_sr = g_cfg.sample_rate;
    g_rec_ch = req_ch;
    g_evt_rec_done = false;
    g_evt_parrot_play = false;
    g_evt_parrot_done = false;
    g_rx_flush_req = true;
    g_rec_state = target_st;
    resume_audio_task();

    uint32_t actual_ms = (uint32_t)(((uint64_t)req_frames * 1000ULL) / g_rec_sr);
    Serial.printf("ACK %s MS=%lu CH=%u BYTES=%lu SR=%lu\n",
                  (target_st == REC_WAV) ? "REC_START" : "PARROT_REC",
                  (unsigned long)actual_ms, (unsigned)req_ch, (unsigned long)req_bytes, (unsigned long)g_rec_sr);
    return true;
}

static void base64_encode_chunk(const uint8_t* in, size_t len, char* out) {
    static const char kB64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t i = 0, o = 0;
    while (i < len) {
        uint32_t a = in[i++];
        uint32_t b = (i < len) ? in[i++] : 0;
        uint32_t c = (i < len) ? in[i++] : 0;
        uint32_t triple = (a << 16) | (b << 8) | c;
        out[o++] = kB64[(triple >> 18) & 0x3F];
        out[o++] = kB64[(triple >> 12) & 0x3F];
        out[o++] = kB64[(triple >> 6) & 0x3F];
        out[o++] = kB64[triple & 0x3F];
    }
    size_t mod = len % 3;
    if (mod == 1) { out[o - 1] = '='; out[o - 2] = '='; }
    else if (mod == 2) { out[o - 1] = '='; }
    out[o] = '\0';
}

static void handle_wav_dump() {
    if (g_rec_buf == NULL || g_rec_written_frames == 0) { Serial.println("ERR NO_RECORDING"); return; }
    if (g_rec_state == REC_WAV || g_rec_state == REC_PARROT_CAPTURE) { Serial.println("ERR RECORDING_IN_PROGRESS"); return; }

    g_wav_dumping = true;
    const uint32_t total_bytes = g_rec_written_frames * (uint32_t)g_rec_ch * 2;
    const size_t kChunkRaw = 384;
    const uint32_t total_chunks = (total_bytes + kChunkRaw - 1) / kChunkRaw;

    Serial.printf("WAV_BEGIN SR=%lu CH=%u BITS=16 BYTES=%lu CHUNKS=%lu\n",
                  (unsigned long)g_rec_sr, (unsigned)g_rec_ch, (unsigned long)total_bytes, (unsigned long)total_chunks);

    const uint8_t* raw = (const uint8_t*)g_rec_buf;
    char b64_line[520];
    for (uint32_t seq = 0; seq < total_chunks; seq++) {
        uint32_t offset = seq * kChunkRaw;
        size_t n = (offset + kChunkRaw <= total_bytes) ? kChunkRaw : (total_bytes - offset);
        base64_encode_chunk(raw + offset, n, b64_line);
        Serial.printf("WAV_DATA %lu %s\n", (unsigned long)seq, b64_line);
        if ((seq & 7) == 7) { Serial.flush(); delay(1); }
    }
    Serial.println("WAV_END OK");
    Serial.flush();
    g_wav_dumping = false;
}

// ==================== Status & Protocol ====================
static void print_version() {
    size_t psram_sz = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    Serial.printf("ACK V %s CHIP=%s TDM=%d MAX_FS=%u APLL=%d XTAL=%d PSRAM=%lu FULL_DUPLEX=1\n",
                  FW_VERSION, CHIP_NAME, (int)SOC_I2S_SUPPORTS_TDM, (unsigned)MAX_BCLK_RATIO,
                  (int)SOC_I2S_SUPPORTS_APLL, (int)SOC_I2S_SUPPORTS_XTAL, (unsigned long)psram_sz);
}

static void print_status() {
    uint32_t bclk_ratio = (uint32_t)g_cfg.slots * (uint32_t)g_cfg.slot_bits;
    uint32_t bclk_target = g_cfg.sample_rate * bclk_ratio;
    uint32_t rec_bytes = g_rec_written_frames * (uint32_t)g_rec_ch * 2;
    uint32_t max_rec_bytes = get_max_rec_bytes_available() + g_rec_cap_bytes;
    uint32_t max_stereo_ms = (g_cfg.sample_rate > 0) ? (uint32_t)(((uint64_t)max_rec_bytes * 1000ULL) / (g_cfg.sample_rate * 4ULL)) : 0;

    Serial.printf(
        "STATUS CLK=%d TX_TONE=%d RX_METER=%d LOOPBACK=%d REC_STATE=%s "
        "FMT=%s SR=%lu BCLK_RATIO=%lu SLOTS=%u SLOT_BITS=%u DATA_BITS=%u "
        "MCLK_EN=%d MCLK_MULT=%u MCLK_MULT_ACT=%u CLK_SRC=%s CLK_ACT=%s "
        "BCLK_INV=%d WS_INV=%d WAVE=%s FREQ_L=%.1f FREQ_R=%.1f AMP_DB=%.1f "
        "CH=%s PAT=%08lX BCLK_TGT=%lu BCLK_ACT=%lu MCLK_ACT=%lu SCLK_ACT=%lu "
        "PIN_BCLK=%d PIN_WS=%d PIN_DOUT=%d PIN_DIN=%d PIN_MCLK=%d MODE=%s "
        "RX_READY=%d RX_SLOT_L=%u RX_SLOT_R=%u LOOP_GAIN=%.1f LOOP_CH=%s "
        "PARROT_GAIN=%.1f REC_BYTES=%lu MAX_REC_MS=%lu\n",
        g_clk_running ? 1 : 0,
        g_cfg.tx_tone_en ? 1 : 0,
        g_cfg.rx_meter_en ? 1 : 0,
        g_cfg.loopback_en ? 1 : 0,
        rec_state_to_str(g_rec_state),
        fmt_to_str(g_cfg.fmt),
        (unsigned long)g_cfg.sample_rate,
        (unsigned long)bclk_ratio,
        (unsigned)g_cfg.slots,
        (unsigned)g_cfg.slot_bits,
        (unsigned)g_cfg.data_bits,
        g_cfg.mclk_en ? 1 : 0,
        (unsigned)g_cfg.mclk_mult,
        (unsigned)g_act_mclk_mult,
        clk_to_str(g_cfg.clk_src),
        g_act_clk_name,
        g_cfg.bclk_inv ? 1 : 0,
        g_cfg.ws_inv ? 1 : 0,
        wave_to_str(g_cfg.wave),
        g_cfg.freq_l,
        g_cfg.freq_r,
        g_cfg.amp_db,
        ch_to_str(g_cfg.ch_mode),
        (unsigned long)g_cfg.pattern,
        (unsigned long)bclk_target,
        (unsigned long)g_act_bclk_hz,
        (unsigned long)g_act_mclk_hz,
        (unsigned long)g_act_sclk_hz,
        g_cfg.pin_bclk,
        g_cfg.pin_ws,
        g_cfg.pin_dout,
        g_cfg.pin_din,
        g_cfg.pin_mclk,
        g_using_tdm ? "TDM" : "STD",
        (g_rx_chan != NULL) ? 1 : 0,
        (unsigned)g_cfg.rx_slot_l,
        (unsigned)g_cfg.rx_slot_r,
        g_cfg.loop_gain_db,
        loop_ch_to_str(g_cfg.loop_ch),
        g_cfg.parrot_gain_db,
        (unsigned long)rec_bytes,
        (unsigned long)max_stereo_ms
    );
}

static void print_help() {
    Serial.printf("=== ESP32 Full-Duplex I2S Tool (%s Independent Switches) ===\n", FW_VERSION);
    Serial.println("  CLK 1|0            - Master I2S Bus Clock ON/OFF ONLY (BCLK/WS/MCLK)");
    Serial.println("  TX_TONE 1|0        - Independent TX Tone Generator ON/OFF");
    Serial.println("  RX_METER 1|0       - Independent RX Live Meter (5 Hz) ON/OFF");
    Serial.println("  LOOPBACK 1|0       - Independent RX->TX Loopback ON/OFF (Headphone)");
    Serial.println("  REC_START [ms] [ch]- Record WAV (forces TX silent, requires CLK=1)");
    Serial.println("  WAV_DUMP / REC_ABORT");
    Serial.println("  PARROT [ms] [ch]   - Record muted -> Replay to DUT (requires CLK=1)");
    Serial.println("  PARROT_REPLAY      - Replay last capture to DUT");
    Serial.println("  CFG key=val ...    - Update bus/signal/RX/pin settings");
    Serial.println("  V / STATUS / RESET_PINS");
}

// ==================== Command Parser ====================
static bool is_valid_bit_width(int b) { return (b == 8 || b == 16 || b == 24 || b == 32); }

static void handle_cfg_command(const String& args) {
    I2SGenConfig next = g_cfg;
    bool hw_changed = false;

    int start = 0, len = args.length();
    while (start < len) {
        while (start < len && args.charAt(start) == ' ') start++;
        if (start >= len) break;
        int end = args.indexOf(' ', start);
        if (end < 0) end = len;
        String token = args.substring(start, end);
        start = end + 1;

        int eq = token.indexOf('=');
        if (eq <= 0) continue;
        String k = token.substring(0, eq);
        String v = token.substring(eq + 1);
        k.toUpperCase(); v.trim();

        if (k == "FMT") {
            AudioFormat f; if (!str_to_fmt(v, f)) { Serial.printf("ERR BAD_FMT %s\n", v.c_str()); return; }
            if (next.fmt != f) { next.fmt = f; hw_changed = true; }
        } else if (k == "SR") {
            uint32_t sr = (uint32_t)v.toInt();
            if (sr < 4000 || sr > 384000) { Serial.printf("ERR BAD_SR %s\n", v.c_str()); return; }
            if (next.sample_rate != sr) { next.sample_rate = sr; hw_changed = true; }
        } else if (k == "SLOTS") {
            int sl = v.toInt();
#if SOC_I2S_SUPPORTS_TDM
            if (sl < 2 || sl > 16) { Serial.printf("ERR BAD_SLOTS %d\n", sl); return; }
#else
            if (sl != 2) { Serial.printf("ERR TDM_NOT_SUPPORTED (%s)\n", CHIP_NAME); return; }
#endif
            if (next.slots != (uint8_t)sl) { next.slots = (uint8_t)sl; hw_changed = true; }
        } else if (k == "SLOT_BITS") {
            int sb = v.toInt(); if (!is_valid_bit_width(sb)) { Serial.printf("ERR BAD_SLOT_BITS %d\n", sb); return; }
            if (next.slot_bits != (uint8_t)sb) { next.slot_bits = (uint8_t)sb; hw_changed = true; }
        } else if (k == "DATA_BITS") {
            int db = v.toInt(); if (!is_valid_bit_width(db)) { Serial.printf("ERR BAD_DATA_BITS %d\n", db); return; }
            next.data_bits = (uint8_t)db;
        } else if (k == "MCLK_EN") {
            bool en = (v.toInt() != 0); if (next.mclk_en != en) { next.mclk_en = en; hw_changed = true; }
        } else if (k == "MCLK_MULT") {
            uint16_t mm = (uint16_t)v.toInt(); if (next.mclk_mult != mm) { next.mclk_mult = mm; hw_changed = true; }
        } else if (k == "CLK_SRC") {
            ClockSrcPref cs; if (!str_to_clk(v, cs)) { Serial.printf("ERR BAD_CLK_SRC %s\n", v.c_str()); return; }
            if (next.clk_src != cs) { next.clk_src = cs; hw_changed = true; }
        } else if (k == "BCLK_INV") {
            bool inv = (v.toInt() != 0); if (next.bclk_inv != inv) { next.bclk_inv = inv; hw_changed = true; }
        } else if (k == "WS_INV") {
            bool inv = (v.toInt() != 0); if (next.ws_inv != inv) { next.ws_inv = inv; hw_changed = true; }
        } else if (k == "TX_TONE") {
            bool en = (v.toInt() != 0);
            next.tx_tone_en = en;
            if (en) { next.loopback_en = false; if (g_rec_state == REC_PARROT_PLAY) g_rec_state = REC_IDLE; }
        } else if (k == "RX_METER") {
            next.rx_meter_en = (v.toInt() != 0);
        } else if (k == "LOOPBACK") {
            bool en = (v.toInt() != 0);
            if (en && next.pin_din < 0) { Serial.println("ERR RX_DISABLED"); return; }
            next.loopback_en = en;
            if (en) { next.tx_tone_en = false; if (g_rec_state == REC_PARROT_PLAY) g_rec_state = REC_IDLE; }
        } else if (k == "WAVE") {
            WaveType w; if (!str_to_wave(v, w)) { Serial.printf("ERR BAD_WAVE %s\n", v.c_str()); return; }
            next.wave = w;
        } else if (k == "FREQ_L" || k == "FREQ") {
            float f = v.toFloat(); if (f < 1.0f) f = 1.0f;
            next.freq_l = f; if (k == "FREQ") next.freq_r = f;
        } else if (k == "FREQ_R") {
            float f = v.toFloat(); if (f < 1.0f) f = 1.0f;
            next.freq_r = f;
        } else if (k == "AMP_DB") {
            float db = v.toFloat(); if (db > 0.0f) db = 0.0f; if (db < -96.0f) db = -96.0f;
            next.amp_db = db;
        } else if (k == "CH") {
            ChannelMode cm; if (!str_to_ch(v, cm)) { Serial.printf("ERR BAD_CH %s\n", v.c_str()); return; }
            next.ch_mode = cm;
        } else if (k == "PAT") {
            next.pattern = strtoul(v.c_str(), NULL, 16);
        } else if (k == "RX_SLOT_L") {
            int s = v.toInt(); if (s < 0) s = 0; if (s > 15) s = 15; next.rx_slot_l = (uint8_t)s;
        } else if (k == "RX_SLOT_R") {
            int s = v.toInt(); if (s < 0) s = 0; if (s > 15) s = 15; next.rx_slot_r = (uint8_t)s;
        } else if (k == "LOOP_GAIN") {
            float db = v.toFloat(); if (db > 12.0f) db = 12.0f; if (db < -36.0f) db = -36.0f; next.loop_gain_db = db;
        } else if (k == "LOOP_CH") {
            LoopChMode lc; if (!str_to_loop_ch(v, lc)) { Serial.printf("ERR BAD_LOOP_CH %s\n", v.c_str()); return; }
            next.loop_ch = lc;
        } else if (k == "PARROT_GAIN") {
            float db = v.toFloat(); if (db > 12.0f) db = 12.0f; if (db < -36.0f) db = -36.0f; next.parrot_gain_db = db;
        } else if (k == "PIN_BCLK") {
            int p = v.toInt(); if (next.pin_bclk != p) { next.pin_bclk = p; hw_changed = true; }
        } else if (k == "PIN_WS") {
            int p = v.toInt(); if (next.pin_ws != p) { next.pin_ws = p; hw_changed = true; }
        } else if (k == "PIN_DOUT") {
            int p = v.toInt(); if (next.pin_dout != p) { next.pin_dout = p; hw_changed = true; }
        } else if (k == "PIN_DIN") {
            int p = v.toInt(); if (next.pin_din != p) { next.pin_din = p; hw_changed = true; }
        } else if (k == "PIN_MCLK") {
            int p = v.toInt(); if (next.pin_mclk != p) { next.pin_mclk = p; hw_changed = true; }
        } else {
            Serial.printf("ERR UNKNOWN_KEY %s\n", k.c_str());
            return;
        }
    }

    if (next.data_bits > next.slot_bits) next.data_bits = next.slot_bits;
    if (next.rx_slot_l >= next.slots) next.rx_slot_l = 0;
    if (next.rx_slot_r >= next.slots) next.rx_slot_r = (next.slots > 1) ? 1 : 0;
    if (next.pin_din < 0) next.loopback_en = false;

    uint32_t next_ratio = (uint32_t)next.slots * (uint32_t)next.slot_bits;
    if (next_ratio > MAX_BCLK_RATIO) {
        Serial.printf("ERR MAX_FS_EXCEEDED (%s hardware max is %uFS, requested %luFS = %u*%ub)\n",
                      CHIP_NAME, (unsigned)MAX_BCLK_RATIO, (unsigned long)next_ratio,
                      (unsigned)next.slots, (unsigned)next.slot_bits);
        print_status();
        return;
    }

#if CONFIG_IDF_TARGET_ESP32
    if (next.mclk_en && next.pin_mclk >= 0 && next.pin_mclk != 0 && next.pin_mclk != 1 && next.pin_mclk != 3) {
        Serial.printf("ERR ESP32_MCLK_PIN_INVALID (only GPIO 0 supported, got %d)\n", next.pin_mclk);
        print_status();
        return;
    }
#endif

    if (hw_changed || g_tx_chan == NULL) {
        esp_err_t err = i2s_apply_hardware_config(next, true);
        if (err != ESP_OK) {
            Serial.printf("ERR I2S_INIT_FAILED 0x%X (%s)\n", (unsigned)err, esp_err_to_name(err));
            i2s_apply_hardware_config(g_cfg, true);
            print_status();
            return;
        }
    }

    g_cfg = next;
    Serial.println("ACK CFG");
    print_status();
}

static void process_serial_line(String line) {
    line.trim();
    if (line.length() == 0) return;

    int sp = line.indexOf(' ');
    String cmd = (sp < 0) ? line : line.substring(0, sp);
    String args = (sp < 0) ? "" : line.substring(sp + 1);
    cmd.toUpperCase(); args.trim();

    if (cmd == "V") {
        print_version();
    } else if (cmd == "CLK") {
        bool en = (args.toInt() != 0);
        esp_err_t err = i2s_set_clk_running(en);
        if (err == ESP_OK) { Serial.printf("ACK CLK %d\n", en ? 1 : 0); print_status(); }
        else Serial.printf("ERR CLK 0x%X (%s)\n", (unsigned)err, esp_err_to_name(err));
    } else if (cmd == "START") {
        process_serial_line("CLK 1");
    } else if (cmd == "STOP") {
        process_serial_line("CLK 0");
    } else if (cmd == "TX_TONE") {
        handle_cfg_command(String("TX_TONE=") + (args.toInt() != 0 ? "1" : "0"));
    } else if (cmd == "RX_METER") {
        handle_cfg_command(String("RX_METER=") + (args.toInt() != 0 ? "1" : "0"));
    } else if (cmd == "LOOPBACK") {
        handle_cfg_command(String("LOOPBACK=") + (args.toInt() != 0 ? "1" : "0"));
    } else if (cmd == "STATUS") {
        print_status();
    } else if (cmd == "CFG") {
        handle_cfg_command(args);
    } else if (cmd == "REC_START") {
        uint32_t ms = 2000; uint8_t ch = 2;
        if (args.length() > 0) {
            int sp2 = args.indexOf(' ');
            if (sp2 < 0) ms = (uint32_t)args.toInt();
            else { ms = (uint32_t)args.substring(0, sp2).toInt(); ch = (uint8_t)args.substring(sp2 + 1).toInt(); }
        }
        if (start_recording_op(REC_WAV, ms, ch)) print_status();
    } else if (cmd == "PARROT") {
        uint32_t ms = 2000; uint8_t ch = 2;
        if (args.length() > 0) {
            int sp2 = args.indexOf(' ');
            if (sp2 < 0) ms = (uint32_t)args.toInt();
            else { ms = (uint32_t)args.substring(0, sp2).toInt(); ch = (uint8_t)args.substring(sp2 + 1).toInt(); }
        }
        if (start_recording_op(REC_PARROT_CAPTURE, ms, ch)) print_status();
    } else if (cmd == "PARROT_REPLAY") {
        if (!g_clk_running) { Serial.println("ERR CLK_IS_OFF (turn ON I2S CLK first)"); return; }
        if (g_rec_buf == NULL || g_rec_written_frames == 0) { Serial.println("ERR NO_RECORDING"); return; }
        pause_audio_task();
        g_cfg.tx_tone_en = false;
        g_cfg.loopback_en = false;
        g_rec_play_idx = 0;
        g_evt_parrot_done = false;
        g_rec_state = REC_PARROT_PLAY;
        resume_audio_task();
        Serial.println("ACK PARROT_REPLAY");
        print_status();
    } else if (cmd == "REC_ABORT") {
        g_rec_state = REC_IDLE;
        Serial.println("ACK REC_ABORT");
        print_status();
    } else if (cmd == "WAV_DUMP") {
        handle_wav_dump();
    } else if (cmd == "RESET_PINS") {
        handle_cfg_command(String("PIN_BCLK=") + DEFAULT_PIN_BCLK +
                           " PIN_WS=" + DEFAULT_PIN_WS +
                           " PIN_DOUT=" + DEFAULT_PIN_DOUT +
                           " PIN_DIN=" + DEFAULT_PIN_DIN +
                           " PIN_MCLK=" + DEFAULT_PIN_MCLK + " MCLK_EN=0");
    } else if (cmd == "HELP" || cmd == "?") {
        print_help();
    } else {
        Serial.printf("ERR INVALID_CMD %s\n", cmd.c_str());
    }
}

// ==================== Setup & Loop ====================
void setup() {
    Serial.begin(115200);
    delay(200);

    Serial.println("\n=== ESP32 Full-Duplex Multi-Format I2S Tool ===");
    Serial.printf("Firmware Version: %s\n", FW_VERSION);
    print_version();

    init_sine_lut();

    esp_err_t err = i2s_apply_hardware_config(g_cfg, false);
    if (err != ESP_OK) {
        Serial.printf("WARN Initial I2S init failed: 0x%X (%s)\n", (unsigned)err, esp_err_to_name(err));
    }

    // Pin audio task to Core 0 (isolated from Arduino loopTask on Core 1) at moderate priority (5)
    xTaskCreatePinnedToCore(i2s_audio_task, "i2s_audio_task", 4096, NULL, 5, NULL, 0);
    print_status();
}

static String g_rx_line_buf = "";

void loop() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            if (g_rx_line_buf.length() > 0) {
                process_serial_line(g_rx_line_buf);
                g_rx_line_buf = "";
            }
        } else if (g_rx_line_buf.length() < 512) {
            g_rx_line_buf += c;
        }
    }

    if (g_evt_rec_done) {
        g_evt_rec_done = false;
        uint32_t bytes = g_rec_written_frames * (uint32_t)g_rec_ch * 2;
        Serial.printf("EVENT REC_DONE BYTES=%lu SR=%lu CH=%u\n",
                      (unsigned long)bytes, (unsigned long)g_rec_sr, (unsigned)g_rec_ch);
        print_status();
    }
    if (g_evt_parrot_play) {
        g_evt_parrot_play = false;
        Serial.println("EVENT PARROT_PLAY");
        print_status();
    }
    if (g_evt_parrot_done) {
        g_evt_parrot_done = false;
        Serial.println("EVENT PARROT_DONE");
        print_status();
    }

    publish_rx_meter_if_due();
    delay(2);
}
