import tkinter as tk
from tkinter import ttk, messagebox, simpledialog, filedialog
import serial
import serial.tools.list_ports
import threading
import time
import json
import os
import sys
import math
import base64
import wave
import struct
import tempfile

try:
    import winsound
    HAS_WINSOUND = True
except Exception:
    HAS_WINSOUND = False

# ==================== Theme & Constants ====================
APP_TITLE = "ESP32 Full-Duplex I2S / PCM / TDM Tool"
GUI_VERSION = "v2.1.1"

BG_APP     = "#eef2f6"
BG_CARD    = "#ffffff"
BG_HEADER  = "#132235"
BG_SUBCARD = "#f8fafc"
BORDER_COL = "#cfd8e3"
TXT_MAIN   = "#1e293b"
TXT_MUTED  = "#64748b"

BTN_OFF_BG = "#475569"
BTN_OFF_AC = "#334155"
BTN_ON_GRN = "#16a34a"
BTN_ON_BLU = "#2563eb"
BTN_ON_ORG = "#ea580c"
BTN_ON_RED = "#dc2626"

FORMATS = [
    ("I2S",    "STD I2S (Philips)",       "50% WS (Low=L), 1 BCLK delay"),
    ("PCM_A",  "PCM-A (DSP-A Short)",     "1-BCLK WS pulse (High), 1 BCLK delay"),
    ("PCM_B",  "PCM-B (DSP-B Short)",     "1-BCLK WS pulse (High), 0 BCLK delay"),
    ("LJ",     "Left-Justified (LJ)",     "50% WS (High=L), 0 BCLK delay"),
    ("RJ",     "Right-Justified (RJ)",    "50% WS (High=L), right-aligned in slot"),
    ("MSB",    "MSB-First (WS Low=L)",    "50% WS (Low=L), 0 BCLK delay"),
    ("PCM_LA", "PCM-A Long Sync",         "1-slot WS pulse (High), 1 BCLK delay"),
    ("PCM_LB", "PCM-B Long Sync",         "1-slot WS pulse (High), 0 BCLK delay"),
]
FMT_CODE_TO_LABEL = {c: l for c, l, _ in FORMATS}
FMT_LABEL_TO_CODE = {l: c for c, l, _ in FORMATS}
FMT_CODE_TO_DESC  = {c: d for c, _, d in FORMATS}

QUICK_SAMPLE_RATES = [8000, 16000, 24000, 32000, 48000, 96000, 192000]
ALL_SAMPLE_RATES = [
    8000, 16000, 24000, 32000, 48000, 96000, 192000,
    11025, 22050, 44100, 88200, 176400
]

# Hardware-verified BCLK ratios (ESP32 STD max=64FS; ESP32-S3/C3/C6 TDM max=128FS due to 6-bit tx_half_sample_bits)
BCLK_RATIO_PROFILES = [
    (16,   2,  8, False),
    (32,   2, 16, False),
    (48,   2, 24, False),
    (64,   2, 32, False),
    (80,   5, 16, True),
    (96,   4, 24, True),
    (128,  4, 32, True),
]

MCLK_MULTIPLES = ["AUTO (0)", "128", "192", "256", "384", "512", "576", "768", "1024", "1152"]
CLK_SOURCES = ["AUTO", "PLL", "APLL", "XTAL"]

WAVEFORMS = [
    ("SINE",     "Sine Wave"),
    ("SQUARE",   "Square Wave"),
    ("TRIANGLE", "Triangle Wave"),
    ("SAW",      "Sawtooth Wave"),
    ("PATTERN",  "Fixed Hex Pattern"),
    ("ZERO",     "Zero (Digital 0)"),
]
WAVE_CODE_TO_LABEL = {c: l for c, l in WAVEFORMS}
WAVE_LABEL_TO_CODE = {l: c for c, l in WAVEFORMS}

CHANNEL_MODES = [
    ("STEREO",    "Stereo (L = R)"),
    ("LEFT",      "Left Only (R = 0)"),
    ("RIGHT",     "Right Only (L = 0)"),
    ("DUAL",      "Dual Freq (L ≠ R)"),
    ("ALL_SLOTS", "TDM All Slots (Even=L, Odd=R)"),
]
CH_CODE_TO_LABEL = {c: l for c, l in CHANNEL_MODES}
CH_LABEL_TO_CODE = {l: c for c, l in CHANNEL_MODES}

LOOP_CH_MODES = [
    ("STEREO", "Stereo (SlotL→L, SlotR→R)"),
    ("LEFT",   "Mono SlotL → Both L+R"),
    ("RIGHT",  "Mono SlotR → Both L+R"),
]
LOOP_CODE_TO_LABEL = {c: l for c, l in LOOP_CH_MODES}
LOOP_LABEL_TO_CODE = {l: c for c, l in LOOP_CH_MODES}

QUICK_TONE_FREQS = [100, 440, 500, 1000, 2000, 4000]


def format_hz(hz: float) -> str:
    if hz <= 0:
        return "--"
    if hz >= 1_000_000:
        return f"{hz / 1_000_000.0:.6f}".rstrip("0").rstrip(".") + " MHz"
    if hz >= 1_000:
        return f"{hz / 1_000.0:.4f}".rstrip("0").rstrip(".") + " kHz"
    return f"{hz:.1f} Hz"


def compute_radix2_fft_db(samples, sr):
    """Pure-Python 1024-pt Hann-windowed FFT returning (freqs_hz, mags_db, peak_hz, peak_db)."""
    n = 1024
    if not samples:
        return [], [], 0.0, -96.0
    if len(samples) >= n:
        start = (len(samples) - n) // 2
        seg = samples[start:start + n]
    else:
        seg = list(samples) + [0.0] * (n - len(samples))

    mean = sum(seg) / n
    re = [0.0] * n
    im = [0.0] * n
    two_pi = 2.0 * math.pi
    for i in range(n):
        w = 0.5 * (1.0 - math.cos(two_pi * i / (n - 1)))
        re[i] = (seg[i] - mean) * w

    j = 0
    for i in range(1, n):
        bit = n >> 1
        while j & bit:
            j ^= bit
            bit >>= 1
        j ^= bit
        if i < j:
            re[i], re[j] = re[j], re[i]

    length = 2
    while length <= n:
        ang = -two_pi / length
        wlen_r, wlen_i = math.cos(ang), math.sin(ang)
        half = length >> 1
        for i in range(0, n, length):
            wr, wi = 1.0, 0.0
            for k in range(half):
                u = i + k
                v = u + half
                vr = re[v] * wr - im[v] * wi
                vi = re[v] * wi + im[v] * wr
                re[v] = re[u] - vr
                im[v] = im[u] - vi
                re[u] += vr
                im[u] += vi
                wr, wi = wr * wlen_r - wi * wlen_i, wr * wlen_i + wi * wlen_r
        length <<= 1

    norm = n * 0.25
    freqs, mags_db = [], []
    peak_hz, peak_db = 0.0, -96.0
    for k in range(1, n // 2):
        mag = math.hypot(re[k], im[k]) / norm
        db = max(-96.0, min(0.0, 20.0 * math.log10(max(mag, 1e-5))))
        f = k * (sr / float(n))
        freqs.append(f)
        mags_db.append(db)
        if db > peak_db:
            peak_db = db
            peak_hz = f
    return freqs, mags_db, peak_hz, peak_db


class Card(tk.Frame):
    """Clean bordered white card with optional title header & right-side switch slot."""
    def __init__(self, parent, title, subtitle="", accent="#1e3a5f", **kwargs):
        super().__init__(parent, bg=BG_CARD, highlightbackground=BORDER_COL, highlightthickness=1, **kwargs)
        self.header = tk.Frame(self, bg=BG_SUBCARD, padx=9, pady=4)
        self.header.pack(fill="x")
        tk.Frame(self, bg=BORDER_COL, height=1).pack(fill="x")

        title_box = tk.Frame(self.header, bg=BG_SUBCARD)
        title_box.pack(side="left", fill="x", expand=True)
        tk.Label(title_box, text=title, bg=BG_SUBCARD, fg=accent,
                 font=("Segoe UI", 9, "bold")).pack(side="left")
        if subtitle:
            tk.Label(title_box, text=f"  {subtitle}", bg=BG_SUBCARD, fg=TXT_MUTED,
                     font=("Segoe UI", 8)).pack(side="left", pady=(1, 0))

        self.header_right = tk.Frame(self.header, bg=BG_SUBCARD)
        self.header_right.pack(side="right")

        self.body = tk.Frame(self, bg=BG_CARD, padx=9, pady=5)
        self.body.pack(fill="both", expand=True)


class ESP32I2STool(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title(f"{APP_TITLE} {GUI_VERSION}")
        self.geometry("1180x780")
        self.minsize(1020, 660)
        self.configure(bg=BG_APP)
        try:
            ico_path = self.get_resource_path(os.path.join("assets", "app_icon.ico"))
            if os.path.exists(ico_path):
                self.iconbitmap(ico_path)
        except Exception:
            pass

        # Serial & Board State
        self.ser = None
        self.read_thread_running = False
        self.board_chip = "Unknown"
        self.board_tdm = True
        self.board_max_fs = 128
        self.board_apll = True
        self.board_xtal = True
        self.board_psram = 0
        self._suppress_auto = False

        # Independent Hardware Switch States
        self.clk_on = False
        self.tx_tone_on = False
        self.rx_meter_on = False
        self.loopback_on = False
        self.rec_state = "IDLE"

        # WAV Capture State
        self._wav_rx_active = False
        self._wav_sr = 48000
        self._wav_ch = 2
        self._wav_expected_bytes = 0
        self._wav_expected_chunks = 0
        self._wav_chunks = {}
        self._last_wav_path = None
        self._last_wav_samples_l = []
        self._last_wav_samples_r = []
        self._last_wav_sr = 48000

        self.config_data = {}
        self.load_config()

        # ==================== Tk Variables ====================
        self.port_var = tk.StringVar(value=self.config_data.get("last_port", ""))
        self.conn_badge_var = tk.StringVar(value="● Disconnected")
        self.board_pill_var = tk.StringVar(value="Preview Mode (All Formats)")
        self.bus_summary_var = tk.StringVar(value="I2S  |  48 kHz  |  BCLK: 3.072 MHz (64FS)")
        self.footer_var = tk.StringVar(value="Ready — Connect ESP32 / ESP32-S3, configure Bus Clock, and toggle ⚡ I2S CLK ON.")

        # Bus Clock & Format
        self.fmt_var = tk.StringVar(value=FMT_CODE_TO_LABEL["I2S"])
        self.sr_var = tk.StringVar(value="48000")
        self.bclk_combo_var = tk.StringVar(value="")
        self.global_bclk_var = tk.StringVar(value="")
        self.slot_bits_var = tk.StringVar(value="32")
        self.slots_var = tk.StringVar(value="2")
        self.data_bits_var = tk.StringVar(value="16")
        self.mclk_en_var = tk.BooleanVar(value=False)
        self.mclk_mult_var = tk.StringVar(value="AUTO (0)")
        self.clk_src_var = tk.StringVar(value="AUTO")
        self.bclk_inv_var = tk.BooleanVar(value=False)
        self.ws_inv_var = tk.BooleanVar(value=False)

        # Hardware Clock Readouts
        self.hw_bclk_act_var = tk.StringVar(value="--")
        self.hw_bclk_err_var = tk.StringVar(value="--")
        self.hw_mclk_act_var = tk.StringVar(value="--")

        # TX Tone Parameters
        self.wave_var = tk.StringVar(value=WAVE_CODE_TO_LABEL["SINE"])
        self.ch_var = tk.StringVar(value=CH_CODE_TO_LABEL["STEREO"])
        self.freq_l_var = tk.StringVar(value="1000")
        self.freq_r_var = tk.StringVar(value="2000")
        self.amp_db_var = tk.DoubleVar(value=-6.0)
        self.amp_text_var = tk.StringVar(value="-6.0 dBFS")
        self.pattern_var = tk.StringVar(value="55AA")

        # RX Live Meter
        self.rx_slot_l_var = tk.StringVar(value="0")
        self.rx_slot_r_var = tk.StringVar(value="1")
        self.rx_rms_l_var  = tk.StringVar(value="-- dBFS")
        self.rx_pk_l_var   = tk.StringVar(value="--")
        self.rx_dc_l_var   = tk.StringVar(value="--")
        self.rx_freq_l_var = tk.StringVar(value="-- Hz")
        self.rx_hex_l_var  = tk.StringVar(value="0x--------")
        self.rx_rms_r_var  = tk.StringVar(value="-- dBFS")
        self.rx_pk_r_var   = tk.StringVar(value="--")
        self.rx_dc_r_var   = tk.StringVar(value="--")
        self.rx_freq_r_var = tk.StringVar(value="-- Hz")
        self.rx_hex_r_var  = tk.StringVar(value="0x--------")
        self.rx_clip_var   = tk.StringVar(value="OK")
        self.rx_slots_act_var = tk.StringVar(value="Active Slots: --")

        # Parrot & Loopback
        self.parrot_ms_var = tk.StringVar(value="2000")
        self.parrot_gain_var = tk.DoubleVar(value=0.0)
        self.parrot_gain_txt_var = tk.StringVar(value="+0.0 dB")
        self.parrot_status_var = tk.StringVar(value="Idle")

        self.loop_gain_var = tk.DoubleVar(value=-6.0)
        self.loop_gain_txt_var = tk.StringVar(value="-6.0 dB")
        self.loop_ch_var = tk.StringVar(value=LOOP_CODE_TO_LABEL["STEREO"])

        # WAV Recorder
        self.rec_ms_var = tk.StringVar(value="2000")
        self.rec_ch_var = tk.StringVar(value="Stereo (2ch)")
        self.rec_max_var = tk.StringVar(value="Max Stereo @ SR: -- ms")
        self.rec_status_var = tk.StringVar(value="Ready — Requires ⚡ I2S CLK ON (TX auto-mutes during capture)")
        self.rec_progress_var = tk.DoubleVar(value=0.0)

        # GPIO Pins & Wiring
        self.pin_bclk_var = tk.StringVar(value="21")
        self.pin_ws_var   = tk.StringVar(value="22")
        self.pin_dout_var = tk.StringVar(value="27")
        self.pin_din_var  = tk.StringVar(value="34")
        self.pin_mclk_var = tk.StringVar(value="-1")
        self.wiring_board_var = tk.StringVar(value="ESP32")
        self.active_wiring_summary_var = tk.StringVar(value="")
        self._wiring_images = {}

        # Presets & Console
        self.preset_var = tk.StringVar(value="")
        self.manual_cmd_var = tk.StringVar(value="")
        self.log_rx_stat_var = tk.BooleanVar(value=False)

        self._bclk_options_map = {}
        self._global_bclk_map = {}

        self.build_ui()
        self.refresh_ports()
        self.rebuild_bclk_options(keep_current=True)
        self.rebuild_global_bclk_lookup()
        self.update_target_preview()
        self.update_timing_diagram()
        self.update_wiring_view()
        self.update_all_switch_buttons()
        self.draw_rx_vu_meters(-96.0, -96.0, -96.0, -96.0)
        self.draw_wav_plots()

        self.protocol("WM_DELETE_WINDOW", self.on_close)

    def get_resource_path(self, rel_path: str) -> str:
        if getattr(sys, "frozen", False) and hasattr(sys, "_MEIPASS"):
            return os.path.join(sys._MEIPASS, rel_path)
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), rel_path)

    # ==================== Config ====================
    DEFAULT_PRESETS = {
        "STD I2S | 48kHz | 64FS (3.072 MHz)": {
            "fmt": "I2S", "sr": 48000, "slots": 2, "slot_bits": 32, "data_bits": 16,
            "mclk_en": False, "mclk_mult": 0, "clk_src": "AUTO",
            "bclk_inv": False, "ws_inv": False, "wave": "SINE",
            "freq_l": 1000, "freq_r": 2000, "amp_db": -6.0,
            "ch_mode": "STEREO", "pattern": "55AA",
        },
        "STD I2S | 48kHz | 32FS (1.536 MHz)": {
            "fmt": "I2S", "sr": 48000, "slots": 2, "slot_bits": 16, "data_bits": 16,
            "mclk_en": False, "mclk_mult": 0, "clk_src": "AUTO",
            "bclk_inv": False, "ws_inv": False, "wave": "SINE",
            "freq_l": 1000, "freq_r": 2000, "amp_db": -6.0,
            "ch_mode": "STEREO", "pattern": "55AA",
        },
        "STD I2S | 48kHz | 48FS 24-bit (2.304 MHz)": {
            "fmt": "I2S", "sr": 48000, "slots": 2, "slot_bits": 24, "data_bits": 24,
            "mclk_en": False, "mclk_mult": 384, "clk_src": "AUTO",
            "bclk_inv": False, "ws_inv": False, "wave": "SINE",
            "freq_l": 1000, "freq_r": 2000, "amp_db": -6.0,
            "ch_mode": "STEREO", "pattern": "55AA",
        },
        "PCM-A | 16kHz | 64FS (1.024 MHz)": {
            "fmt": "PCM_A", "sr": 16000, "slots": 2, "slot_bits": 32, "data_bits": 16,
            "mclk_en": False, "mclk_mult": 0, "clk_src": "AUTO",
            "bclk_inv": False, "ws_inv": False, "wave": "SINE",
            "freq_l": 1000, "freq_r": 2000, "amp_db": -6.0,
            "ch_mode": "STEREO", "pattern": "55AA",
        },
        "PCM-A | 8kHz | 32FS (256 kHz)": {
            "fmt": "PCM_A", "sr": 8000, "slots": 2, "slot_bits": 16, "data_bits": 16,
            "mclk_en": False, "mclk_mult": 0, "clk_src": "AUTO",
            "bclk_inv": False, "ws_inv": False, "wave": "SINE",
            "freq_l": 1000, "freq_r": 2000, "amp_db": -6.0,
            "ch_mode": "STEREO", "pattern": "55AA",
        },
        "PCM-A | 16kHz | 128FS (2.048 MHz) [TDM/S3]": {
            "fmt": "PCM_A", "sr": 16000, "slots": 8, "slot_bits": 16, "data_bits": 16,
            "mclk_en": False, "mclk_mult": 0, "clk_src": "AUTO",
            "bclk_inv": False, "ws_inv": False, "wave": "SINE",
            "freq_l": 1000, "freq_r": 2000, "amp_db": -6.0,
            "ch_mode": "STEREO", "pattern": "55AA",
        },
        "PCM-A | 8kHz | 128FS (1.024 MHz) [TDM/S3]": {
            "fmt": "PCM_A", "sr": 8000, "slots": 4, "slot_bits": 32, "data_bits": 16,
            "mclk_en": False, "mclk_mult": 0, "clk_src": "AUTO",
            "bclk_inv": False, "ws_inv": False, "wave": "SINE",
            "freq_l": 1000, "freq_r": 2000, "amp_db": -6.0,
            "ch_mode": "STEREO", "pattern": "55AA",
        },
        "PCM-A | 48kHz | 128FS (6.144 MHz) [TDM/S3]": {
            "fmt": "PCM_A", "sr": 48000, "slots": 4, "slot_bits": 32, "data_bits": 24,
            "mclk_en": False, "mclk_mult": 0, "clk_src": "AUTO",
            "bclk_inv": False, "ws_inv": False, "wave": "SINE",
            "freq_l": 1000, "freq_r": 2000, "amp_db": -6.0,
            "ch_mode": "STEREO", "pattern": "55AA",
        },
        "Left-Justified | 48kHz | 64FS (3.072 MHz)": {
            "fmt": "LJ", "sr": 48000, "slots": 2, "slot_bits": 32, "data_bits": 24,
            "mclk_en": False, "mclk_mult": 0, "clk_src": "AUTO",
            "bclk_inv": False, "ws_inv": False, "wave": "SINE",
            "freq_l": 1000, "freq_r": 2000, "amp_db": -6.0,
            "ch_mode": "STEREO", "pattern": "55AA",
        },
        "Right-Justified | 48kHz | 64FS 16-in-32": {
            "fmt": "RJ", "sr": 48000, "slots": 2, "slot_bits": 32, "data_bits": 16,
            "mclk_en": False, "mclk_mult": 0, "clk_src": "AUTO",
            "bclk_inv": False, "ws_inv": False, "wave": "PATTERN",
            "freq_l": 1000, "freq_r": 2000, "amp_db": -6.0,
            "ch_mode": "STEREO", "pattern": "55AA",
        },
    }

    def load_config(self):
        base_dir = os.path.dirname(sys.executable) if getattr(sys, "frozen", False) else os.path.dirname(os.path.abspath(__file__))
        self.config_path = os.path.join(base_dir, "config.json")
        created_new = not os.path.exists(self.config_path)
        if not created_new:
            try:
                with open(self.config_path, "r", encoding="utf-8") as f:
                    self.config_data = json.load(f)
            except Exception:
                self.config_data = {}
                created_new = True
        if "presets" not in self.config_data or not self.config_data["presets"]:
            self.config_data["presets"] = {k: dict(v) for k, v in self.DEFAULT_PRESETS.items()}
            created_new = True
        if created_new:
            self.config_data.setdefault("last_port", "")
            try:
                with open(self.config_path, "w", encoding="utf-8") as f:
                    json.dump(self.config_data, f, indent=2, ensure_ascii=False)
            except Exception:
                pass

    def save_config(self):
        self.config_data["last_port"] = self.port_var.get()
        try:
            with open(self.config_path, "w", encoding="utf-8") as f:
                json.dump(self.config_data, f, indent=2, ensure_ascii=False)
        except Exception:
            pass

    # ==================== Top-Level UI Layout ====================
    def build_ui(self):
        style = ttk.Style(self)
        if "clam" in style.theme_names():
            style.theme_use("clam")
        style.configure("TNotebook", background=BG_APP, borderwidth=0)
        style.configure("TNotebook.Tab", padding=(14, 7), font=("Segoe UI", 9, "bold"),
                        background="#dce3ec", foreground="#334155")
        style.map("TNotebook.Tab",
                  background=[("selected", BG_CARD)],
                  foreground=[("selected", "#0f172a")])
        style.configure("TCombobox", padding=3)
        style.configure("TCheckbutton", background=BG_CARD, foreground=TXT_MAIN)

        # ==================== 1. PERSISTENT TOP MASTER HEADER ====================
        header = tk.Frame(self, bg=BG_HEADER, padx=12, pady=8)
        header.pack(fill="x")

        # Left: Serial Connection
        left_h = tk.Frame(header, bg=BG_HEADER)
        left_h.pack(side="left")

        tk.Label(left_h, text="PORT", bg=BG_HEADER, fg="#94a3b8", font=("Segoe UI", 8, "bold")).pack(side="left", padx=(0, 4))
        self.port_cb = ttk.Combobox(left_h, textvariable=self.port_var, state="readonly", width=9)
        self.port_cb.pack(side="left", padx=(0, 4))

        tk.Button(left_h, text="↻", width=3, bg="#25364d", fg="white", relief="flat", cursor="hand2",
                  activebackground="#334a68", activeforeground="white",
                  command=self.refresh_ports).pack(side="left", padx=(0, 4))

        self.btn_connect = tk.Button(left_h, text="Connect", width=10, bg="#2563eb", fg="white",
                                     font=("Segoe UI", 9, "bold"), relief="flat", cursor="hand2",
                                     activebackground="#1d4ed8", activeforeground="white",
                                     command=self.toggle_connection)
        self.btn_connect.pack(side="left", padx=(0, 10))

        self.lbl_conn_badge = tk.Label(left_h, textvariable=self.conn_badge_var, bg=BG_HEADER,
                                       fg="#f87171", font=("Segoe UI", 9, "bold"))
        self.lbl_conn_badge.pack(side="left", padx=(0, 10))

        tk.Label(left_h, textvariable=self.board_pill_var, bg="#1e344f", fg="#bae6fd",
                 font=("Consolas", 8, "bold"), padx=8, pady=3).pack(side="left")

        # Right: Master I2S CLK Switch (ONLY controls BCLK/WS/MCLK!)
        right_h = tk.Frame(header, bg=BG_HEADER)
        right_h.pack(side="right")

        clk_box = tk.Frame(right_h, bg="#1b2e46", padx=8, pady=3, highlightbackground="#38bdf8", highlightthickness=1)
        clk_box.pack(side="right")

        tk.Label(clk_box, text="BUS CLK (BCLK/WS)", bg="#1b2e46", fg="#cbd5e1",
                 font=("Segoe UI", 8, "bold")).pack(side="left", padx=(0, 8))

        self.btn_clk_master = tk.Button(
            clk_box, text="⚡ I2S CLK : OFF", width=15,
            bg=BTN_OFF_BG, fg="white", font=("Segoe UI", 10, "bold"),
            relief="flat", cursor="hand2", pady=2,
            command=self.toggle_i2s_clk
        )
        self.btn_clk_master.pack(side="left")

        # Center: Live Bus Summary Pill (always visible on every tab)
        tk.Label(header, textvariable=self.bus_summary_var, bg="#0f1b2b", fg="#7dd3fc",
                 font=("Consolas", 9, "bold"), padx=12, pady=4).pack(side="right", padx=12)

        # ==================== 2. PERSISTENT FOOTER STATUS BAR (Pack BEFORE notebook so NEVER clipped!) ====================
        footer_wrap = tk.Frame(self, bg="#cbd5e1")
        footer_wrap.pack(fill="x", side="bottom")
        tk.Frame(footer_wrap, bg="#cbd5e1", height=1).pack(fill="x")
        footer = tk.Frame(footer_wrap, bg="#dfe6ef", padx=12, pady=6)
        footer.pack(fill="x")

        tk.Label(footer, text=f"{GUI_VERSION} | Independent Switch Engine", bg="#dfe6ef", fg="#64748b",
                 font=("Segoe UI", 8)).pack(side="right", padx=(10, 0))
        self.lbl_footer = tk.Label(footer, textvariable=self.footer_var, bg="#dfe6ef", fg="#1e293b",
                                   font=("Segoe UI", 9), anchor="w")
        self.lbl_footer.pack(side="left", fill="x", expand=True)

        # ==================== 3. CLEAN 4-TAB NOTEBOOK ====================
        self.notebook = ttk.Notebook(self)
        self.notebook.pack(fill="both", expand=True, padx=10, pady=(8, 4))

        self.tab_work   = tk.Frame(self.notebook, bg=BG_APP)
        self.tab_wav    = tk.Frame(self.notebook, bg=BG_APP)
        self.tab_wiring = tk.Frame(self.notebook, bg=BG_APP)
        self.tab_log    = tk.Frame(self.notebook, bg=BG_APP)

        self.notebook.add(self.tab_work,   text="  🎛️ Control Workbench (主控台)  ")
        self.notebook.add(self.tab_wav,    text="  📊 WAV Recorder & FFT (錄音頻譜)  ")
        self.notebook.add(self.tab_wiring, text="  🔌 Wiring & GPIO Pins (接線與腳位)  ")
        self.notebook.add(self.tab_log,    text="  💻 Serial Console (指令紀錄)  ")

        self.build_workbench_tab(self.tab_work)
        self.build_wav_tab(self.tab_wav)
        self.build_wiring_tab(self.tab_wiring)
        self.build_console_tab(self.tab_log)

    # ==================== TAB 1: WORKBENCH ====================
    def build_workbench_tab(self, parent):
        grid = tk.Frame(parent, bg=BG_APP, padx=6, pady=6)
        grid.pack(fill="both", expand=True)
        grid.columnconfigure(0, weight=46)
        grid.columnconfigure(1, weight=54)
        grid.rowconfigure(0, weight=1)

        left = tk.Frame(grid, bg=BG_APP)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 6))

        right = tk.Frame(grid, bg=BG_APP)
        right.grid(row=0, column=1, sticky="nsew", padx=(6, 0))

        # --- LEFT: Preset Bar + Bus Clock & Format Card + Timing Diagram ---
        preset_card = tk.Frame(left, bg=BG_CARD, highlightbackground=BORDER_COL, highlightthickness=1, padx=8, pady=6)
        preset_card.pack(fill="x", pady=(0, 8))
        tk.Label(preset_card, text="Preset:", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 9, "bold")).pack(side="left", padx=(0, 6))
        self.preset_cb = ttk.Combobox(preset_card, textvariable=self.preset_var, state="readonly")
        self.preset_cb.pack(side="left", fill="x", expand=True, padx=(0, 4))
        self.refresh_preset_list()
        ttk.Button(preset_card, text="Load", width=6, command=self.load_selected_preset).pack(side="left", padx=2)
        ttk.Button(preset_card, text="Save", width=6, command=self.save_current_as_preset).pack(side="left", padx=2)
        ttk.Button(preset_card, text="Del",  width=5, command=self.delete_selected_preset).pack(side="left", padx=2)

        bus_card = Card(left, "I2S Bus Clock & Format", "(即時生效，TX/RX 共用)")
        bus_card.pack(fill="x", pady=(0, 8))
        b = bus_card.body

        # Format row
        r0 = tk.Frame(b, bg=BG_CARD)
        r0.pack(fill="x", pady=2)
        tk.Label(r0, text="Format:", width=10, anchor="e", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 9)).pack(side="left", padx=(0, 6))
        self.fmt_cb = ttk.Combobox(r0, textvariable=self.fmt_var, state="readonly",
                                   values=[l for _, l, _ in FORMATS], width=22)
        self.fmt_cb.pack(side="left")
        self.fmt_cb.bind("<<ComboboxSelected>>", self.on_bus_param_changed)
        self.lbl_fmt_desc = tk.Label(r0, text="", bg=BG_CARD, fg="#2563eb", font=("Segoe UI", 8, "italic"))
        self.lbl_fmt_desc.pack(side="left", padx=8)

        # Sample Rate row
        r1 = tk.Frame(b, bg=BG_CARD)
        r1.pack(fill="x", pady=(6, 2))
        tk.Label(r1, text="Sample Rate:", width=10, anchor="e", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 9)).pack(side="left", padx=(0, 6))
        self.sr_cb = ttk.Combobox(r1, textvariable=self.sr_var, width=8, values=[str(r) for r in ALL_SAMPLE_RATES])
        self.sr_cb.pack(side="left")
        self.sr_cb.bind("<<ComboboxSelected>>", self.on_sr_changed)
        self.sr_cb.bind("<Return>", self.on_sr_changed)
        tk.Label(r1, text="Hz", bg=BG_CARD, fg=TXT_MUTED).pack(side="left", padx=(2, 6))
        for sr in QUICK_SAMPLE_RATES:
            tk.Button(r1, text=f"{sr // 1000}k", width=4, bg="#e2e8f0", fg="#0f172a", relief="flat",
                      font=("Segoe UI", 8, "bold"), cursor="hand2",
                      activebackground="#cbd5e1",
                      command=lambda r=sr: self.set_sample_rate(r)).pack(side="left", padx=1)

        # BCLK at SR row
        r2 = tk.Frame(b, bg=BG_CARD)
        r2.pack(fill="x", pady=(6, 2))
        tk.Label(r2, text="BCLK (at SR):", width=10, anchor="e", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 9, "bold")).pack(side="left", padx=(0, 6))
        self.bclk_cb = ttk.Combobox(r2, textvariable=self.bclk_combo_var, state="readonly")
        self.bclk_cb.pack(side="left", fill="x", expand=True)
        self.bclk_cb.bind("<<ComboboxSelected>>", self.on_bclk_combo_selected)

        # Quick BCLK jump row
        r3 = tk.Frame(b, bg=BG_CARD)
        r3.pack(fill="x", pady=(3, 4))
        tk.Label(r3, text="Quick BCLK:", width=10, anchor="e", bg=BG_CARD, fg=TXT_MUTED, font=("Segoe UI", 8)).pack(side="left", padx=(0, 6))
        self.global_bclk_cb = ttk.Combobox(r3, textvariable=self.global_bclk_var, state="readonly")
        self.global_bclk_cb.pack(side="left", fill="x", expand=True)
        self.global_bclk_cb.bind("<<ComboboxSelected>>", self.on_global_bclk_selected)

        # Frame details row
        r4 = tk.Frame(b, bg=BG_CARD)
        r4.pack(fill="x", pady=4)
        tk.Label(r4, text="Slot Bits:", width=10, anchor="e", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 8)).pack(side="left", padx=(0, 6))
        self.slot_bits_cb = ttk.Combobox(r4, textvariable=self.slot_bits_var, state="readonly", values=["8", "16", "24", "32"], width=4)
        self.slot_bits_cb.pack(side="left")
        self.slot_bits_cb.bind("<<ComboboxSelected>>", self.on_frame_detail_changed)

        tk.Label(r4, text="Slots:", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 8)).pack(side="left", padx=(8, 3))
        self.slots_cb = ttk.Combobox(r4, textvariable=self.slots_var, state="readonly", values=["2", "4", "6", "8", "12", "16"], width=4)
        self.slots_cb.pack(side="left")
        self.slots_cb.bind("<<ComboboxSelected>>", self.on_frame_detail_changed)

        tk.Label(r4, text="Data Bits:", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 8)).pack(side="left", padx=(8, 3))
        self.data_bits_cb = ttk.Combobox(r4, textvariable=self.data_bits_var, state="readonly", values=["8", "16", "24", "32"], width=4)
        self.data_bits_cb.pack(side="left")
        self.data_bits_cb.bind("<<ComboboxSelected>>", self.on_bus_param_changed)

        ttk.Checkbutton(r4, text="BCLK Inv", variable=self.bclk_inv_var, command=self.on_bus_param_changed).pack(side="left", padx=(10, 4))
        ttk.Checkbutton(r4, text="WS Inv",   variable=self.ws_inv_var,   command=self.on_bus_param_changed).pack(side="left")

        # Clock src & MCLK row
        r5 = tk.Frame(b, bg=BG_CARD)
        r5.pack(fill="x", pady=(2, 6))
        tk.Label(r5, text="Clock Src:", width=10, anchor="e", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 8)).pack(side="left", padx=(0, 6))
        self.clk_src_cb = ttk.Combobox(r5, textvariable=self.clk_src_var, state="readonly", values=CLK_SOURCES, width=6)
        self.clk_src_cb.pack(side="left")
        self.clk_src_cb.bind("<<ComboboxSelected>>", self.on_bus_param_changed)

        ttk.Checkbutton(r5, text="MCLK Out", variable=self.mclk_en_var, command=self.on_bus_param_changed).pack(side="left", padx=(10, 4))
        self.mclk_mult_cb = ttk.Combobox(r5, textvariable=self.mclk_mult_var, state="readonly", values=MCLK_MULTIPLES, width=9)
        self.mclk_mult_cb.pack(side="left")
        self.mclk_mult_cb.bind("<<ComboboxSelected>>", self.on_bus_param_changed)

        # Live HW Clock Readout Strip
        hw_strip = tk.Frame(b, bg="#f1f5f9", padx=8, pady=5, highlightbackground="#cbd5e1", highlightthickness=1)
        hw_strip.pack(fill="x")
        tk.Label(hw_strip, text="Actual BCLK:", bg="#f1f5f9", fg=TXT_MUTED, font=("Segoe UI", 8)).pack(side="left")
        tk.Label(hw_strip, textvariable=self.hw_bclk_act_var, bg="#f1f5f9", fg="#15803d", font=("Consolas", 10, "bold")).pack(side="left", padx=(3, 10))
        tk.Label(hw_strip, textvariable=self.hw_bclk_err_var, bg="#f1f5f9", fg="#475569", font=("Consolas", 8)).pack(side="left", padx=(0, 12))
        tk.Label(hw_strip, text="MCLK:", bg="#f1f5f9", fg=TXT_MUTED, font=("Segoe UI", 8)).pack(side="left")
        tk.Label(hw_strip, textvariable=self.hw_mclk_act_var, bg="#f1f5f9", fg=TXT_MAIN, font=("Consolas", 8, "bold")).pack(side="left", padx=(3, 0))

        # Timing Diagram Card
        td_card = Card(left, "Timing Diagram Preview", "(Logic Analyzer 預覽)")
        td_card.pack(fill="both", expand=True)
        self.timing_canvas = tk.Canvas(td_card.body, height=122, bg="#0f172a", highlightthickness=0)
        self.timing_canvas.pack(fill="both", expand=True)
        self.timing_canvas.bind("<Configure>", lambda e: self.update_timing_diagram())

        # ==================== RIGHT COLUMN: 4 INDEPENDENT FUNCTION CARDS ====================

        # 1. TX Tone Generator Card
        c_tx = Card(right, "🔊 TX Tone Generator", "(下行測試音 → DUT DIN)", accent="#1d4ed8")
        c_tx.pack(fill="x", pady=(0, 5))
        self.btn_tx_switch = tk.Button(
            c_tx.header_right, text="OFF", width=11, bg=BTN_OFF_BG, fg="white",
            font=("Segoe UI", 9, "bold"), relief="flat", cursor="hand2",
            command=self.toggle_tx_tone
        )
        self.btn_tx_switch.pack()
        txb = c_tx.body

        tr0 = tk.Frame(txb, bg=BG_CARD)
        tr0.pack(fill="x", pady=2)
        tk.Label(tr0, text="Wave:", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 8)).pack(side="left")
        self.wave_cb = ttk.Combobox(tr0, textvariable=self.wave_var, state="readonly", values=[l for _, l in WAVEFORMS], width=15)
        self.wave_cb.pack(side="left", padx=(4, 10))
        self.wave_cb.bind("<<ComboboxSelected>>", self.on_signal_param_changed)

        tk.Label(tr0, text="Channel:", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 8)).pack(side="left")
        self.ch_cb = ttk.Combobox(tr0, textvariable=self.ch_var, state="readonly", values=[l for _, l in CHANNEL_MODES], width=20)
        self.ch_cb.pack(side="left", fill="x", expand=True, padx=(4, 0))
        self.ch_cb.bind("<<ComboboxSelected>>", self.on_signal_param_changed)

        tr1 = tk.Frame(txb, bg=BG_CARD)
        tr1.pack(fill="x", pady=(5, 2))
        tk.Label(tr1, text="Freq L:", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 8)).pack(side="left")
        e_fl = ttk.Entry(tr1, textvariable=self.freq_l_var, width=7)
        e_fl.pack(side="left", padx=(3, 6))
        e_fl.bind("<Return>", self.on_signal_param_changed)
        e_fl.bind("<FocusOut>", self.on_signal_param_changed)

        tk.Label(tr1, text="R:", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 8)).pack(side="left")
        e_fr = ttk.Entry(tr1, textvariable=self.freq_r_var, width=7)
        e_fr.pack(side="left", padx=(3, 8))
        e_fr.bind("<Return>", self.on_signal_param_changed)
        e_fr.bind("<FocusOut>", self.on_signal_param_changed)

        for hz in QUICK_TONE_FREQS:
            lbl = f"{hz // 1000}k" if hz >= 1000 and hz % 1000 == 0 else str(hz)
            tk.Button(tr1, text=lbl, width=4, bg="#e2e8f0", fg="#0f172a", relief="flat",
                      font=("Segoe UI", 8, "bold"), cursor="hand2",
                      command=lambda f=hz: self.set_tone_freq(f)).pack(side="left", padx=1)

        tr2 = tk.Frame(txb, bg=BG_CARD)
        tr2.pack(fill="x", pady=(5, 0))
        tk.Label(tr2, text="Level:", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 8)).pack(side="left")
        amp_sc = ttk.Scale(tr2, from_=-60.0, to=0.0, variable=self.amp_db_var,
                           command=lambda v: self.amp_text_var.set(f"{float(v):.1f} dBFS"))
        amp_sc.pack(side="left", fill="x", expand=True, padx=6)
        amp_sc.bind("<ButtonRelease-1>", self.on_signal_param_changed)
        tk.Label(tr2, textvariable=self.amp_text_var, width=10, bg=BG_CARD, fg="#1d4ed8", font=("Consolas", 9, "bold")).pack(side="left")

        tk.Label(tr2, text="Hex:", bg=BG_CARD, fg=TXT_MUTED, font=("Segoe UI", 8)).pack(side="left", padx=(8, 2))
        e_pat = ttk.Entry(tr2, textvariable=self.pattern_var, width=8)
        e_pat.pack(side="left")
        e_pat.bind("<Return>", self.on_signal_param_changed)
        e_pat.bind("<FocusOut>", self.on_signal_param_changed)

        # 2. RX Uplink Live Meter Card
        c_rx = Card(right, "🎙️ RX Uplink Live Meter", "(上行 Mic 實時量測，可與 TX 同時開)", accent="#0f766e")
        c_rx.pack(fill="x", pady=(0, 5))
        self.btn_rx_switch = tk.Button(
            c_rx.header_right, text="OFF", width=11, bg=BTN_OFF_BG, fg="white",
            font=("Segoe UI", 9, "bold"), relief="flat", cursor="hand2",
            command=self.toggle_rx_meter
        )
        self.btn_rx_switch.pack()
        rxb = c_rx.body

        rx_top = tk.Frame(rxb, bg=BG_CARD)
        rx_top.pack(fill="x", pady=(0, 4))
        tk.Label(rx_top, text="Monitor Slots  L:", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 8)).pack(side="left")
        self.rx_slot_l_cb = ttk.Combobox(rx_top, textvariable=self.rx_slot_l_var, state="readonly", values=["0", "1"], width=3)
        self.rx_slot_l_cb.pack(side="left", padx=(3, 6))
        self.rx_slot_l_cb.bind("<<ComboboxSelected>>", lambda e: self.apply_rx_params())

        tk.Label(rx_top, text="R:", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 8)).pack(side="left")
        self.rx_slot_r_cb = ttk.Combobox(rx_top, textvariable=self.rx_slot_r_var, state="readonly", values=["0", "1"], width=3)
        self.rx_slot_r_cb.pack(side="left", padx=(3, 10))
        self.rx_slot_r_cb.bind("<<ComboboxSelected>>", lambda e: self.apply_rx_params())

        tk.Label(rx_top, textvariable=self.rx_slots_act_var, bg=BG_CARD, fg=TXT_MUTED, font=("Consolas", 8)).pack(side="left")

        self.lbl_clip = tk.Label(rx_top, textvariable=self.rx_clip_var, width=6, bg="#16a34a", fg="white", font=("Consolas", 8, "bold"))
        self.lbl_clip.pack(side="right")

        self.vu_canvas = tk.Canvas(rxb, height=52, bg="#0f172a", highlightthickness=0)
        self.vu_canvas.pack(fill="x", pady=(0, 3))
        self.vu_canvas.bind("<Configure>", lambda e: self.draw_rx_vu_meters(-96.0, -96.0, -96.0, -96.0))

        tbl = tk.Frame(rxb, bg="#f8fafc", padx=5, pady=3, highlightbackground="#e2e8f0", highlightthickness=1)
        tbl.pack(fill="x")
        for ci, htxt in enumerate(["Ch", "RMS", "Peak", "DC", "FFT Freq", "Raw Hex"]):
            tk.Label(tbl, text=htxt, bg="#f8fafc", fg=TXT_MUTED, font=("Segoe UI", 8, "bold")).grid(row=0, column=ci, padx=5, sticky="w")
        for r_i, (lbl_t, col_t, v_rms, v_pk, v_dc, v_fr, v_hx) in enumerate([
            ("Slot L", "#15803d", self.rx_rms_l_var, self.rx_pk_l_var, self.rx_dc_l_var, self.rx_freq_l_var, self.rx_hex_l_var),
            ("Slot R", "#0369a1", self.rx_rms_r_var, self.rx_pk_r_var, self.rx_dc_r_var, self.rx_freq_r_var, self.rx_hex_r_var),
        ], start=1):
            tk.Label(tbl, text=lbl_t, bg="#f8fafc", fg=col_t, font=("Consolas", 9, "bold")).grid(row=r_i, column=0, padx=5, sticky="w")
            tk.Label(tbl, textvariable=v_rms, bg="#f8fafc", fg=TXT_MAIN, font=("Consolas", 9, "bold")).grid(row=r_i, column=1, padx=5, sticky="w")
            tk.Label(tbl, textvariable=v_pk,  bg="#f8fafc", fg=TXT_MAIN, font=("Consolas", 9)).grid(row=r_i, column=2, padx=5, sticky="w")
            tk.Label(tbl, textvariable=v_dc,  bg="#f8fafc", fg=TXT_MUTED, font=("Consolas", 8)).grid(row=r_i, column=3, padx=5, sticky="w")
            tk.Label(tbl, textvariable=v_fr,  bg="#f8fafc", fg="#1d4ed8", font=("Consolas", 9, "bold")).grid(row=r_i, column=4, padx=5, sticky="w")
            tk.Label(tbl, textvariable=v_hx,  bg="#f8fafc", fg=TXT_MAIN, font=("Consolas", 8)).grid(row=r_i, column=5, padx=5, sticky="w")

        # 3. Parrot Mode Card (Zero Echo Rec->Play)
        c_par = Card(right, "🦜 Parrot Mode (鸚鵡模式)", "(先靜音錄音 → 播回 DUT，零 Echo)", accent="#7c3aed")
        c_par.pack(fill="x", pady=(0, 5))
        tk.Label(c_par.header_right, textvariable=self.parrot_status_var, bg=BG_SUBCARD, fg="#7c3aed",
                 font=("Segoe UI", 8, "bold")).pack(side="left", padx=(0, 8))
        self.btn_parrot_run = tk.Button(
            c_par.header_right, text="▶ Run Parrot", width=11, bg="#7c3aed", fg="white",
            font=("Segoe UI", 9, "bold"), relief="flat", cursor="hand2",
            command=self.toggle_parrot
        )
        self.btn_parrot_run.pack(side="left")
        pb = c_par.body

        pr = tk.Frame(pb, bg=BG_CARD)
        pr.pack(fill="x")
        tk.Label(pr, text="Duration (ms):", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 8)).pack(side="left")
        ttk.Combobox(pr, textvariable=self.parrot_ms_var, values=["1000", "2000", "3000", "4000"], width=6).pack(side="left", padx=(4, 10))
        tk.Label(pr, text="Gain:", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 8)).pack(side="left")
        ps = ttk.Scale(pr, from_=-24.0, to=12.0, variable=self.parrot_gain_var,
                       command=lambda v: self.parrot_gain_txt_var.set(f"{float(v):+.1f} dB"))
        ps.pack(side="left", fill="x", expand=True, padx=6)
        ps.bind("<ButtonRelease-1>", lambda e: self.apply_rx_params())
        tk.Label(pr, textvariable=self.parrot_gain_txt_var, width=8, bg=BG_CARD, fg="#7c3aed", font=("Consolas", 9, "bold")).pack(side="left")
        ttk.Button(pr, text="↻ Replay", width=8, command=self.replay_parrot).pack(side="right", padx=(6, 0))

        # 4. Live Loopback Card (Headphone Only)
        c_lb = Card(right, "🎧 Live Loopback (即時直通)", "⚠️ 僅限耳機/隔音，接喇叭會嘯叫", accent="#c2410c")
        c_lb.pack(fill="x", pady=(0, 5))
        self.btn_loop_switch = tk.Button(
            c_lb.header_right, text="OFF", width=11, bg=BTN_OFF_BG, fg="white",
            font=("Segoe UI", 9, "bold"), relief="flat", cursor="hand2",
            command=self.toggle_loopback
        )
        self.btn_loop_switch.pack()
        lbb = c_lb.body

        lr = tk.Frame(lbb, bg=BG_CARD)
        lr.pack(fill="x")
        tk.Label(lr, text="Route:", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 8)).pack(side="left")
        lcb = ttk.Combobox(lr, textvariable=self.loop_ch_var, state="readonly", values=[l for _, l in LOOP_CH_MODES], width=22)
        lcb.pack(side="left", padx=(4, 10))
        lcb.bind("<<ComboboxSelected>>", lambda e: self.apply_rx_params())

        tk.Label(lr, text="Gain:", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 8)).pack(side="left")
        ls = ttk.Scale(lr, from_=-24.0, to=12.0, variable=self.loop_gain_var,
                       command=lambda v: self.loop_gain_txt_var.set(f"{float(v):+.1f} dB"))
        ls.pack(side="left", fill="x", expand=True, padx=6)
        ls.bind("<ButtonRelease-1>", lambda e: self.apply_rx_params())
        tk.Label(lr, textvariable=self.loop_gain_txt_var, width=8, bg=BG_CARD, fg="#c2410c", font=("Consolas", 9, "bold")).pack(side="left")

        # Quick jump strip to WAV Recorder Tab
        jump_row = tk.Frame(right, bg=BG_APP)
        jump_row.pack(fill="x", pady=(1, 0))
        tk.Button(jump_row, text="📊 前往 WAV 錄音、波形與 FFT 頻譜分析分頁 →",
                  bg="#0f172a", fg="#e2e8f0", font=("Segoe UI", 9, "bold"), relief="flat",
                  pady=4, cursor="hand2", activebackground="#1e293b", activeforeground="white",
                  command=lambda: self.notebook.select(self.tab_wav)).pack(fill="x")

    # ==================== TAB 2: WAV RECORDER & FFT ANALYZER ====================
    def build_wav_tab(self, parent):
        wrap = tk.Frame(parent, bg=BG_APP, padx=8, pady=8)
        wrap.pack(fill="both", expand=True)

        # Control Card
        c_rec = Card(wrap, "📊 WAV Recorder & PC Playback", "(錄音期間自動靜音 TX，100% 零回音)", accent="#b91c1c")
        c_rec.pack(fill="x", pady=(0, 8))

        self.btn_rec_wav = tk.Button(
            c_rec.header_right, text="● Record & Fetch WAV", width=20,
            bg=BTN_ON_RED, fg="white", font=("Segoe UI", 9, "bold"), relief="flat", cursor="hand2",
            command=self.toggle_wav_record
        )
        self.btn_rec_wav.pack()

        rb = c_rec.body
        r1 = tk.Frame(rb, bg=BG_CARD)
        r1.pack(fill="x", pady=(0, 6))

        tk.Label(r1, text="Duration (ms):", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 9)).pack(side="left")
        ttk.Combobox(r1, textvariable=self.rec_ms_var, values=["500", "1000", "2000", "3000", "5000"], width=7).pack(side="left", padx=(4, 12))

        tk.Label(r1, text="Channels:", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 9)).pack(side="left")
        ttk.Combobox(r1, textvariable=self.rec_ch_var, state="readonly",
                     values=["Stereo (2ch)", "Mono Slot-L (1ch)"], width=16).pack(side="left", padx=(4, 14))

        tk.Button(r1, text="▶ Play on PC", bg="#16a34a", fg="white", font=("Segoe UI", 9, "bold"),
                  relief="flat", padx=10, cursor="hand2", command=self.play_wav_on_pc).pack(side="left", padx=3)
        tk.Button(r1, text="■ Stop PC", bg="#64748b", fg="white", font=("Segoe UI", 9, "bold"),
                  relief="flat", padx=10, cursor="hand2", command=self.stop_wav_on_pc).pack(side="left", padx=3)
        ttk.Button(r1, text="💾 Save WAV As...", command=self.save_wav_as).pack(side="left", padx=4)
        ttk.Button(r1, text="↻ Re-Fetch", command=self.request_wav_dump).pack(side="left", padx=2)

        tk.Label(r1, textvariable=self.rec_max_var, bg=BG_CARD, fg=TXT_MUTED, font=("Consolas", 8)).pack(side="right")

        r2 = tk.Frame(rb, bg=BG_CARD)
        r2.pack(fill="x")
        ttk.Progressbar(r2, variable=self.rec_progress_var, maximum=100.0).pack(side="left", fill="x", expand=True, padx=(0, 10))
        tk.Label(r2, textvariable=self.rec_status_var, bg=BG_CARD, fg="#1d4ed8", font=("Segoe UI", 8, "bold")).pack(side="right")

        # Spacious Plot Card
        c_plot = Card(wrap, "Time-Domain Waveform & 1024-pt FFT Spectrum", "(Green=Slot L, Cyan=Slot R)")
        c_plot.pack(fill="both", expand=True)
        self.wav_canvas = tk.Canvas(c_plot.body, bg="#0b1219", highlightthickness=0)
        self.wav_canvas.pack(fill="both", expand=True)
        self.wav_canvas.bind("<Configure>", lambda e: self.draw_wav_plots())

    # ==================== TAB 3: WIRING DIAGRAM & GPIO PINS ====================
    def build_wiring_tab(self, parent):
        wrap = tk.Frame(parent, bg=BG_APP, padx=8, pady=8)
        wrap.pack(fill="both", expand=True)

        # Pin Editor Card at top
        c_pin = Card(wrap, "ESP32 Full-Duplex GPIO Pin Assignment", "(-1 = Unused / Disable RX)")
        c_pin.pack(fill="x", pady=(0, 8))
        pb = c_pin.body

        r_pin = tk.Frame(pb, bg=BG_CARD)
        r_pin.pack(fill="x")
        for lbl, var in [("BCLK:", self.pin_bclk_var), ("WS (LRCK):", self.pin_ws_var),
                         ("DOUT (TX):", self.pin_dout_var), ("DIN (RX Mic):", self.pin_din_var),
                         ("MCLK:", self.pin_mclk_var)]:
            tk.Label(r_pin, text=lbl, bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 9, "bold")).pack(side="left", padx=(6, 3))
            ttk.Entry(r_pin, textvariable=var, width=5).pack(side="left", padx=(0, 8))

        tk.Button(r_pin, text="Apply Pins", bg="#2563eb", fg="white", font=("Segoe UI", 9, "bold"),
                  relief="flat", padx=12, cursor="hand2", command=self.apply_pins).pack(side="right", padx=4)
        ttk.Button(r_pin, text="Reset Board Defaults", command=self.reset_default_pins).pack(side="right", padx=4)

        tk.Label(pb, textvariable=self.active_wiring_summary_var, bg=BG_CARD, fg="#1d4ed8",
                 font=("Consolas", 9, "bold")).pack(anchor="w", pady=(6, 0))

        # Wiring Diagram Card
        c_img = Card(wrap, "Hardware Wiring Diagram", "(ESP32 Master ↔ Audio Codec / DUT Slave)")
        c_img.pack(fill="both", expand=True)

        ttk.Radiobutton(c_img.header_right, text="ESP32 Classic (21/22/27/34)", variable=self.wiring_board_var,
                        value="ESP32", command=self.update_wiring_view).pack(side="left", padx=6)
        ttk.Radiobutton(c_img.header_right, text="ESP32-S3 (5/6/7/17 TDM)", variable=self.wiring_board_var,
                        value="ESP32-S3", command=self.update_wiring_view).pack(side="left", padx=6)

        self.lbl_wiring_img = tk.Label(c_img.body, bg=BG_CARD, anchor="center")
        self.lbl_wiring_img.pack(fill="both", expand=True)

        for key, rel in [("ESP32", os.path.join("assets", "wiring_esp32.png")),
                         ("ESP32-S3", os.path.join("assets", "wiring_esp32s3.png"))]:
            full = self.get_resource_path(rel)
            if os.path.exists(full):
                try:
                    self._wiring_images[key] = tk.PhotoImage(file=full)
                except Exception:
                    self._wiring_images[key] = None
            else:
                self._wiring_images[key] = None

    # ==================== TAB 4: SERIAL CONSOLE ====================
    def build_console_tab(self, parent):
        wrap = tk.Frame(parent, bg=BG_APP, padx=8, pady=8)
        wrap.pack(fill="both", expand=True)

        c_log = Card(wrap, "Serial Command Console", "(115200 bps)")
        c_log.pack(fill="both", expand=True)

        ttk.Checkbutton(c_log.header_right, text="Show 5Hz RX_STAT", variable=self.log_rx_stat_var).pack(side="left", padx=6)
        ttk.Button(c_log.header_right, text="Query STATUS", command=lambda: self.send_cmd("STATUS")).pack(side="left", padx=2)
        ttk.Button(c_log.header_right, text="HELP", command=lambda: self.send_cmd("HELP")).pack(side="left", padx=2)
        ttk.Button(c_log.header_right, text="Clear", command=self.clear_log).pack(side="left", padx=2)

        lb = c_log.body
        cmd_row = tk.Frame(lb, bg=BG_CARD)
        cmd_row.pack(fill="x", pady=(0, 6))
        tk.Label(cmd_row, text="Command:", bg=BG_CARD, fg=TXT_MAIN, font=("Segoe UI", 9, "bold")).pack(side="left", padx=(0, 6))
        e_cmd = ttk.Entry(cmd_row, textvariable=self.manual_cmd_var)
        e_cmd.pack(side="left", fill="x", expand=True, padx=(0, 6))
        e_cmd.bind("<Return>", lambda e: self.send_manual_cmd())
        tk.Button(cmd_row, text="Send", width=9, bg="#2563eb", fg="white", font=("Segoe UI", 9, "bold"),
                  relief="flat", cursor="hand2", command=self.send_manual_cmd).pack(side="left")

        txt_wrap = tk.Frame(lb, bg=BG_CARD)
        txt_wrap.pack(fill="both", expand=True)
        sb = ttk.Scrollbar(txt_wrap)
        sb.pack(side="right", fill="y")
        self.log_text = tk.Text(txt_wrap, state="disabled", bg="#0f172a", fg="#e2e8f0",
                                font=("Consolas", 9), insertbackground="white", yscrollcommand=sb.set)
        self.log_text.pack(fill="both", expand=True)
        sb.config(command=self.log_text.yview)

    # ==================== Independent Switch Actions ====================
    def _require_connected(self) -> bool:
        if not (self.ser and self.ser.is_open):
            self.set_footer("⚠️ 請先在左上角選擇 COM Port 並點擊 Connect 連線至 ESP32 / ESP32-S3。")
            messagebox.showwarning("Not Connected", "請先連線至 ESP32 / ESP32-S3。")
            return False
        return True

    def toggle_i2s_clk(self):
        if not self._require_connected():
            return
        target = 0 if self.clk_on else 1
        self.send_cmd(f"CLK {target}")

    def toggle_tx_tone(self):
        if not self._require_connected():
            return
        target = 0 if self.tx_tone_on else 1
        self.send_cmd(f"TX_TONE {target}")
        if target == 1 and not self.clk_on:
            self.set_footer("ℹ️ TX Tone 已開啟 (Armed) — 請開啟右上角 ⚡ I2S CLK 即可輸出訊號！")

    def toggle_rx_meter(self):
        if not self._require_connected():
            return
        target = 0 if self.rx_meter_on else 1
        self.send_cmd(f"RX_METER {target}")
        if target == 1 and not self.clk_on:
            self.set_footer("ℹ️ RX Live Meter 已開啟 — 請開啟右上角 ⚡ I2S CLK 即可開始量測 Mic！")

    def toggle_loopback(self):
        if not self._require_connected():
            return
        target = 0 if self.loopback_on else 1
        if target == 1:
            self.apply_rx_params()
        self.send_cmd(f"LOOPBACK {target}")
        if target == 1 and not self.clk_on:
            self.set_footer("ℹ️ Live Loopback 已開啟 (Armed) — 請開啟右上角 ⚡ I2S CLK 生效。")

    def toggle_parrot(self):
        if not self._require_connected():
            return
        if self.rec_state in ("PARROT_REC", "PARROT_PLAY"):
            self.send_cmd("REC_ABORT")
            return
        if not self.clk_on:
            self.set_footer("⚠️ I2S CLK 目前為關閉，請先開啟右上角 ⚡ I2S CLK 再執行鸚鵡模式！")
            messagebox.showinfo("I2S CLK OFF", "請先開啟右上角的 ⚡ I2S CLK 開關，再執行 Parrot 錄放測試。")
            return
        try:
            ms = int(float(self.parrot_ms_var.get()))
        except Exception:
            ms = 2000
        self.apply_rx_params()
        self.parrot_status_var.set("Recording (TX Muted)...")
        self.send_cmd(f"PARROT {ms} 2")

    def replay_parrot(self):
        if not self._require_connected():
            return
        if not self.clk_on:
            self.set_footer("⚠️ 請先開啟右上角 ⚡ I2S CLK 再重播。")
            return
        self.send_cmd("PARROT_REPLAY")

    def toggle_wav_record(self):
        if not self._require_connected():
            return
        if self.rec_state == "REC_WAV":
            self.send_cmd("REC_ABORT")
            return
        if not self.clk_on:
            self.set_footer("⚠️ I2S CLK 目前為關閉，請先開啟右上角 ⚡ I2S CLK 再錄製 WAV！")
            messagebox.showinfo("I2S CLK OFF", "請先開啟右上角的 ⚡ I2S CLK 開關，再錄製 WAV。")
            return
        try:
            ms = int(float(self.rec_ms_var.get()))
        except Exception:
            ms = 2000
        ch = 1 if "Mono" in self.rec_ch_var.get() else 2
        self.rec_progress_var.set(0.0)
        self.rec_status_var.set(f"Recording {ms} ms (TX Muted)...")
        self.send_cmd(f"REC_START {ms} {ch}")

    def request_wav_dump(self):
        if not self._require_connected():
            return
        self.rec_progress_var.set(0.0)
        self.rec_status_var.set("Downloading WAV...")
        self.send_cmd("WAV_DUMP")

    def update_all_switch_buttons(self):
        # 1. Master I2S CLK switch
        if self.clk_on:
            self.btn_clk_master.config(text="⚡ I2S CLK : ON", bg=BTN_ON_GRN, activebackground="#15803d")
        else:
            self.btn_clk_master.config(text="⚡ I2S CLK : OFF", bg=BTN_OFF_BG, activebackground=BTN_OFF_AC)

        # 2. TX Tone switch
        if self.tx_tone_on:
            txt = "● ON" if self.clk_on else "● ARMED"
            self.btn_tx_switch.config(text=txt, bg=BTN_ON_BLU if self.clk_on else "#0284c7")
        else:
            self.btn_tx_switch.config(text="OFF", bg=BTN_OFF_BG)

        # 3. RX Live Meter switch
        if self.rx_meter_on:
            txt = "● ON" if self.clk_on else "● ARMED"
            self.btn_rx_switch.config(text=txt, bg="#0d9488")
        else:
            self.btn_rx_switch.config(text="OFF", bg=BTN_OFF_BG)

        # 4. Live Loopback switch
        if self.loopback_on:
            txt = "● ON" if self.clk_on else "● ARMED"
            self.btn_loop_switch.config(text=txt, bg=BTN_ON_ORG)
        else:
            self.btn_loop_switch.config(text="OFF", bg=BTN_OFF_BG)

        # 5. Parrot & WAV action buttons
        if self.rec_state in ("PARROT_REC", "PARROT_PLAY"):
            self.btn_parrot_run.config(text="■ Stop Parrot", bg=BTN_ON_RED)
        else:
            self.btn_parrot_run.config(text="▶ Run Parrot", bg="#7c3aed")

        if self.rec_state == "REC_WAV":
            self.btn_rec_wav.config(text="■ Abort Recording", bg="#475569")
        else:
            self.btn_rec_wav.config(text="● Record & Fetch WAV", bg=BTN_ON_RED)

    # ==================== Bus / Signal Parameter Handlers ====================
    def get_current_sr(self) -> int:
        try:
            return max(4000, min(384000, int(float(self.sr_var.get().strip()))))
        except Exception:
            return 48000

    def rebuild_bclk_options(self, keep_current=True):
        sr = self.get_current_sr()
        cur_slots = int(self.slots_var.get() or 2)
        cur_sb = int(self.slot_bits_var.get() or 32)

        # Restrict allowed Slots to hardware limit: slots * slot_bits <= board_max_fs
        if self.board_tdm:
            valid_slots = [s for s in (2, 4, 5, 6, 8, 10, 12, 16) if s * cur_sb <= self.board_max_fs]
            if not valid_slots:
                valid_slots = [2]
            self.slots_cb["values"] = [str(s) for s in valid_slots]
            if cur_slots not in valid_slots:
                cur_slots = valid_slots[-1]
                self.slots_var.set(str(cur_slots))
        else:
            self.slots_cb["values"] = ["2"]
            if cur_slots > 2:
                cur_slots = 2
                self.slots_var.set("2")
        cur_ratio = cur_slots * cur_sb

        slot_vals = [str(i) for i in range(cur_slots)]
        self.rx_slot_l_cb["values"] = slot_vals
        self.rx_slot_r_cb["values"] = slot_vals
        if int(self.rx_slot_l_var.get() or 0) >= cur_slots:
            self.rx_slot_l_var.set("0")
        if int(self.rx_slot_r_var.get() or 1) >= cur_slots:
            self.rx_slot_r_var.set("1" if cur_slots > 1 else "0")

        options = []
        self._bclk_options_map.clear()
        matched = None
        for ratio, def_slots, def_sb, req_tdm in BCLK_RATIO_PROFILES:
            if (req_tdm and not self.board_tdm) or ratio > self.board_max_fs:
                continue
            bclk_hz = sr * ratio
            if bclk_hz > 40_000_000:
                continue
            tag = "TDM" if def_slots > 2 else "STD"
            lbl = f"{format_hz(bclk_hz):>12s}  |  {ratio:3d}FS  ({def_slots}×{def_sb}b {tag})"
            options.append(lbl)
            self._bclk_options_map[lbl] = (def_slots, def_sb)
            if ratio == cur_ratio:
                matched = lbl

        if matched is None:
            bclk_hz = sr * cur_ratio
            lbl = f"{format_hz(bclk_hz):>12s}  |  {cur_ratio:3d}FS  ({cur_slots}×{cur_sb}b Custom)"
            options.append(lbl)
            self._bclk_options_map[lbl] = (cur_slots, cur_sb)
            matched = lbl

        self.bclk_cb["values"] = options
        if keep_current and matched:
            self.bclk_combo_var.set(matched)
        elif options:
            self.bclk_combo_var.set(options[0])

    def rebuild_global_bclk_lookup(self):
        freq_map = {}
        for sr in [48000, 16000, 8000, 32000, 24000, 96000, 192000]:
            for ratio, slots, sb, req_tdm in BCLK_RATIO_PROFILES:
                if (req_tdm and not self.board_tdm) or ratio > self.board_max_fs:
                    continue
                bclk = sr * ratio
                if bclk <= 40_000_000 and bclk not in freq_map:
                    freq_map[bclk] = (sr, slots, sb, ratio)
        self._global_bclk_map.clear()
        labels = []
        for bclk in sorted(freq_map.keys()):
            sr, slots, sb, ratio = freq_map[bclk]
            lbl = f"{format_hz(bclk):>12s}  ←  {sr // 1000}kHz, {ratio}FS ({slots}×{sb}b)"
            labels.append(lbl)
            self._global_bclk_map[lbl] = (sr, slots, sb)
        self.global_bclk_cb["values"] = labels
        if labels and not self.global_bclk_var.get():
            self.global_bclk_var.set("Jump to any BCLK frequency...")

    def update_target_preview(self):
        sr = self.get_current_sr()
        slots = int(self.slots_var.get() or 2)
        sb = int(self.slot_bits_var.get() or 32)
        db = min(int(self.data_bits_var.get() or 16), sb)
        self.data_bits_var.set(str(db))
        ratio = slots * sb
        bclk_tgt = sr * ratio
        fmt_code = FMT_LABEL_TO_CODE.get(self.fmt_var.get(), "I2S")
        self.lbl_fmt_desc.config(text=FMT_CODE_TO_DESC.get(fmt_code, ""))
        self.bus_summary_var.set(f"{fmt_code}  |  {sr // 1000 if sr % 1000 == 0 else sr} {'kHz' if sr % 1000 == 0 else 'Hz'}  |  BCLK: {format_hz(bclk_tgt)} ({ratio}FS)")

    def set_sample_rate(self, sr: int):
        self.sr_var.set(str(sr))
        self.on_sr_changed()

    def on_sr_changed(self, event=None):
        self.rebuild_bclk_options(keep_current=True)
        self.update_target_preview()
        self.update_timing_diagram()
        if not self._suppress_auto:
            self.apply_bus_config()

    def on_bclk_combo_selected(self, event=None):
        sel = self.bclk_combo_var.get()
        if sel in self._bclk_options_map:
            slots, sb = self._bclk_options_map[sel]
            self.slots_var.set(str(slots))
            self.slot_bits_var.set(str(sb))
            if int(self.data_bits_var.get() or 16) > sb:
                self.data_bits_var.set(str(sb))
            self.rebuild_bclk_options(keep_current=True)
            self.update_target_preview()
            self.update_timing_diagram()
            if not self._suppress_auto:
                self.apply_bus_config()

    def on_global_bclk_selected(self, event=None):
        sel = self.global_bclk_var.get()
        if sel in self._global_bclk_map:
            sr, slots, sb = self._global_bclk_map[sel]
            self._suppress_auto = True
            self.sr_var.set(str(sr))
            self.slots_var.set(str(slots))
            self.slot_bits_var.set(str(sb))
            if int(self.data_bits_var.get() or 16) > sb:
                self.data_bits_var.set(str(sb))
            self.rebuild_bclk_options(keep_current=True)
            self.update_target_preview()
            self.update_timing_diagram()
            self._suppress_auto = False
            self.apply_bus_config()

    def on_frame_detail_changed(self, event=None):
        sb = int(self.slot_bits_var.get() or 32)
        if int(self.data_bits_var.get() or 16) > sb:
            self.data_bits_var.set(str(sb))
        self.rebuild_bclk_options(keep_current=True)
        self.update_target_preview()
        self.update_timing_diagram()
        if not self._suppress_auto:
            self.apply_bus_config()

    def on_bus_param_changed(self, event=None):
        self.update_target_preview()
        self.update_timing_diagram()
        if not self._suppress_auto:
            self.apply_bus_config()

    def set_tone_freq(self, hz: int):
        self.freq_l_var.set(str(hz))
        if CH_LABEL_TO_CODE.get(self.ch_var.get(), "STEREO") != "DUAL":
            self.freq_r_var.set(str(hz))
        self.on_signal_param_changed()

    def on_signal_param_changed(self, event=None):
        if self._suppress_auto or not (self.ser and self.ser.is_open):
            return
        self.send_cmd(self.build_cfg_cmd(include_hw=False, include_signal=True))

    def apply_bus_config(self):
        if self.ser and self.ser.is_open:
            self.send_cmd(self.build_cfg_cmd(include_hw=True, include_signal=False))

    def apply_rx_params(self):
        if self.ser and self.ser.is_open:
            sl = int(self.rx_slot_l_var.get() or 0)
            sr_s = int(self.rx_slot_r_var.get() or 1)
            lg = round(float(self.loop_gain_var.get()), 1)
            lc = LOOP_LABEL_TO_CODE.get(self.loop_ch_var.get(), "STEREO")
            pg = round(float(self.parrot_gain_var.get()), 1)
            self.send_cmd(f"CFG RX_SLOT_L={sl} RX_SLOT_R={sr_s} LOOP_GAIN={lg:.1f} LOOP_CH={lc} PARROT_GAIN={pg:.1f}")

    def apply_pins(self):
        self.update_wiring_view()
        if self.ser and self.ser.is_open:
            self.send_cmd(self.build_cfg_cmd(include_hw=False, include_signal=False, include_pins=True))
        else:
            self.set_footer("Not connected — connect ESP32 first to apply GPIO pins.")

    def reset_default_pins(self):
        if self.ser and self.ser.is_open:
            self.send_cmd("RESET_PINS")
        else:
            if "S3" in self.board_chip.upper():
                self.pin_bclk_var.set("5"); self.pin_ws_var.set("6")
                self.pin_dout_var.set("7"); self.pin_din_var.set("17")
            else:
                self.pin_bclk_var.set("21"); self.pin_ws_var.set("22")
                self.pin_dout_var.set("27"); self.pin_din_var.set("34")
            self.pin_mclk_var.set("-1")
            self.update_wiring_view()

    def build_cfg_cmd(self, include_hw=True, include_signal=True, include_pins=False) -> str:
        parts = ["CFG"]
        if include_hw:
            fmt = FMT_LABEL_TO_CODE.get(self.fmt_var.get(), "I2S")
            sr = self.get_current_sr()
            slots = int(self.slots_var.get() or 2)
            sb = int(self.slot_bits_var.get() or 32)
            db = min(int(self.data_bits_var.get() or 16), sb)
            mclk_en = 1 if self.mclk_en_var.get() else 0
            mm_str = self.mclk_mult_var.get()
            mm_val = 0 if "AUTO" in mm_str else int(mm_str)
            parts.extend([
                f"FMT={fmt}", f"SR={sr}", f"SLOTS={slots}",
                f"SLOT_BITS={sb}", f"DATA_BITS={db}",
                f"MCLK_EN={mclk_en}", f"MCLK_MULT={mm_val}",
                f"CLK_SRC={self.clk_src_var.get()}",
                f"BCLK_INV={1 if self.bclk_inv_var.get() else 0}",
                f"WS_INV={1 if self.ws_inv_var.get() else 0}",
            ])
        if include_signal:
            wave_c = WAVE_LABEL_TO_CODE.get(self.wave_var.get(), "SINE")
            ch_c = CH_LABEL_TO_CODE.get(self.ch_var.get(), "STEREO")
            try: fl = float(self.freq_l_var.get())
            except Exception: fl = 1000.0
            try: fr = float(self.freq_r_var.get())
            except Exception: fr = fl
            amp = round(float(self.amp_db_var.get()), 1)
            pat = self.pattern_var.get().strip().upper().replace("0X", "") or "55AA"
            parts.extend([
                f"WAVE={wave_c}", f"CH={ch_c}",
                f"FREQ_L={fl:.1f}", f"FREQ_R={fr:.1f}",
                f"AMP_DB={amp:.1f}", f"PAT={pat}",
            ])
        if include_pins:
            parts.extend([
                f"PIN_BCLK={self.pin_bclk_var.get().strip()}",
                f"PIN_WS={self.pin_ws_var.get().strip()}",
                f"PIN_DOUT={self.pin_dout_var.get().strip()}",
                f"PIN_DIN={self.pin_din_var.get().strip()}",
                f"PIN_MCLK={self.pin_mclk_var.get().strip()}",
            ])
        return " ".join(parts)

    # ==================== WAV Playback & Save ====================
    def play_wav_on_pc(self):
        if not self._last_wav_path or not os.path.exists(self._last_wav_path):
            messagebox.showinfo("No WAV", "請先錄製並下載 WAV 音檔。")
            return
        if not HAS_WINSOUND:
            messagebox.showwarning("Unsupported", "請點 Save WAV As 另存後播放。")
            return
        try:
            winsound.PlaySound(self._last_wav_path, winsound.SND_FILENAME | winsound.SND_ASYNC)
            self.rec_status_var.set("Playing on PC audio...")
        except Exception as e:
            messagebox.showerror("Playback Error", str(e))

    def stop_wav_on_pc(self):
        if HAS_WINSOUND:
            try: winsound.PlaySound(None, winsound.SND_PURGE)
            except Exception: pass

    def save_wav_as(self):
        if not self._last_wav_path or not os.path.exists(self._last_wav_path):
            messagebox.showinfo("No WAV", "尚無錄音可儲存。")
            return
        default_name = f"mic_rx_{self._last_wav_sr}Hz_{time.strftime('%Y%m%d_%H%M%S')}.wav"
        dst = filedialog.asksaveasfilename(title="Save WAV", defaultextension=".wav",
                                           initialfile=default_name, filetypes=[("WAV Audio", "*.wav")])
        if dst:
            with open(self._last_wav_path, "rb") as fin, open(dst, "wb") as fout:
                fout.write(fin.read())
            self.rec_status_var.set(f"Saved: {os.path.basename(dst)}")
            self.set_footer(f"💾 Saved WAV to {dst}")

    # ==================== Presets ====================
    def refresh_preset_list(self):
        names = list(self.config_data.get("presets", {}).keys())
        self.preset_cb["values"] = names
        if names and self.preset_var.get() not in names:
            self.preset_var.set(names[0])

    def load_selected_preset(self):
        name = self.preset_var.get()
        p = self.config_data.get("presets", {}).get(name)
        if not p:
            return
        req_slots = int(p.get("slots", 2))
        req_sb = int(p.get("slot_bits", 32))
        req_fs = req_slots * req_sb
        if req_slots > 2 and not self.board_tdm:
            messagebox.showwarning("TDM Required", f"Preset '{name}' 需要 TDM ({req_slots} slots)，{self.board_chip} 不支援。")
            return
        if req_fs > self.board_max_fs:
            messagebox.showwarning(
                "硬體 BCLK 上限限制",
                f"Preset '{name}' 需要 {req_fs}FS ({req_slots}×{req_sb}b)，\n"
                f"超過 {self.board_chip} I2S/TDM 硬體上限 ({self.board_max_fs}FS)！\n"
                f"（ESP32-S3 硬體 tx_half_sample_bits 暫存器最大為 128FS）"
            )
            return
        self._suppress_auto = True
        self.fmt_var.set(FMT_CODE_TO_LABEL.get(p.get("fmt", "I2S"), FMT_CODE_TO_LABEL["I2S"]))
        self.sr_var.set(str(p.get("sr", 48000)))
        self.slots_var.set(str(p.get("slots", 2)))
        self.slot_bits_var.set(str(p.get("slot_bits", 32)))
        self.data_bits_var.set(str(p.get("data_bits", 16)))
        self.mclk_en_var.set(bool(p.get("mclk_en", False)))
        mm = int(p.get("mclk_mult", 0))
        self.mclk_mult_var.set("AUTO (0)" if mm == 0 else str(mm))
        self.clk_src_var.set(p.get("clk_src", "AUTO"))
        self.bclk_inv_var.set(bool(p.get("bclk_inv", False)))
        self.ws_inv_var.set(bool(p.get("ws_inv", False)))
        self.wave_var.set(WAVE_CODE_TO_LABEL.get(p.get("wave", "SINE"), WAVE_CODE_TO_LABEL["SINE"]))
        self.freq_l_var.set(str(p.get("freq_l", 1000)))
        self.freq_r_var.set(str(p.get("freq_r", 2000)))
        amp = float(p.get("amp_db", -6.0))
        self.amp_db_var.set(amp)
        self.amp_text_var.set(f"{amp:.1f} dBFS")
        self.ch_var.set(CH_CODE_TO_LABEL.get(p.get("ch_mode", "STEREO"), CH_CODE_TO_LABEL["STEREO"]))
        self.pattern_var.set(str(p.get("pattern", "55AA")))
        self.rebuild_bclk_options(keep_current=True)
        self.update_target_preview()
        self.update_timing_diagram()
        self._suppress_auto = False
        if self.ser and self.ser.is_open:
            self.send_cmd(self.build_cfg_cmd(include_hw=True, include_signal=True))
        self.set_footer(f"Loaded preset: {name}")

    def save_current_as_preset(self):
        name = simpledialog.askstring("Save Preset", "Enter preset name:", parent=self)
        if not name or not name.strip():
            return
        name = name.strip()
        mm_str = self.mclk_mult_var.get()
        self.config_data.setdefault("presets", {})[name] = {
            "fmt": FMT_LABEL_TO_CODE.get(self.fmt_var.get(), "I2S"),
            "sr": self.get_current_sr(),
            "slots": int(self.slots_var.get() or 2),
            "slot_bits": int(self.slot_bits_var.get() or 32),
            "data_bits": int(self.data_bits_var.get() or 16),
            "mclk_en": bool(self.mclk_en_var.get()),
            "mclk_mult": 0 if "AUTO" in mm_str else int(mm_str),
            "clk_src": self.clk_src_var.get(),
            "bclk_inv": bool(self.bclk_inv_var.get()),
            "ws_inv": bool(self.ws_inv_var.get()),
            "wave": WAVE_LABEL_TO_CODE.get(self.wave_var.get(), "SINE"),
            "freq_l": float(self.freq_l_var.get() or 1000),
            "freq_r": float(self.freq_r_var.get() or 2000),
            "amp_db": round(float(self.amp_db_var.get()), 1),
            "ch_mode": CH_LABEL_TO_CODE.get(self.ch_var.get(), "STEREO"),
            "pattern": self.pattern_var.get().strip().upper() or "55AA",
        }
        self.save_config()
        self.refresh_preset_list()
        self.preset_var.set(name)
        self.set_footer(f"Saved preset: {name}")

    def delete_selected_preset(self):
        name = self.preset_var.get()
        if name and messagebox.askyesno("Delete Preset", f"Delete preset '{name}'?"):
            self.config_data.get("presets", {}).pop(name, None)
            self.save_config()
            self.refresh_preset_list()

    # ==================== Canvas Drawings ====================
    def update_wiring_view(self):
        board = self.wiring_board_var.get()
        img = self._wiring_images.get(board)
        if hasattr(self, "lbl_wiring_img"):
            self.lbl_wiring_img.config(image=img if img else "", text="" if img else f"[Missing wiring PNG for {board}]")
        din_p = self.pin_din_var.get().strip()
        din_txt = f"GPIO {din_p}" if din_p not in ("", "-1") else "Disabled (-1)"
        mclk_p = self.pin_mclk_var.get().strip()
        mclk_txt = f"GPIO {mclk_p} ({'ON' if self.mclk_en_var.get() else 'OFF'})" if mclk_p not in ("", "-1") else "Unused (-1)"
        self.active_wiring_summary_var.set(
            f"Active Pins → BCLK: GPIO {self.pin_bclk_var.get()} | WS: GPIO {self.pin_ws_var.get()} | "
            f"DOUT(TX): GPIO {self.pin_dout_var.get()} | DIN(RX): {din_txt} | MCLK: {mclk_txt}"
        )

    def update_timing_diagram(self):
        c = self.timing_canvas
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if w < 100 or h < 80:
            w, h = 440, 140

        fmt_code = FMT_LABEL_TO_CODE.get(self.fmt_var.get(), "I2S")
        slot_bits = int(self.slot_bits_var.get() or 32)
        data_bits = min(int(self.data_bits_var.get() or 16), slot_bits)
        bclk_inv = self.bclk_inv_var.get()
        ws_inv = self.ws_inv_var.get()
        slots = int(self.slots_var.get() or 2)

        bit_shift = fmt_code in ("I2S", "PCM_A", "PCM_LA")
        short_ws  = fmt_code in ("PCM_A", "PCM_B")
        long_ws   = fmt_code in ("PCM_LA", "PCM_LB")
        ws_high_l = fmt_code in ("LJ", "RJ", "PCM_A", "PCM_B", "PCM_LA", "PCM_LB")
        is_rj     = (fmt_code == "RJ")
        if ws_inv:
            ws_high_l = not ws_high_l

        lm, rm, nc = 48, 12, 16
        step = (w - lm - rm) / nc
        yb0, yb1 = 18, 36
        yw0, yw1 = 54, 74
        yd0, yd1 = 94, 120

        c.create_text(8, 27, text="BCLK", anchor="w", fill="#38bdf8", font=("Consolas", 8, "bold"))
        c.create_text(8, 64, text="WS",   anchor="w", fill="#fbbf24", font=("Consolas", 8, "bold"))
        c.create_text(8, 107, text="DATA", anchor="w", fill="#4ade80", font=("Consolas", 8, "bold"))

        for i in range(nc + 1):
            x = lm + i * step
            c.create_line(x, 10, x, 126, fill="#1e293b", dash=(2, 3))

        pts_b = []
        for i in range(nc):
            x0, xm, x1 = lm + i * step, lm + (i + 0.5) * step, lm + (i + 1) * step
            if not bclk_inv:
                pts_b.extend([x0, yb1, x0, yb0, xm, yb0, xm, yb1, x1, yb1])
            else:
                pts_b.extend([x0, yb0, x0, yb1, xm, yb1, xm, yb0, x1, yb0])
        c.create_line(*pts_b, fill="#38bdf8", width=2)

        lead, slot_len = 1, 7
        ws_hi_cyc = 1 if short_ws else slot_len
        ws_pts = []
        for i in range(nc):
            x0, x1 = lm + i * step, lm + (i + 1) * step
            if i < lead:
                hi = (not ws_high_l) if not (short_ws or long_ws) else (False if not ws_inv else True)
            elif i < lead + ws_hi_cyc:
                hi = ws_high_l
            else:
                hi = not ws_high_l
            y = yw0 if hi else yw1
            if not ws_pts:
                ws_pts.extend([x0, y, x1, y])
            else:
                if ws_pts[-1] != y:
                    ws_pts.extend([x0, y])
                ws_pts.extend([x1, y])
        c.create_line(*ws_pts, fill="#fbbf24", width=2)

        x_ws = lm + lead * step
        c.create_line(x_ws, 46, x_ws, 126, fill="#fbbf24", dash=(3, 2))
        ws_note = "1-BCLK Sync" if short_ws else ("1-Slot Sync" if long_ws else ("WS High=L" if ws_high_l else "WS Low=L"))
        c.create_text(x_ws + 4, 47, text=ws_note, anchor="w", fill="#fde68a", font=("Segoe UI", 8))

        delay_cyc = 1 if bit_shift else 0
        valid_cyc = max(2, int(round(slot_len * (data_bits / float(slot_bits)))))
        pad_cyc = slot_len - valid_cyc

        for si in range(2):
            s0 = lead + delay_cyc + si * slot_len
            if s0 >= nc:
                break
            s1 = min(nc, s0 + slot_len)
            if is_rj:
                p0, p1 = s0, min(s1, s0 + pad_cyc)
                d0, d1 = p1, s1
            else:
                d0, d1 = s0, min(s1, s0 + valid_cyc)
                p0, p1 = d1, s1
            if p1 > p0:
                c.create_rectangle(lm + p0 * step, yd0, lm + p1 * step, yd1, outline="#475569", fill="#1e293b")
                c.create_text(lm + (p0 + p1) * 0.5 * step, (yd0 + yd1) / 2, text="0 pad", fill="#94a3b8", font=("Consolas", 8))
            if d1 > d0:
                fc, oc = ("#166534", "#4ade80") if si == 0 else ("#1e40af", "#60a5fa")
                c.create_rectangle(lm + d0 * step, yd0, lm + d1 * step, yd1, outline=oc, fill=fc, width=2)
                c.create_text(lm + (d0 + d1) * 0.5 * step, (yd0 + yd1) / 2, text=f"Ch{si} {data_bits}b", fill="white", font=("Consolas", 8, "bold"))

        if bit_shift:
            c.create_text(lm + (lead + 0.5) * step, (yd0 + yd1) / 2, text="1T", fill="#fca5a5", font=("Consolas", 8, "bold"))
        c.create_text(w - 8, h - 7, text=f"Delay: {'1T' if bit_shift else '0T'} | {'Right' if is_rj else 'Left'} Align | {slots}×{slot_bits}b",
                      anchor="e", fill="#94a3b8", font=("Segoe UI", 8))

    def draw_rx_vu_meters(self, rms_l, pk_l, rms_r, pk_r):
        c = self.vu_canvas
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if w < 100 or h < 44:
            w, h = 480, 58
        lx, rx = 46, w - 14
        bw = max(50, rx - lx)

        def db2x(db):
            return lx + ((max(-60.0, min(0.0, db)) + 60.0) / 60.0) * bw

        for db in (-60, -48, -36, -24, -12, -6, 0):
            x = db2x(db)
            c.create_line(x, 6, x, h - 12, fill="#1e293b", dash=(2, 2))
            c.create_text(x, h - 6, text=str(db), fill="#64748b", font=("Consolas", 7))

        for idx, (lbl, rms, pk) in enumerate([("Slot L", rms_l, pk_l), ("Slot R", rms_r, pk_r)]):
            y0, y1 = 8 + idx * 19, 22 + idx * 19
            c.create_text(6, (y0 + y1) / 2, text=lbl, anchor="w", fill="#cbd5e1", font=("Consolas", 8, "bold"))
            c.create_rectangle(lx, y0, rx, y1, fill="#1e293b", outline="#334155")
            xr, xy, xred = db2x(rms), db2x(-12.0), db2x(-3.0)
            if xr > lx:
                if min(xr, xy) > lx:
                    c.create_rectangle(lx, y0 + 1, min(xr, xy), y1 - 1, fill="#22c55e", outline="")
                if xr > xy:
                    c.create_rectangle(xy, y0 + 1, min(xr, xred), y1 - 1, fill="#eab308", outline="")
                if xr > xred:
                    c.create_rectangle(xred, y0 + 1, xr, y1 - 1, fill="#ef4444", outline="")
            if pk > -60.0:
                xp = db2x(pk)
                c.create_line(xp, y0, xp, y1, fill="white", width=2)

    def draw_wav_plots(self):
        c = self.wav_canvas
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if w < 120 or h < 120:
            w, h = 900, 460
        mid = h // 2
        pl, pr = 46, 16

        t0, t1 = 22, mid - 12
        tm = (t0 + t1) / 2
        c.create_text(pl, 10, text="Time-Domain Waveform (Green = Slot L, Cyan = Slot R)", anchor="w", fill="#93c5fd", font=("Segoe UI", 8, "bold"))
        c.create_rectangle(pl, t0, w - pr, t1, outline="#334155", fill="#070d14")
        c.create_line(pl, tm, w - pr, tm, fill="#1e293b", dash=(3, 3))
        c.create_text(pl - 4, t0 + 4, text="+1.0", anchor="e", fill="#64748b", font=("Consolas", 7))
        c.create_text(pl - 4, tm,     text=" 0.0", anchor="e", fill="#64748b", font=("Consolas", 7))
        c.create_text(pl - 4, t1 - 4, text="-1.0", anchor="e", fill="#64748b", font=("Consolas", 7))

        f0, f1 = mid + 22, h - 22
        c.create_text(pl, mid + 10, text="FFT Spectrum (1024-pt Hann Window, dBFS vs Hz)", anchor="w", fill="#fde047", font=("Segoe UI", 8, "bold"))
        c.create_rectangle(pl, f0, w - pr, f1, outline="#334155", fill="#070d14")
        for db in (0, -20, -40, -60, -80):
            y = f0 + (-db / 96.0) * (f1 - f0)
            c.create_line(pl, y, w - pr, y, fill="#1e293b", dash=(2, 3))
            c.create_text(pl - 4, y, text=str(db), anchor="e", fill="#64748b", font=("Consolas", 7))

        sl, sr_d = self._last_wav_samples_l, self._last_wav_samples_r
        if not sl:
            c.create_text(w / 2, tm, text="開啟 ⚡ I2S CLK 後，點擊上方 '● Record & Fetch WAV' 錄製上行 Mic 訊號",
                          fill="#64748b", font=("Segoe UI", 10))
            c.create_text(w / 2, (f0 + f1) / 2, text="錄音完成後將自動繪製高解析度時域波形與 FFT 頻譜",
                          fill="#64748b", font=("Segoe UI", 9))
            return

        pw = max(20, (w - pr) - pl)
        ah = (t1 - t0) * 0.46
        for series, col in [(sr_d, "#22d3ee"), (sl, "#4ade80")]:
            if not series:
                continue
            n = len(series)
            step = max(1, n // int(pw))
            pts = []
            for px in range(int(pw)):
                idx = min(n - 1, int(px * n / pw))
                chunk = series[idx:min(n, idx + step)]
                x = pl + px
                pts.extend([x, tm - max(chunk) * ah, x, tm - min(chunk) * ah])
            if len(pts) >= 4:
                c.create_line(*pts, fill=col, width=1)

        dur_s = len(sl) / float(max(1, self._last_wav_sr))
        c.create_text(w - pr - 6, t0 + 10, text=f"{self._last_wav_sr} Hz | {dur_s:.2f}s | {len(sl)} frames",
                      anchor="e", fill="#cbd5e1", font=("Consolas", 8))

        freqs, mags_db, pk_hz, pk_db = compute_radix2_fft_db(sl, self._last_wav_sr)
        if freqs:
            nyq = self._last_wav_sr / 2.0
            f_pts = []
            for f_hz, db in zip(freqs, mags_db):
                f_pts.extend([pl + (f_hz / nyq) * pw, f0 + (-db / 96.0) * (f1 - f0)])
            if len(f_pts) >= 4:
                c.create_line(*f_pts, fill="#facc15", width=1.5)
            for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
                c.create_text(pl + frac * pw, f1 + 10, text=format_hz(nyq * frac) if frac > 0 else "0 Hz",
                              fill="#94a3b8", font=("Consolas", 7))
            px = pl + (pk_hz / nyq) * pw
            py = f0 + (-pk_db / 96.0) * (f1 - f0)
            c.create_oval(px - 3, py - 3, px + 3, py + 3, fill="#f87171", outline="white")
            c.create_text(w - pr - 6, f0 + 10, text=f"Peak: {pk_hz:.1f} Hz ({pk_db:.1f} dBFS)",
                          anchor="e", fill="#fca5a5", font=("Consolas", 9, "bold"))

    # ==================== Serial Connection & Protocol ====================
    def refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_cb["values"] = ports
        if ports:
            if self.port_var.get() not in ports:
                self.port_cb.current(0)
        else:
            self.port_var.set("")

    def toggle_connection(self):
        if self.ser and self.ser.is_open:
            self.disconnect_serial("Disconnected by user.")
        else:
            port = self.port_var.get()
            if not port:
                messagebox.showwarning("Warning", "請先選擇 COM Port。")
                return
            try:
                self.ser = serial.Serial(port, 115200, timeout=0.5)
                self.read_thread_running = True
                self.btn_connect.config(text="Disconnect", bg="#dc2626", activebackground="#b91c1c")
                self.port_cb.config(state="disabled")
                self.conn_badge_var.set("● Handshaking...")
                self.lbl_conn_badge.config(fg="#fbbf24")
                self.save_config()
                self.log(f"[SYS] Connected to {port} @ 115200")
                self.set_footer(f"Connected to {port}, handshaking with ESP32...")
                threading.Thread(target=self.serial_read_loop, daemon=True).start()
                threading.Thread(target=self.initial_handshake_task, daemon=True).start()
            except Exception as e:
                messagebox.showerror("Connection Error", str(e))

    def disconnect_serial(self, reason=""):
        self.read_thread_running = False
        if self.ser:
            try: self.ser.close()
            except Exception: pass
            self.ser = None
        self.clk_on = self.tx_tone_on = self.rx_meter_on = self.loopback_on = False
        self.rec_state = "IDLE"
        self._wav_rx_active = False
        self.btn_connect.config(text="Connect", bg="#2563eb", activebackground="#1d4ed8")
        self.port_cb.config(state="readonly")
        self.conn_badge_var.set("● Disconnected")
        self.lbl_conn_badge.config(fg="#f87171")
        self.board_pill_var.set("Preview Mode (All Formats)")
        self.update_all_switch_buttons()
        if reason:
            self.log(f"[SYS] {reason}")
            self.set_footer(reason)

    def initial_handshake_task(self):
        time.sleep(1.2)
        if self.read_thread_running and self.ser and self.ser.is_open:
            self.after(0, lambda: self.send_cmd("V"))
            time.sleep(0.15)
            self.after(0, lambda: self.send_cmd("STATUS"))

    def send_cmd(self, cmd: str):
        if self.ser and self.ser.is_open:
            try:
                self.log(f"TX > {cmd}")
                self.ser.write((cmd + "\n").encode("utf-8"))
            except Exception as e:
                self.disconnect_serial(f"Write error: {e}")
        else:
            self.log(f"[Not Connected] {cmd}")

    def send_manual_cmd(self):
        cmd = self.manual_cmd_var.get().strip()
        if cmd:
            self.send_cmd(cmd)
            self.manual_cmd_var.set("")

    def serial_read_loop(self):
        while self.read_thread_running and self.ser and self.ser.is_open:
            try:
                raw = self.ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="ignore").strip()
                if line:
                    self.after(0, lambda l=line: self.handle_serial_line(l))
            except Exception as e:
                if self.read_thread_running:
                    self.after(0, lambda err=str(e): self.disconnect_serial(f"Read error: {err}"))
                break

    def parse_kv(self, text: str) -> dict:
        kv = {}
        for tok in text.split():
            if "=" in tok:
                k, v = tok.split("=", 1)
                kv[k.upper()] = v
        return kv

    def handle_serial_line(self, line: str):
        if line.startswith("RX_STAT "):
            if self.log_rx_stat_var.get():
                self.log(f"RX < {line}")
            self.parse_rx_stat_line(line)
            return
        if line.startswith("WAV_DATA "):
            self.handle_wav_data_line(line)
            return
        if line.startswith("WAV_BEGIN "):
            self.handle_wav_begin_line(line)
            self.log(f"RX < {line}")
            return
        if line.startswith("WAV_END"):
            self.handle_wav_end_line(line)
            self.log(f"RX < {line}")
            return
        if line.startswith("EVENT REC_DONE"):
            self.log(f"RX < {line}")
            self.rec_status_var.set("Recording done! Downloading WAV...")
            self.after(50, self.request_wav_dump)
            return
        if line.startswith("EVENT PARROT_PLAY"):
            self.log(f"RX < {line}")
            self.parrot_status_var.set("Playing back to DUT...")
            self.set_footer("🦜 Parrot: Playing back recorded audio to DUT speaker...")
            return
        if line.startswith("EVENT PARROT_DONE"):
            self.log(f"RX < {line}")
            self.parrot_status_var.set("Done (DOUT Silent)")
            self.set_footer("🦜 Parrot finished — DOUT returned to clean Silence (I2S CLK still ON).")
            return
        if line.startswith("ACK V "):
            self.parse_version_line(line)
            self.log(f"RX < {line}")
            return
        if line.startswith("STATUS "):
            self.parse_status_line(line)
            self.log(f"RX < {line}")
            return
        if line.startswith("ERR "):
            self.log(f"RX ! {line}")
            self.set_footer(f"❌ {line}")
            if "MAX_FS_EXCEEDED" in line or "I2S_INIT_FAILED" in line:
                messagebox.showwarning(
                    "硬體不支援此設定",
                    f"ESP32 回報設定失敗：\n{line[4:]}\n\n"
                    f"目前晶片 ({self.board_chip}) I2S/TDM 硬體上限為 {self.board_max_fs}FS。\n"
                    f"已自動維持原本可運作的設定。"
                )
                self.send_cmd("STATUS")
            if "REC" in line or "WAV" in line or "CLK_IS_OFF" in line:
                self.rec_status_var.set(line)
            return
        self.log(f"RX < {line}")

    def parse_version_line(self, line: str):
        parts = line.split()
        fw_ver = parts[2] if len(parts) >= 3 else "?"
        kv = self.parse_kv(line)
        self.board_chip = kv.get("CHIP", "ESP32")
        self.board_tdm  = (kv.get("TDM", "0") == "1")
        self.board_max_fs = int(kv.get("MAX_FS", "128" if self.board_tdm else "64"))
        self.board_apll = (kv.get("APLL", "0") == "1")
        self.board_xtal = (kv.get("XTAL", "0") == "1")
        self.board_psram = int(kv.get("PSRAM", "0"))

        self.conn_badge_var.set(f"● Connected ({fw_ver})")
        self.lbl_conn_badge.config(fg="#4ade80")
        tdm_txt = f"TDM 16~{self.board_max_fs}FS" if self.board_tdm else f"STD 16~{self.board_max_fs}FS"
        ps_txt = f" | {self.board_psram // (1024*1024)}MB PSRAM" if self.board_psram > 0 else ""
        self.board_pill_var.set(f"{self.board_chip} | {tdm_txt}{ps_txt}")

        clk_opts = ["AUTO", "PLL"] + (["APLL"] if self.board_apll else []) + (["XTAL"] if self.board_xtal else [])
        self.clk_src_cb["values"] = clk_opts
        if self.clk_src_var.get() not in clk_opts:
            self.clk_src_var.set("AUTO")

        self.wiring_board_var.set("ESP32-S3" if "S3" in self.board_chip.upper() else "ESP32")
        self.update_wiring_view()
        self.rebuild_bclk_options(keep_current=True)
        self.rebuild_global_bclk_lookup()
        self.set_footer(f"✅ Connected to {self.board_chip} (FW {fw_ver}) — Toggle ⚡ I2S CLK ON to output bus clocks.")

    def parse_status_line(self, line: str):
        kv = self.parse_kv(line[7:])
        if not kv:
            return

        # Support both v2.1.0 (CLK/TX_TONE/RX_METER/LOOPBACK/REC_STATE) and fallback
        self.clk_on      = (kv.get("CLK", kv.get("RUN", "0")) == "1")
        self.tx_tone_on  = (kv.get("TX_TONE", "0") == "1")
        self.rx_meter_on = (kv.get("RX_METER", "0") == "1")
        self.loopback_on = (kv.get("LOOPBACK", "0") == "1")
        self.rec_state   = kv.get("REC_STATE", "IDLE")
        self.update_all_switch_buttons()

        self._suppress_auto = True
        try:
            if "FMT" in kv and kv["FMT"] in FMT_CODE_TO_LABEL:
                self.fmt_var.set(FMT_CODE_TO_LABEL[kv["FMT"]])
            if "SR" in kv:
                self.sr_var.set(kv["SR"])
            if "SLOTS" in kv:
                self.slots_var.set(kv["SLOTS"])
            if "SLOT_BITS" in kv:
                self.slot_bits_var.set(kv["SLOT_BITS"])
            if "DATA_BITS" in kv:
                self.data_bits_var.set(kv["DATA_BITS"])
            if "MCLK_EN" in kv:
                self.mclk_en_var.set(kv["MCLK_EN"] == "1")
            if "MCLK_MULT" in kv:
                mm = int(kv["MCLK_MULT"])
                self.mclk_mult_var.set("AUTO (0)" if mm == 0 else str(mm))
            if "CLK_SRC" in kv:
                self.clk_src_var.set(kv["CLK_SRC"])
            if "BCLK_INV" in kv:
                self.bclk_inv_var.set(kv["BCLK_INV"] == "1")
            if "WS_INV" in kv:
                self.ws_inv_var.set(kv["WS_INV"] == "1")
            if "WAVE" in kv and kv["WAVE"] in WAVE_CODE_TO_LABEL:
                self.wave_var.set(WAVE_CODE_TO_LABEL[kv["WAVE"]])
            if "CH" in kv and kv["CH"] in CH_CODE_TO_LABEL:
                self.ch_var.set(CH_CODE_TO_LABEL[kv["CH"]])
            if "FREQ_L" in kv:
                fl = float(kv["FREQ_L"])
                self.freq_l_var.set(f"{fl:.0f}" if fl.is_integer() else f"{fl:.1f}")
            if "FREQ_R" in kv:
                fr = float(kv["FREQ_R"])
                self.freq_r_var.set(f"{fr:.0f}" if fr.is_integer() else f"{fr:.1f}")
            if "AMP_DB" in kv:
                amp = float(kv["AMP_DB"])
                self.amp_db_var.set(amp)
                self.amp_text_var.set(f"{amp:.1f} dBFS")
            if "PAT" in kv:
                self.pattern_var.set(kv["PAT"].lstrip("0") or "0")
            for k_pin, var_pin in [("PIN_BCLK", self.pin_bclk_var), ("PIN_WS", self.pin_ws_var),
                                   ("PIN_DOUT", self.pin_dout_var), ("PIN_DIN", self.pin_din_var),
                                   ("PIN_MCLK", self.pin_mclk_var)]:
                if k_pin in kv:
                    var_pin.set(kv[k_pin])
            if "RX_SLOT_L" in kv:
                self.rx_slot_l_var.set(kv["RX_SLOT_L"])
            if "RX_SLOT_R" in kv:
                self.rx_slot_r_var.set(kv["RX_SLOT_R"])
            if "LOOP_GAIN" in kv:
                lg = float(kv["LOOP_GAIN"])
                self.loop_gain_var.set(lg)
                self.loop_gain_txt_var.set(f"{lg:+.1f} dB")
            if "LOOP_CH" in kv and kv["LOOP_CH"] in LOOP_CODE_TO_LABEL:
                self.loop_ch_var.set(LOOP_CODE_TO_LABEL[kv["LOOP_CH"]])
            if "PARROT_GAIN" in kv:
                pg = float(kv["PARROT_GAIN"])
                self.parrot_gain_var.set(pg)
                self.parrot_gain_txt_var.set(f"{pg:+.1f} dB")
            if "MAX_REC_MS" in kv:
                self.rec_max_var.set(f"Max Stereo @ SR: ~{kv['MAX_REC_MS']} ms")

            bclk_tgt = int(kv.get("BCLK_TGT", "0"))
            bclk_act = int(kv.get("BCLK_ACT", "0"))
            mclk_act = int(kv.get("MCLK_ACT", "0"))
            bclk_ratio = int(kv.get("BCLK_RATIO", "64"))
            mclk_mult_act = kv.get("MCLK_MULT_ACT", "--")
            clk_act = kv.get("CLK_ACT", "--")

            self.hw_bclk_act_var.set(format_hz(bclk_act) if bclk_act > 0 else "--")
            if bclk_tgt > 0 and bclk_act > 0:
                err_hz = bclk_act - bclk_tgt
                ppm = (err_hz / float(bclk_tgt)) * 1_000_000.0
                self.hw_bclk_err_var.set(f"({err_hz:+d} Hz / {ppm:+.1f} ppm, {clk_act})")
            else:
                self.hw_bclk_err_var.set("--")
            self.hw_mclk_act_var.set(f"{format_hz(mclk_act)} ({mclk_mult_act}FS)")

            self.rebuild_bclk_options(keep_current=True)
            self.update_target_preview()
            self.update_timing_diagram()
            self.update_wiring_view()
        finally:
            self._suppress_auto = False

    def parse_rx_stat_line(self, line: str):
        kv = self.parse_kv(line[8:])
        if not kv:
            return
        try:
            rms_l, pk_l, dc_l, fr_l = float(kv.get("RMS_L", "-96")), float(kv.get("PK_L", "-96")), float(kv.get("DC_L", "0")), float(kv.get("FREQ_L", "0"))
            rms_r, pk_r, dc_r, fr_r = float(kv.get("RMS_R", "-96")), float(kv.get("PK_R", "-96")), float(kv.get("DC_R", "0")), float(kv.get("FREQ_R", "0"))
            clip = (kv.get("CLIP", "0") == "1")
            mask = int(kv.get("ACT_MASK", "0"), 16)

            self.rx_rms_l_var.set(f"{rms_l:5.1f} dB")
            self.rx_pk_l_var.set(f"{pk_l:5.1f}")
            self.rx_dc_l_var.set(f"{dc_l:+.3f}")
            self.rx_freq_l_var.set(f"{fr_l:.1f} Hz" if fr_l > 0 else "-- Hz")
            self.rx_hex_l_var.set(f"0x{kv.get('HEX_L', '00000000')}")

            self.rx_rms_r_var.set(f"{rms_r:5.1f} dB")
            self.rx_pk_r_var.set(f"{pk_r:5.1f}")
            self.rx_dc_r_var.set(f"{dc_r:+.3f}")
            self.rx_freq_r_var.set(f"{fr_r:.1f} Hz" if fr_r > 0 else "-- Hz")
            self.rx_hex_r_var.set(f"0x{kv.get('HEX_R', '00000000')}")

            self.rx_clip_var.set("CLIP!" if clip else "OK")
            self.lbl_clip.config(bg="#dc2626" if clip else "#16a34a")

            act = [f"S{i}" for i in range(16) if (mask & (1 << i))]
            self.rx_slots_act_var.set(f"Active Slots: {', '.join(act) if act else 'None'}")
            self.draw_rx_vu_meters(rms_l, pk_l, rms_r, pk_r)
        except Exception:
            pass

    def handle_wav_begin_line(self, line: str):
        kv = self.parse_kv(line[10:])
        self._wav_rx_active = True
        self._wav_sr = int(kv.get("SR", "48000"))
        self._wav_ch = int(kv.get("CH", "2"))
        self._wav_expected_bytes = int(kv.get("BYTES", "0"))
        self._wav_expected_chunks = max(1, int(kv.get("CHUNKS", "1")))
        self._wav_chunks = {}
        self.rec_progress_var.set(0.0)
        self.rec_status_var.set(f"Downloading {self._wav_expected_bytes // 1024} KB...")

    def handle_wav_data_line(self, line: str):
        if not self._wav_rx_active:
            return
        parts = line.split(" ", 2)
        if len(parts) < 3:
            return
        try:
            seq = int(parts[1])
            self._wav_chunks[seq] = base64.b64decode(parts[2])
            pct = min(100.0, (len(self._wav_chunks) * 100.0) / float(self._wav_expected_chunks))
            self.rec_progress_var.set(pct)
            if seq % 15 == 0:
                self.rec_status_var.set(f"Downloading {pct:.0f}%...")
        except Exception:
            pass

    def handle_wav_end_line(self, line: str):
        if not self._wav_rx_active:
            return
        self._wav_rx_active = False
        pcm = b"".join(self._wav_chunks[i] for i in sorted(self._wav_chunks.keys()))
        if not pcm:
            self.rec_status_var.set("Download empty!")
            return
        tmp = os.path.join(tempfile.gettempdir(), "esp32_i2s_rx_latest.wav")
        try:
            with wave.open(tmp, "wb") as wf:
                wf.setnchannels(self._wav_ch)
                wf.setsampwidth(2)
                wf.setframerate(self._wav_sr)
                wf.writeframes(pcm)
            self._last_wav_path = tmp
            self._last_wav_sr = self._wav_sr
            n16 = len(pcm) // 2
            vals = struct.unpack(f"<{n16}h", pcm[:n16 * 2])
            if self._wav_ch == 1:
                self._last_wav_samples_l = [v / 32768.0 for v in vals]
                self._last_wav_samples_r = []
            else:
                self._last_wav_samples_l = [vals[i] / 32768.0 for i in range(0, len(vals) - 1, 2)]
                self._last_wav_samples_r = [vals[i + 1] / 32768.0 for i in range(0, len(vals) - 1, 2)]
            self.rec_progress_var.set(100.0)
            dur = len(self._last_wav_samples_l) / float(max(1, self._wav_sr))
            self.rec_status_var.set(f"Ready! {self._wav_sr} Hz, {self._wav_ch}ch, {dur:.2f}s")
            self.set_footer(f"✅ WAV received ({dur:.2f}s @ {self._wav_sr} Hz) — click ▶ Play on PC to listen.")
            self.draw_wav_plots()
        except Exception as e:
            self.rec_status_var.set(f"WAV error: {e}")

    # ==================== Log & Footer ====================
    def set_footer(self, msg: str):
        self.footer_var.set(msg)

    def log(self, msg: str):
        ts = time.strftime("%H:%M:%S")
        self.log_text.config(state="normal")
        self.log_text.insert("end", f"[{ts}] {msg}\n")
        self.log_text.see("end")
        self.log_text.config(state="disabled")

    def clear_log(self):
        self.log_text.config(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.config(state="disabled")

    def on_close(self):
        self.stop_wav_on_pc()
        self.save_config()
        if self.ser and self.ser.is_open:
            try:
                self.read_thread_running = False
                self.ser.close()
            except Exception:
                pass
        self.destroy()


if __name__ == "__main__":
    app = ESP32I2STool()
    app.mainloop()
