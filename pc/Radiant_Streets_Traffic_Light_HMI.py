import tkinter as tk
from tkinter import ttk
import serial
import serial.tools.list_ports
import threading
import queue
import os
import csv
import time
from datetime import datetime

# ===========================================================================
#  Traffic Light HMI
#
#  Connect   = live view only. Nothing is saved.
#  Start test / Stop test = save a log (CSV) of everything between the two.
#
#  Every light the monitor hears gets its own panel, numbered 0 (southern) or
#  1 (northern) by the order of MACList in Communication.cpp. Use the "Lights"
#  button to choose which panels are shown (all lights are always logged).
# ===========================================================================

# ---- SETTINGS -------------------------------------------------------------
# Where the lights are. Light 0 (first entry in MACList in Communication.cpp)
# is south of light 1 (second entry):
#   (0, "south", 1)  =  "light 0 is south of light 1"
# Used to time hand-offs (Latency test) and to label the panels. If the list
# is wrong the lights still show; only hand-off timing is affected.
NEIGHBORS = [
    (0, "south", 1),
]

# Optional name shown next to each light number.
LIGHT_NAMES = {0: "southern", 1: "northern"}

# Where test logs are saved.
LOG_DIR = os.path.join(os.path.expanduser("~"), "Documents", "PLC-Logs")

# A light that has sent nothing for this long is marked "no signal".
NO_SIGNAL_AFTER_S = 3.0
# ---- END OF SETTINGS ------------------------------------------------------

# Telemetry line format printed by the monitor ESP32 (one line per packet):
#   $,ms,light,status,color,arrN,arrE,arrS,arrW,depN,depE,depS,depW,recv,exp,mon_ms
# Distances are raw mm (65535 = sensor FAIL). Lines starting with '#' are
# monitor diagnostics. Anything else is ignored.
TELEMETRY_FIELDS = 15          # 16 with the monitor's arrival time (mon_ms)
SENSOR_FAIL = 0xFFFF
DIRECTIONS = ("north", "east", "south", "west")
OPPOSITE = {"north": "south", "south": "north", "east": "west", "west": "east"}
DEPARTURE_BIT = {"north": 5, "east": 4, "south": 3, "west": 2}      # status bits
SECONDARY_BIT = {"north": 7, "south": 7, "east": 6, "west": 6}      # NS / EW secondary arrival
# Colour-byte flags set by the lights (bits 0-3 are green, yellow, red, axis)
COLOR_FLAGS = ((5, "restarted after brown-out"), (6, "settings problem"), (7, "link problem"))

# CSV columns written for every light, as L<number>_<name>
INFO_COLS = ("Uptime", "Recv", "Exp", "Loss_Pct", "Axis", "ColorBits", "StatusBits")
SENSOR_COLS = tuple(f"{d}_{r}" for d in ("North", "South", "East", "West") for r in ("Arr", "Dep"))
TEST_COLS = ("Test", "Lane_Position", "Placed_Distance_cm", "Target_Sensor",
             "Object_Size", "Object_Color", "Pass_Mark", "Condition", "Link_Distance_m")


def handoff_pairs():
    """{(sending light, its departure bit): (receiving light, its secondary-arrival bit)} from NEIGHBORS."""
    pairs = {}
    for a, side, b in NEIGHBORS:
        side = side.lower()
        if side not in OPPOSITE or a == b:
            continue
        # "a is south of b": b's South departures go to a, a's North departures go to b
        pairs[(b, DEPARTURE_BIT[side])] = (a, SECONDARY_BIT[side])
        pairs[(a, DEPARTURE_BIT[OPPOSITE[side]])] = (b, SECONDARY_BIT[side])
    return pairs


def light_title(light):
    name = LIGHT_NAMES.get(light)
    return f"Light {light}" + (f" ({name})" if name else "")


def neighbor_text(light):
    """Where this light sits, e.g. 'south of light 2'."""
    out = []
    for a, side, b in NEIGHBORS:
        if a == light:
            out.append(f"{side} of light {b}")
        elif b == light:
            out.append(f"{OPPOSITE.get(side, '?')} of light {a}")
    return ", ".join(out) if out else "no neighbours listed"


def parse_telemetry_line(line):
    """Return a dict for a valid telemetry line, or None if it is malformed."""
    if not line.startswith("$,"):
        return None
    parts = line.split(",")
    if len(parts) not in (TELEMETRY_FIELDS, TELEMETRY_FIELDS + 1):
        return None
    try:
        v = [int(p) for p in parts[1:]]
    except ValueError:
        return None

    ms, light, status, color = v[0], v[1], v[2], v[3]
    arr = v[4:8]
    dep = v[8:12]
    recv, exp = v[12], v[13]
    mon_ms = v[14] if len(v) > 14 else None   # monitor's clock when the packet arrived

    if not (0 <= light <= 254) or not (0 <= status <= 255) or not (0 <= color <= 255):
        return None
    if ms < 0 or any(not (0 <= x <= 0xFFFF) for x in arr + dep):
        return None

    return {
        "ms": ms, "light": light, "status": status, "color": color,
        "arr": dict(zip(DIRECTIONS, arr)),
        "dep": dict(zip(DIRECTIONS, dep)),
        "recv": recv, "exp": exp, "mon_ms": mon_ms,
    }


def format_uptime(ms):
    s, ms = divmod(ms, 1000)
    m, s = divmod(s, 60)
    h, m = divmod(m, 60)
    return f"{h:02d}:{m:02d}:{s:02d}.{ms:03d}"


def format_mm_as_cm(raw):
    return "FAIL" if raw == SENSOR_FAIL else f"{raw / 10.0:.1f}"


class TrafficHMI:
    def __init__(self, root):
        self.root = root
        self.root.title("Traffic Light HMI Monitor")
        # open at a size that fits the screen (13" laptops at 125-150% scaling included)
        sw, sh = self.root.winfo_screenwidth(), self.root.winfo_screenheight()
        self.root.geometry(f"{min(1350, sw - 40)}x{min(760, sh - 90)}+10+10")
        self.root.configure(bg="#1e1e1e")

        self.serial_port = None
        self.is_connected = False
        self.rx_queue = queue.Queue()  # reader thread -> GUI thread

        # Logging setup
        self.log_dir = LOG_DIR
        self.logging = False        # True between Start test and Stop test
        self.log_lights = []        # lights that have columns in the current log
        self.log_rows = []          # rows written so far (kept so a light that shows up late can be added)
        self.csv_file = None
        self.csv_writer = None
        self.csv_path = None
        self.last_log_time = 0

        # Test names used to prefix the CSV file name (applied when the file is closed)
        self.test_options = {
            "Car Detection": ["Size test", "Distance test", "Passthrough test"],
            "Communication": ["Packet volume test", "Link robustness test", "Latency test"],
        }
        # Size test objects: label -> file-name/CSV token, and the colors each size comes in
        self.size_choices = {"8×8 cm": "8x8", "5×5 cm": "5x5"}
        self.color_choices = ["Black", "Gray", "White", "Gold"]
        self.colors_for_size = {"8x8": ["Black", "Gray", "White", "Gold"], "5x5": ["Black", "White"]}
        self.objects_seen = set()   # (size, color) logged during this run
        self.pass_count = 0         # Passthrough test: number of passes marked this run
        # Link robustness test conditions (label -> file-name token)
        self.condition_choices = {"Baseline": "Baseline", "Blocked": "Blocked",
                                  "Interference": "Interference", "Range": "Range"}
        # Latency: a departure toward a neighbour should raise that neighbour's Secondary arrival bit
        self.handoffs = handoff_pairs()
        self.latency_window_s = 5.0
        self.prev_status = {}        # light -> last status byte
        self.lat_pending = {}        # (target light, secondary bit) -> time the departure was seen
        self.recent_secondary = {}   # (light, secondary bit) -> Secondary arrivals not yet matched to a departure
        self.latency_lookback_s = 1.0            # slow telemetry can report the arrival before the departure
        self.latencies_ms = []
        self.latency_misses = 0
        self.raw_file = None
        self.raw_writer = None
        self.raw_path = None
        # Where the car sits across its lane (Distance test). Label -> file-name token.
        self.lane_choices = {"Left edge": "Left", "Center": "Center", "Right edge": "Right"}
        # Which sensor's lane the car is placed in (Distance test). Label -> CSV column name.
        # Sensor dropdown lists one light's 8 sensors; the Light dropdown picks the light
        self.sensor_labels = [f"{d} {r}" for d in ("North", "East", "South", "West") for r in ("Arr", "Dep")]
        # Fixed distances for the Distance test (cm from the light). Edit this list to change them.
        self.distance_choices = ["0", "10", "20", "30"]
        self.positions_seen = set()  # (lane, distance, target) logged during this run

        # One entry per light heard so far (created by get_node)
        self.node_data = {}
        self.panels = {}            # light -> panel frame
        self.light_shown = {}       # light -> BooleanVar (the "Lights" list)
        self.last_seen = {}         # light -> time its last packet arrived

        self.setup_styles()
        self.create_widgets()
        self.check_signal()

    def setup_styles(self):
        style = ttk.Style()
        style.theme_use("clam")
        style.configure("TLabel", background="#1e1e1e", foreground="#ffffff", font=("Segoe UI", 10))
        style.configure("Header.TLabel", font=("Segoe UI", 13, "bold"), foreground="#4fc3f7")
        style.configure("Card.TFrame", background="#2d2d2d")

    def create_widgets(self):
        # Top Connection Frame (Fixed at top)
        conn_frame = ttk.Frame(self.root, padding=(10, 6))
        conn_frame.pack(fill=tk.X, padx=10, pady=(4, 2))

        ttk.Label(conn_frame, text="COM Port:").pack(side=tk.LEFT, padx=5)
        
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo = ttk.Combobox(conn_frame, values=ports, width=15)
        if ports:
            self.port_combo.current(0)
        self.port_combo.pack(side=tk.LEFT, padx=5)

        self.connect_btn = tk.Button(conn_frame, text="Connect", command=self.toggle_connection, 
                                     bg="#4caf50", fg="white", font=("Segoe UI", 10, "bold"), relief=tk.FLAT, padx=10)
        self.connect_btn.pack(side=tk.LEFT, padx=10)

        # Connecting only shows live data. A log is saved between Start test and Stop test.
        self.test_btn = tk.Button(conn_frame, text="Start test", command=self.toggle_test, state=tk.DISABLED,
                                  bg="#1565c0", fg="white", disabledforeground="#9e9e9e",
                                  font=("Segoe UI", 10, "bold"), relief=tk.FLAT, padx=10)
        self.test_btn.pack(side=tk.LEFT, padx=(0, 10))

        # Which lights are shown. Every light that is heard is added to this list.
        self.lights_btn = tk.Menubutton(conn_frame, text="Lights (0) \u25be", bg="#383838", fg="white",
                                        activebackground="#4a4a4a", activeforeground="white", relief=tk.FLAT,
                                        font=("Segoe UI", 10, "bold"), padx=10, pady=3)
        self.lights_menu = tk.Menu(self.lights_btn, tearoff=0)
        self.lights_menu.add_command(label="Show all", command=self.show_all_lights)
        self.lights_menu.add_separator()
        self.lights_btn.config(menu=self.lights_menu)
        self.lights_btn.pack(side=tk.LEFT, padx=(0, 10))

        # Trial run: tap any time before stopping the test; the file is saved as TRIAL_... and the
        # parser skips it unless asked. Resets after each save.
        self.trial_var = tk.BooleanVar(value=False)
        self.trial_btn = tk.Checkbutton(conn_frame, text="Trial run", variable=self.trial_var, indicatoron=0,
                                        bg="#383838", fg="white", selectcolor="#c62828",
                                        activebackground="#4a4a4a", activeforeground="white", relief=tk.FLAT,
                                        bd=0, padx=12, pady=4, font=("Segoe UI", 10, "bold"), cursor="hand2",
                                        command=self.on_trial_toggle)
        self.trial_btn.pack(side=tk.LEFT, padx=(4, 10))

        self.status_label = ttk.Label(conn_frame, text="Status: Disconnected", foreground="#ef5350", font=("Segoe UI", 10, "bold"))
        self.status_label.pack(side=tk.RIGHT, padx=5)

        # Test naming row: prefixes the CSV file name when you disconnect
        test_frame = ttk.Frame(self.root, padding=(10, 0, 10, 5))
        test_frame.pack(fill=tk.X, padx=10)

        ttk.Label(test_frame, text="Test:").pack(side=tk.LEFT, padx=5)

        self.category_var = tk.StringVar(value="None (default)")
        self.category_combo = ttk.Combobox(test_frame, textvariable=self.category_var, state="readonly", width=16,
                                           values=["None (default)"] + list(self.test_options))
        self.category_combo.pack(side=tk.LEFT, padx=5)
        self.category_combo.bind("<<ComboboxSelected>>", self.on_category_change)

        self.test_var = tk.StringVar()
        self.test_combo = ttk.Combobox(test_frame, textvariable=self.test_var, state="disabled", width=20, values=[])
        self.test_combo.pack(side=tk.LEFT, padx=5)
        self.test_combo.bind("<<ComboboxSelected>>", self.on_test_change)

        # Extra options for the selected test (shown/hidden as needed)
        self.options_frame = ttk.Frame(test_frame)
        self.options_frame.pack(side=tk.LEFT, padx=5)

        self.size_var = tk.StringVar()
        self.color_var = tk.StringVar()
        self.distance_var = tk.StringVar()
        self.distance_entry = ttk.Entry(self.options_frame, textvariable=self.distance_var, width=8)
        self.distance_unit = ttk.Label(self.options_frame, text="cm")
        self.lane_var = tk.StringVar()

        # Distance test: one-tap buttons for distance and lane position (the selected one stays lit)
        def toggle_style(on_color):
            return dict(indicatoron=0, bg="#383838", fg="white", selectcolor=on_color,
                        activebackground="#4a4a4a", activeforeground="white", relief=tk.FLAT, bd=0,
                        padx=9, pady=3, font=("Segoe UI", 9, "bold"), cursor="hand2")
        self.distance_btns = tk.Frame(self.options_frame, bg="#1e1e1e")
        for d in self.distance_choices:
            tk.Radiobutton(self.distance_btns, text=f"{d} cm", variable=self.distance_var, value=d,
                           tristatevalue="__none__", **toggle_style("#2e7d32")).pack(side=tk.LEFT, padx=1)
        self.lane_btns = tk.Frame(self.options_frame, bg="#1e1e1e")
        for label in self.lane_choices:
            tk.Radiobutton(self.lane_btns, text=label, variable=self.lane_var, value=label,
                           tristatevalue="__none__", **toggle_style("#1565c0")).pack(side=tk.LEFT, padx=1)

        # Sensor stays a dropdown (16 choices); picking one ends "Car moving"
        self.target_light = tk.StringVar(value="")
        self.light_btns = ttk.Frame(self.options_frame)
        ttk.Label(self.light_btns, text="Light:").pack(side=tk.LEFT, padx=(0, 3))
        self.target_light_combo = ttk.Combobox(self.light_btns, textvariable=self.target_light, state="readonly",
                                               width=4, values=[])
        self.target_light_combo.pack(side=tk.LEFT)
        self.target_light_combo.bind("<<ComboboxSelected>>", lambda e: self.on_light_change())
        self.target_var = tk.StringVar()
        self.target_combo = ttk.Combobox(self.options_frame, textvariable=self.target_var, state="readonly",
                                         width=10, values=self.sensor_labels)
        self.target_combo.bind("<<ComboboxSelected>>", self.on_target_selected)

        # Car moving: while lit, rows log no sensor, so walking the car between lanes isn't scored
        self.moving_var = tk.BooleanVar(value=False)
        self.moving_btn = tk.Checkbutton(self.options_frame, text="Car moving", variable=self.moving_var,
                                         **toggle_style("#b26a00"))

        # Size test: object size and color buttons (5x5 only comes in black and white)
        self.size_btns = tk.Frame(self.options_frame, bg="#1e1e1e")
        for label, token in self.size_choices.items():
            tk.Radiobutton(self.size_btns, text=label, variable=self.size_var, value=token,
                           tristatevalue="__none__", command=self.on_size_change,
                           **toggle_style("#2e7d32")).pack(side=tk.LEFT, padx=1)
        self.color_btns = tk.Frame(self.options_frame, bg="#1e1e1e")
        self.color_buttons = {}
        for c in self.color_choices:
            b = tk.Radiobutton(self.color_btns, text=c, variable=self.color_var, value=c,
                               tristatevalue="__none__", disabledforeground="#6b6b6b",
                               **toggle_style("#1565c0"))
            b.pack(side=tk.LEFT, padx=1)
            self.color_buttons[c] = b

        # Passthrough test: press once per pass; it logs a time stamp the parser checks around
        self.pass_btn = tk.Button(self.options_frame, text="Mark pass  (0)", command=self.mark_pass,
                                  bg="#6a1b9a", fg="white", activebackground="#8e24aa", activeforeground="white",
                                  relief=tk.FLAT, bd=0, padx=14, pady=3, font=("Segoe UI", 9, "bold"), cursor="hand2")

        # Link robustness test: which condition the lights are in right now (changeable mid-run)
        self.condition_var = tk.StringVar()
        self.conditions_seen = set()
        self.condition_btns = tk.Frame(self.options_frame, bg="#1e1e1e")
        for c in self.condition_choices:
            tk.Radiobutton(self.condition_btns, text=c, variable=self.condition_var, value=c,
                           tristatevalue="__none__", **toggle_style("#2e7d32")).pack(side=tk.LEFT, padx=1)

        # Latency test: live readout of departure -> other light's Secondary arrival
        self.latency_label = ttk.Label(self.options_frame, text="Latency: trigger a departure toward a neighbouring light",
                                       font=("Segoe UI", 10, "bold"), foreground="#4fc3f7")
        self.latency_reset_btn = tk.Button(self.options_frame, text="Reset", command=self.reset_latency,
                                           bg="#383838", fg="white", activebackground="#4a4a4a",
                                           activeforeground="white", relief=tk.FLAT, bd=0, padx=10, pady=3,
                                           font=("Segoe UI", 9, "bold"), cursor="hand2")

        # Scrollable Main Container for Dual Nodes
        container = ttk.Frame(self.root)
        container.pack(fill=tk.BOTH, expand=True, padx=10, pady=(2, 4))

        canvas = tk.Canvas(container, bg="#1e1e1e", highlightthickness=0)
        scrollbar = ttk.Scrollbar(container, orient="vertical", command=canvas.yview)
        scrollable_frame = ttk.Frame(canvas, style="Card.TFrame")

        scrollable_frame.bind(
            "<Configure>",
            lambda e: canvas.configure(scrollregion=canvas.bbox("all"))
        )

        win_id = canvas.create_window((0, 0), window=scrollable_frame, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)
        # stretch the panels to the window width (scrolling stays as a fallback for small windows)
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(win_id, width=e.width))

        canvas.pack(side="left", fill="both", expand=True)
        scrollbar.pack(side="right", fill="y")

        # Mousewheel support for smooth scrolling
        def _on_mousewheel(event):
            canvas.yview_scroll(int(-1 * (event.delta / 120)), "units")
        canvas.bind_all("<MouseWheel>", _on_mousewheel)

        # One panel per light, added as each light is heard (see add_light)
        self.panels_wrapper = ttk.Frame(scrollable_frame, style="Card.TFrame")
        self.panels_wrapper.pack(fill=tk.BOTH, expand=True, padx=4, pady=2)
        self.placeholder = tk.Label(self.panels_wrapper, bg="#2d2d2d", fg="#9e9e9e", font=("Segoe UI", 11),
                                    text="No lights yet. Connect to the monitor; each light appears here when it is heard.",
                                    pady=40)
        self.monitor_label = ttk.Label(test_frame, text="", foreground="#9e9e9e", font=("Segoe UI", 9))
        self.monitor_label.pack(side=tk.RIGHT, padx=5)
        self.relayout_panels()

    def create_node_panel(self, parent, light):
        # Compact layout so two lights fit side by side on a 13" laptop screen without scrolling
        panel = ttk.Frame(parent, style="Card.TFrame", padding=(10, 6))

        head = ttk.Frame(panel, style="Card.TFrame")
        head.pack(fill=tk.X)
        ttk.Label(head, text=light_title(light), style="Header.TLabel", background="#2d2d2d").pack(side=tk.LEFT)
        ttk.Label(head, text=neighbor_text(light), background="#2d2d2d", foreground="#9e9e9e",
                  font=("Segoe UI", 9)).pack(side=tk.LEFT, padx=(8, 0))
        lbl_uptime = ttk.Label(head, text="Uptime: --:--:--.---", font=("Segoe UI", 10), background="#2d2d2d")
        lbl_uptime.pack(side=tk.RIGHT)

        line2 = ttk.Frame(panel, style="Card.TFrame")
        line2.pack(fill=tk.X, pady=(2, 0))
        lbl_pkts = ttk.Label(line2, text="Pkts: Recv: 0 | Exp: 0 | Loss: 0.0% (0)", font=("Segoe UI", 10), background="#2d2d2d")
        lbl_pkts.pack(side=tk.LEFT)
        # live / no signal, plus any problem the light reports about itself
        lbl_signal = ttk.Label(line2, text="", font=("Segoe UI", 9, "bold"), background="#2d2d2d")
        lbl_signal.pack(side=tk.RIGHT)

        info_frame = ttk.Frame(panel, style="Card.TFrame")
        info_frame.pack(fill=tk.X, pady=(1, 0))
        lbl_axis = ttk.Label(info_frame, text="Active Axis (DIR): --", font=("Segoe UI", 10, "bold"), foreground="#4fc3f7", background="#2d2d2d")
        lbl_axis.pack(side=tk.LEFT)
        lbl_color = ttk.Label(info_frame, text="Color Bits: --------", font=("Consolas", 9), foreground="#ffb74d", background="#2d2d2d")
        lbl_color.pack(side=tk.RIGHT)

        # Status Variable Breakdown (2-Column Grid)
        status_container = tk.LabelFrame(panel, text=" Status Variable Breakdown ", bg="#2d2d2d", fg="#4fc3f7", font=("Segoe UI", 9, "bold"), bd=1, relief=tk.GROOVE, padx=5, pady=2)
        status_container.pack(fill=tk.X, pady=(4, 4))

        left_status_col = tk.Frame(status_container, bg="#2d2d2d")
        left_status_col.pack(side=tk.LEFT, fill=tk.X, expand=True)
        right_status_col = tk.Frame(status_container, bg="#2d2d2d")
        right_status_col.pack(side=tk.RIGHT, fill=tk.X, expand=True, padx=(10, 0))

        status_labels = {}
        left_bits = [
            ("NS Sec Arr (Bit 7)", 7),
            ("North Dep  (Bit 5)", 5),
            ("South Dep  (Bit 3)", 3),
            ("NS Pri Arr (Bit 1)", 1)
        ]
        right_bits = [
            ("EW Sec Arr (Bit 6)", 6),
            ("East Dep   (Bit 4)", 4),
            ("West Dep   (Bit 2)", 2),
            ("EW Pri Arr (Bit 0)", 0)
        ]

        for col, bit_list in ((left_status_col, left_bits), (right_status_col, right_bits)):
            for text, bit_idx in bit_list:
                row_f = tk.Frame(col, bg="#2d2d2d")
                row_f.pack(anchor=tk.W, fill=tk.X)
                tk.Label(row_f, text=f"{text}:", bg="#2d2d2d", fg="white", font=("Segoe UI", 9), anchor="w").pack(side=tk.LEFT, fill=tk.X, expand=True)
                val_lbl = tk.Label(row_f, text="0", bg="#383838", fg="#ff5252", font=("Consolas", 10, "bold"), width=3, relief=tk.SUNKEN, bd=1)
                val_lbl.pack(side=tk.RIGHT, padx=2, pady=1)
                status_labels[bit_idx] = val_lbl

        # Spatial & LED Grid (North, South, East, West): compact boxes, name beside the lights
        grid_frame = ttk.Frame(panel, style="Card.TFrame")
        grid_frame.pack(expand=True)

        sensor_labels = {}
        led_elements = {}
        directions = [("North", 0, 1), ("West", 1, 0), ("East", 1, 2), ("South", 2, 1)]

        for name, r, c in directions:
            box = tk.Frame(grid_frame, bg="#383838", bd=2, relief=tk.GROOVE, padx=6, pady=3)
            box.grid(row=r, column=c, padx=4, pady=2)

            top = tk.Frame(box, bg="#383838")
            top.pack(fill=tk.X)
            tk.Label(top, text=name, bg="#383838", fg="#4fc3f7", font=("Segoe UI", 10, "bold"),
                     width=5, anchor="w").pack(side=tk.LEFT)

            # LED Canvas (R, Y, G)
            canvas = tk.Canvas(top, width=80, height=26, bg="#383838", highlightthickness=0)
            canvas.pack(side=tk.LEFT, padx=(4, 0))

            r_led = canvas.create_oval(3, 3, 25, 25, fill="#ff5252", outline="#ff5252", width=1)
            canvas.create_text(14, 14, text="R", fill="white", font=("Segoe UI", 8, "bold"))

            y_led = canvas.create_oval(29, 3, 51, 25, fill="#5c5521", outline="#ffeb3b", width=1)
            canvas.create_text(40, 14, text="Y", fill="white", font=("Segoe UI", 8, "bold"))

            g_led = canvas.create_oval(55, 3, 77, 25, fill="#224d25", outline="#66bb6a", width=1)
            canvas.create_text(66, 14, text="G", fill="white", font=("Segoe UI", 8, "bold"))

            led_elements[name.lower()] = {"canvas": canvas, "r": r_led, "y": y_led, "g": g_led}

            bottom = tk.Frame(box, bg="#383838")
            bottom.pack(fill=tk.X)
            arr_lbl = tk.Label(bottom, text="Arr: -- cm", bg="#383838", fg="white", font=("Consolas", 9))
            arr_lbl.pack(anchor=tk.W)
            dep_lbl = tk.Label(bottom, text="Dep: -- cm", bg="#383838", fg="white", font=("Consolas", 9))
            dep_lbl.pack(anchor=tk.W)

            sensor_labels[name.lower()] = {"arr": arr_lbl, "dep": dep_lbl}

        panel.ui_refs = {
            "uptime": lbl_uptime, "pkts": lbl_pkts, "axis": lbl_axis, "signal": lbl_signal,
            "color": lbl_color, "status_labels": status_labels,
            "sensors": sensor_labels, "leds": led_elements
        }
        return panel

    # ----- Lights: one panel per light, added when first heard -----------
    def get_node(self, light):
        """Data for one light; the first packet from a new light creates its panel."""
        if light not in self.node_data:
            self.node_data[light] = {
                "uptime": "00:00:00", "recv": 0, "exp": 0, "loss": "0.0%", "loss_cnt": 0, "axis": 0,
                "color_bits": "00000000", "status_bits": "00000000",
                "sensors": {d: {"arr": "0", "dep": "0"} for d in DIRECTIONS}}
            self.add_light(light)
        return self.node_data[light]

    def add_light(self, light):
        self.panels[light] = self.create_node_panel(self.panels_wrapper, light)
        self.light_shown[light] = tk.BooleanVar(value=True)
        self.lights_menu.add_checkbutton(label=light_title(light), variable=self.light_shown[light],
                                         command=self.relayout_panels)
        self.target_light_combo.config(values=[str(L) for L in sorted(self.node_data)])
        if not self.target_light.get():
            self.target_light.set(str(min(self.node_data)))
        self.relayout_panels()

    def show_all_lights(self):
        for var in self.light_shown.values():
            var.set(True)
        self.relayout_panels()

    def relayout_panels(self):
        """Lay the ticked lights out in a grid: 1, 2 or 3 across depending on how many there are."""
        shown = [L for L in sorted(self.panels) if self.light_shown[L].get()]
        for panel in self.panels.values():
            panel.grid_forget()
        self.placeholder.grid_forget()
        cols = 1 if len(shown) <= 1 else (2 if len(shown) <= 4 else 3)
        for c in range(3):
            self.panels_wrapper.columnconfigure(c, weight=1 if c < cols else 0, uniform="lights" if c < cols else "")
        for i, L in enumerate(shown):
            self.panels[L].grid(row=i // cols, column=i % cols, sticky="nsew", padx=4, pady=4)
        if not shown:
            self.placeholder.config(text="No lights yet. Connect to the monitor; each light appears here when it is heard."
                                    if not self.panels else "All lights are hidden. Tick one in the Lights list.")
            self.placeholder.grid(row=0, column=0, sticky="nsew")
        self.lights_btn.config(text=f"Lights ({len(shown)}/{len(self.panels)}) \u25be")

    def check_signal(self):
        """Once a second: mark lights that have gone quiet, and show problems they report."""
        now = time.time()
        for light, panel in self.panels.items():
            age = now - self.last_seen.get(light, 0)
            color = int(self.node_data[light]["color_bits"], 2)
            flags = [text for bit, text in COLOR_FLAGS if (color >> bit) & 1]
            if not self.is_connected or age > NO_SIGNAL_AFTER_S:
                text, fg = ("no signal" if not self.is_connected else f"no signal for {age:.0f} s"), "#ef5350"
            elif flags:
                text, fg = "live, " + ", ".join(flags), "#ffb74d"
            else:
                text, fg = "live", "#66bb6a"
            panel.ui_refs["signal"].config(text=text, foreground=fg)
        self.root.after(1000, self.check_signal)

    def toggle_connection(self):
        if not self.is_connected:
            port = self.port_combo.get()
            if not port:
                return
            try:
                self.serial_port = serial.Serial(port, 115200, timeout=1, dsrdtr=False, rtscts=False)
                self.serial_port.dtr = False
                self.serial_port.rts = False
                self.is_connected = True
                self.connect_btn.config(text="Disconnect", bg="#ef5350")
                self.test_btn.config(state=tk.NORMAL)
                self.status_label.config(text=f"Status: Connected ({port}), live view, not saving", foreground="#66bb6a")

                self.rx_queue = queue.Queue()
                self.thread = threading.Thread(target=self.read_serial, daemon=True)
                self.thread.start()
                self.poll_queue()
            except Exception as e:
                self.is_connected = False
                self.status_label.config(text=f"Error: {e}", foreground="#ef5350")
        else:
            if self.logging:
                self.stop_test()                 # a test in progress is saved first
            self.is_connected = False
            if self.serial_port and self.serial_port.is_open:
                self.serial_port.close()
            self.connect_btn.config(text="Connect", bg="#4caf50")
            self.test_btn.config(state=tk.DISABLED)
            saved = self.status_label.cget("text")
            self.status_label.config(text="Status: Disconnected" + (f" ({saved[8:]})" if saved.startswith("Status: Test saved") else ""),
                                     foreground="#ef5350")

    # ----- Start / stop a test (this is what saves a log) ---------------
    def toggle_test(self):
        if self.logging:
            self.stop_test()
        else:
            self.start_test()

    def start_test(self):
        if not self.is_connected or self.logging:
            return
        try:
            self.init_csv_log()
        except OSError as e:
            self.status_label.config(text=f"Could not start the log: {e}", foreground="#ef5350")
            return
        self.logging = True
        self.last_log_time = 0
        self.test_btn.config(text="Stop test", bg="#c62828")
        self.status_label.config(text=f"Status: TEST RUNNING, saving to {os.path.basename(self.csv_path)}",
                                 foreground="#ffb74d")

    def stop_test(self):
        if not self.logging:
            return
        self.logging = False
        self.test_btn.config(text="Start test", bg="#1565c0")
        self.status_label.config(text="Status: Test saved", foreground="#66bb6a")
        self.finalize_csv_log()

    def on_category_change(self, event=None):
        category = self.category_var.get()
        tests = self.test_options.get(category, [])
        self.test_combo.config(values=tests, state="readonly" if tests else "disabled")
        self.test_var.set("")
        self.on_test_change()

    def on_test_change(self, event=None):
        """Show only the extra inputs that the selected test needs."""
        for w in (self.size_btns, self.color_btns, self.pass_btn, self.distance_entry, self.distance_unit,
                  self.distance_btns, self.lane_btns, self.light_btns, self.target_combo, self.moving_btn,
                  self.condition_btns, self.latency_label, self.latency_reset_btn):
            w.pack_forget()
        self.size_var.set("")
        self.color_var.set("")
        self.distance_var.set("")
        self.lane_var.set("")
        self.target_var.set("")
        self.moving_var.set(False)
        self.condition_var.set("")

        test = self.test_var.get()
        self.on_size_change()
        if test == "Size test":
            # object buttons plus the sensor the object sits under; all changeable mid-run
            self.size_btns.pack(side=tk.LEFT, padx=3)
            self.color_btns.pack(side=tk.LEFT, padx=(10, 3))
            self.light_btns.pack(side=tk.LEFT, padx=(10, 2))
            self.target_combo.pack(side=tk.LEFT, padx=(2, 3))
            self.moving_btn.pack(side=tk.LEFT, padx=(6, 3))
        elif test == "Passthrough test":
            self.pass_btn.pack(side=tk.LEFT, padx=3)
        elif test == "Link robustness test":
            # condition buttons, plus the distance between the lights in meters (optional)
            self.condition_btns.pack(side=tk.LEFT, padx=3)
            self.distance_unit.config(text="m apart")
            self.distance_entry.pack(side=tk.LEFT, padx=(12, 3))
            self.distance_unit.pack(side=tk.LEFT)
        elif test == "Latency test":
            self.reset_latency()
            self.latency_label.pack(side=tk.LEFT, padx=6)
            self.latency_reset_btn.pack(side=tk.LEFT, padx=6)
        elif test == "Distance test":
            # buttons for distance and lane, dropdown for sensor: all changeable mid-run
            self.distance_btns.pack(side=tk.LEFT, padx=3)
            self.lane_btns.pack(side=tk.LEFT, padx=(10, 3))
            self.light_btns.pack(side=tk.LEFT, padx=(10, 2))
            self.target_combo.pack(side=tk.LEFT, padx=(2, 3))
            self.moving_btn.pack(side=tk.LEFT, padx=(6, 3))

    def on_size_change(self):
        """Only offer the colors the selected size comes in."""
        allowed = self.colors_for_size.get(self.size_var.get(), self.color_choices)
        for c, b in self.color_buttons.items():
            b.config(state=tk.NORMAL if c in allowed else tk.DISABLED)
        if self.color_var.get() and self.color_var.get() not in allowed:
            self.color_var.set("")

    def mark_pass(self):
        """Log a time-stamped row marking the start of one pass."""
        if not self.csv_writer:
            self.status_label.config(text="Status: press Start test before marking passes", foreground="#ffb74d")
            return
        self.pass_count += 1
        self.write_csv_row(pass_mark=self.pass_count)
        self.pass_btn.config(text=f"Mark pass  ({self.pass_count})")

    def current_target(self):
        """Sensor column the car or object is placed under ('' while Car moving)."""
        return "" if self.moving_var.get() else self.target_col()

    def target_col(self):
        """CSV column for the selected light + sensor, e.g. L1_North_Arr ('' if none picked)."""
        label, light = self.target_var.get(), self.target_light.get()
        return f"L{light}_{label.replace(' ', '_')}" if label in self.sensor_labels and light else ""

    def on_light_change(self):
        """Switching lights clears the sensor so a reading is never logged under the wrong light."""
        self.target_var.set("")

    def on_trial_toggle(self):
        if self.trial_var.get():
            self.status_label.config(text="Trial run: this log will be saved as TRIAL_...", foreground="#ffb74d")
        else:
            state = "TEST RUNNING" if self.logging else ("Connected, live view" if self.is_connected else "Disconnected")
            self.status_label.config(text=f"Status: {state}",
                                     foreground="#66bb6a" if self.is_connected else "#ef5350")

    def on_target_selected(self, event=None):
        """Choosing the next sensor means the car is in place again."""
        self.moving_var.set(False)

    def current_placement(self):
        """(lane token, distance, target sensor column) for the Distance test, or None for other tests."""
        if self.category_var.get() != "Car Detection" or self.test_var.get() != "Distance test":
            return None
        return (self.lane_choices.get(self.lane_var.get(), ""), self._clean(self.distance_var.get()),
                self.current_target())

    @staticmethod
    def _clean(text):
        """Make text safe for a file name (letters, digits, '.', '-')."""
        return "".join(c for c in text.strip() if c.isalnum() or c in ".-")

    def build_test_prefix(self):
        """File-name prefix for the current selection, or '' for the default name."""
        category = self.category_var.get()
        test = self.test_var.get()
        if category not in self.test_options or not test:
            return ""

        test_name = "".join(w.capitalize() for w in test.split() if w.lower() != "test")
        parts = [category.replace(" ", ""), test_name]
        if test == "Size test":
            if len(self.objects_seen) > 1:
                parts.append("MultiObject")       # several objects swapped in during one run
            else:
                size, color = next(iter(self.objects_seen), (self.size_var.get(), self.color_var.get()))
                parts.append(size or "unset")
                parts.append(color or "unset")
        elif test == "Passthrough test" and self.pass_count:
            parts.append(f"{self.pass_count}passes")
        elif test == "Link robustness test":
            conds = self.conditions_seen
            if len(conds) > 1:
                parts.append("MultiCondition")
            else:
                c = next(iter(conds), self.condition_choices.get(self.condition_var.get(), ""))
                parts.append(c or "unset")
            dist = self._clean(self.distance_var.get())
            if dist:
                parts.append(f"{dist}m")
        elif test == "Latency test" and self.latencies_ms:
            parts.append(f"{len(self.latencies_ms)}handoffs")
        elif test == "Distance test":
            unit = "cm"
            dist = self._clean(self.distance_var.get())
            if test == "Distance test":
                # If the car was moved during the run, the name says so instead of
                # showing only the last position. Per-row positions are in the CSV.
                dists = {d for _, d, _ in self.positions_seen if d}
                lanes = {l for l, _, _ in self.positions_seen if l}
                targets = {t for _, _, t in self.positions_seen if t}
                if len(dists) > 1 and len(lanes) > 1:
                    parts.append("RegionMap")          # a full loop of distances and lane positions
                else:
                    if len(dists) > 1:
                        parts.append("MultiDist")
                    else:
                        d = next(iter(dists), dist)
                        parts.append(f"{d}{unit}" if d else "unset")
                    if len(lanes) > 1:
                        parts.append("MultiLane")
                    else:
                        parts.append(next(iter(lanes), self.lane_choices.get(self.lane_var.get())) or "unset")
                if len(targets) > 1:
                    parts.append("MultiSensor")
                else:
                    tgt = next(iter(targets), self.target_col())
                    parts.append(tgt.replace("_", "") if tgt else "unset")
            else:
                parts.append(f"{dist}{unit}" if dist else "unset")
        return "_".join(parts) + "_"

    def finalize_csv_log(self):
        """Close the CSV and rename it with the selected test prefix (if any)."""
        if not self.csv_file:
            return
        try:
            self.csv_file.close()
        except Exception:
            pass
        self.csv_file = None
        self.csv_writer = None

        if self.raw_file:
            try:
                self.raw_file.close()
            except Exception:
                pass
        self.raw_file = None
        self.raw_writer = None
        raw_path, self.raw_path = self.raw_path, None

        path, self.csv_path = self.csv_path, None
        prefix = self.build_test_prefix()
        if self.trial_var.get():
            prefix = "TRIAL_" + prefix
            self.trial_var.set(False)            # never carries over to the next log
        if not path:
            return
        if not prefix:
            self.status_label.config(text=f"Status: Test saved ({os.path.basename(path)})")
            return
        if raw_path and os.path.exists(raw_path):
            try:
                os.replace(raw_path, os.path.join(os.path.dirname(raw_path), prefix + os.path.basename(raw_path)))
            except OSError as e:
                print(f"Could not rename raw log file: {e}")
        new_path = os.path.join(os.path.dirname(path), prefix + os.path.basename(path))
        try:
            os.replace(path, new_path)
            print(f"Saved log as: {new_path}")
            self.status_label.config(text=f"Status: Test saved ({os.path.basename(new_path)})")
        except OSError as e:
            print(f"Could not rename log file: {e}")
            self.status_label.config(text=f"Status: Test saved ({os.path.basename(path)}; rename failed, kept default name)")

    def on_close(self):
        if self.is_connected:
            self.toggle_connection()
        self.root.destroy()

    def csv_headers(self):
        h = ["PC_Time"]
        for L in self.log_lights:
            h += [f"L{L}_{c}" for c in INFO_COLS]
        for L in self.log_lights:
            h += [f"L{L}_{c}" for c in SENSOR_COLS]
        return h + list(TEST_COLS) + [f"L{L}_StatusSeen" for L in self.log_lights]

    def write_main_log(self):
        """(Re)write the main log: header plus every row so far. Called when a test starts and
        again if a light that wasn't there at the start shows up, so it gets its own columns."""
        if self.csv_file:
            self.csv_file.close()
        self.csv_file = open(self.csv_path, mode='w', newline='')
        self.csv_writer = csv.DictWriter(self.csv_file, fieldnames=self.csv_headers(), restval="", extrasaction="ignore")
        self.csv_writer.writeheader()
        self.csv_writer.writerows(self.log_rows)
        self.csv_file.flush()

    def init_csv_log(self):
        os.makedirs(self.log_dir, exist_ok=True)
        timestamp_str = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        filename = os.path.join(self.log_dir, f"traffic_log_{timestamp_str}.csv")
        self.csv_path = filename
        # Columns for every light that is live right now; others are added if they show up.
        now = time.time()
        self.log_lights = sorted(L for L in self.node_data if now - self.last_seen.get(L, 0) <= NO_SIGNAL_AFTER_S)
        self.log_rows = []
        self.conditions_seen = set()
        self.reset_latency()
        for nd in self.node_data.values():
            nd.pop("status_seen", None)
        self.objects_seen = set()
        self.pass_count = 0
        if hasattr(self, "pass_btn"):
            self.pass_btn.config(text="Mark pass  (0)")
        self.positions_seen = set()
        self.write_main_log()
        # Raw log: one line per telemetry packet, time-stamped when it arrived (no 1 s throttle).
        # Saved beside the main log as ..._raw.csv; the parser uses it for timing (latency, passes).
        self.raw_path = filename[:-4] + "_raw.csv"
        self.raw_file = open(self.raw_path, mode='w', newline='')
        self.raw_writer = csv.writer(self.raw_file)
        self.raw_writer.writerow(["PC_Time_ms", "PC_Clock", "Light", "Light_Uptime_ms", "StatusBits", "ColorBits",
                                  "Recv", "Exp", "Test", "Condition",
                                  "North_Arr_mm", "East_Arr_mm", "South_Arr_mm", "West_Arr_mm",
                                  "North_Dep_mm", "East_Dep_mm", "South_Dep_mm", "West_Dep_mm", "Monitor_ms"])
        self.raw_rows_since_flush = 0

    def read_serial(self):
        """Background thread: read whole lines and hand them to the GUI thread."""
        while self.is_connected:
            try:
                raw = self.serial_port.readline()  # blocks up to the 1 s timeout
            except Exception:
                break
            if raw:
                t_arrival = time.time()           # stamped here, not when the GUI gets to it
                line = raw.decode('utf-8', errors='ignore').strip()
                if line:
                    self.rx_queue.put((t_arrival, line))

    def poll_queue(self):
        """GUI thread: process everything the reader thread has queued."""
        try:
            while True:
                t_arrival, line = self.rx_queue.get_nowait()
                self.process_line(line, t_arrival)
        except queue.Empty:
            pass
        if self.is_connected:
            self.root.after(20, self.poll_queue)

    def process_line(self, line, t_arrival=None):
        pkt = parse_telemetry_line(line)
        if pkt is None:
            if line.startswith("#"):
                print(line)  # monitor diagnostic message
                if "MAC" in line:
                    self.monitor_label.config(text=line.lstrip("# "))
            return
        t_arrival = time.time() if t_arrival is None else t_arrival
        node_id = pkt["light"]
        nd = self.get_node(node_id)
        self.last_seen[node_id] = t_arrival
        if self.logging and node_id not in self.log_lights:
            self.log_lights = sorted(self.log_lights + [node_id])    # a light joined mid-test
            self.write_main_log()
        self.write_raw_row(pkt, t_arrival)
        # Time hand-offs on the monitor's clock when it sends one (no USB/PC jitter), else PC arrival time
        t_lat = pkt["mon_ms"] / 1000.0 if pkt["mon_ms"] is not None else t_arrival
        self.track_latency(pkt["light"], pkt["status"], t_lat)

        nd["uptime"] = format_uptime(pkt["ms"])
        nd["status_bits"] = f"{pkt['status']:08b}"
        # Every bit that was on in ANY packet since the last 1 s CSV row, so a short
        # departure / hand-off between rows still shows up in the main log.
        nd["status_seen"] = nd.get("status_seen", 0) | pkt["status"]
        nd["color_bits"] = f"{pkt['color']:08b}"
        nd["axis"] = (pkt["color"] >> 3) & 1

        for d in DIRECTIONS:
            nd["sensors"][d]["arr"] = format_mm_as_cm(pkt["arr"][d])
            nd["sensors"][d]["dep"] = format_mm_as_cm(pkt["dep"][d])

        # recv is -1 on the light until it has heard from a neighbour; show that as 0.
        nd["recv"] = max(0, pkt["recv"])
        nd["exp"] = max(0, pkt["exp"])
        nd["loss_cnt"] = max(0, nd["exp"] - nd["recv"])
        nd["loss"] = f"{(nd['loss_cnt'] / max(1, nd['exp'])) * 100:.1f}%"

        self.update_node_ui(node_id)

        current_time = datetime.now().timestamp()
        if self.logging and current_time - self.last_log_time >= 1.0:
            self.write_csv_row()
            self.last_log_time = current_time

    def current_condition(self):
        if self.category_var.get() == "Communication" and self.test_var.get() == "Link robustness test":
            return self.condition_choices.get(self.condition_var.get(), "")
        return ""

    def write_raw_row(self, pkt, t_arrival):
        if not self.raw_writer:
            return
        test = self.test_var.get() if self.category_var.get() in self.test_options else ""
        self.raw_writer.writerow([int(round(t_arrival * 1000)),
                                  datetime.fromtimestamp(t_arrival).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3],
                                  pkt["light"], pkt["ms"], f"{pkt['status']:08b}", f"{pkt['color']:08b}",
                                  pkt["recv"], pkt["exp"], test, self.current_condition()]
                                 + [pkt["arr"][d] for d in DIRECTIONS] + [pkt["dep"][d] for d in DIRECTIONS]
                                 + ["" if pkt["mon_ms"] is None else pkt["mon_ms"]])
        self.raw_rows_since_flush += 1
        if self.raw_rows_since_flush >= 20:     # flush in small batches, not every packet
            self.raw_file.flush()
            self.raw_rows_since_flush = 0

    def reset_latency(self):
        self.prev_status = {}
        self.lat_pending = {}
        self.recent_secondary = {}
        self.latencies_ms = []
        self.latency_misses = 0
        if hasattr(self, "latency_label"):
            self.latency_label.config(text="Latency: trigger a departure toward a neighbouring light")

    def track_latency(self, light, status, t):
        """Departure toward a neighbour -> that neighbour's Secondary arrival: time between them."""
        prev = self.prev_status.get(light)
        self.prev_status[light] = status
        if prev is None:
            return
        rising = status & ~prev
        # a pending hand-off that never arrived within the window counts as a miss
        for key, t0 in list(self.lat_pending.items()):
            if t - t0 > self.latency_window_s:
                del self.lat_pending[key]
                self.latency_misses += 1
        for key in self.recent_secondary:             # forget unmatched arrivals older than the look-back
            self.recent_secondary[key] = [x for x in self.recent_secondary[key] if t - x <= self.latency_lookback_s]
        for (src, dep_bit), target in self.handoffs.items():
            if src == light and rising & (1 << dep_bit):
                early = self.recent_secondary.get(target)
                if early:
                    # the neighbour's report came first: the hand-off was faster than the telemetry can resolve
                    self.latencies_ms.append((early.pop(0) - t) * 1000)
                else:
                    self.lat_pending[target] = t
        for sec_bit in (7, 6):
            if rising & (1 << sec_bit):
                key = (light, sec_bit)
                if key in self.lat_pending:
                    self.latencies_ms.append((t - self.lat_pending.pop(key)) * 1000)
                elif key in self.handoffs.values():
                    self.recent_secondary.setdefault(key, []).append(t)
        if self.latencies_ms or self.latency_misses:
            vals = sorted(self.latencies_ms)
            med = vals[len(vals) // 2] if vals else 0
            last = f"{self.latencies_ms[-1]:.0f} ms" if self.latencies_ms else "--"
            self.latency_label.config(text=f"Latency: last {last} | median {med:.0f} ms | "
                                           f"{len(vals)} hand-offs, {self.latency_misses} missed")

    def update_node_ui(self, node_id):
        refs = self.panels[node_id].ui_refs
        nd = self.node_data[node_id]

        refs["uptime"].config(text=f"Uptime: {nd['uptime']}")
        refs["pkts"].config(text=f"Recv: {nd['recv']} | Exp: {nd['exp']} | Loss: {nd['loss']} ({nd['loss_cnt']})")
        refs["axis"].config(text=f"Active Axis (DIR): {nd['axis']} ({'North-South' if nd['axis']==0 else 'East-West'})")
        refs["color"].config(text=f"Color Bits: {nd['color_bits']}")

        # Update Status Bit Breakdown
        status_val = int(nd["status_bits"], 2)
        for bit_idx in range(8):
            bit_state = (status_val >> bit_idx) & 1
            lbl = refs["status_labels"][bit_idx]
            lbl.config(text=str(bit_state), fg="#00e676" if bit_state else "#ff5252")

        for dir_name, data in nd["sensors"].items():
            refs["sensors"][dir_name]["arr"].config(text=f"Arr: {data['arr']} cm")
            refs["sensors"][dir_name]["dep"].config(text=f"Dep: {data['dep']} cm")

        val = int(nd["color_bits"], 2)
        green = val & 1
        yellow = (val >> 1) & 1
        red = (val >> 2) & 1

        for dir_name, leds in refs["leds"].items():
            canvas = leds["canvas"]
            if nd["axis"] == 0:
                is_active = (dir_name in ["north", "south"])
            else:
                is_active = (dir_name in ["east", "west"])

            d_red = red if is_active else 1
            d_yellow = yellow if is_active else 0
            d_green = green if is_active else 0

            canvas.itemconfig(leds["r"], fill="#ff5252" if d_red else "#5c2b2b")
            canvas.itemconfig(leds["y"], fill="#ffeb3b" if d_yellow else "#5c5521")
            canvas.itemconfig(leds["g"], fill="#66bb6a" if d_green else "#224d25")

    def write_csv_row(self, pass_mark=""):
        if not self.csv_writer:
            return
        row = {"PC_Time": datetime.now().strftime("%Y-%m-%d %H:%M:%S")}
        for L in self.log_lights:
            nd = self.node_data[L]
            row.update({f"L{L}_Uptime": nd["uptime"], f"L{L}_Recv": nd["recv"], f"L{L}_Exp": nd["exp"],
                        f"L{L}_Loss_Pct": nd["loss"], f"L{L}_Axis": nd["axis"],
                        f"L{L}_ColorBits": nd["color_bits"], f"L{L}_StatusBits": nd["status_bits"]})
            for d in DIRECTIONS:
                row[f"L{L}_{d.capitalize()}_Arr"] = nd["sensors"][d]["arr"]
                row[f"L{L}_{d.capitalize()}_Dep"] = nd["sensors"][d]["dep"]
            # Bits seen in any packet since the previous row; then restart from the current state
            seen = nd.get("status_seen")
            if seen is not None:
                row[f"L{L}_StatusSeen"] = f"{seen:08b}"
                nd["status_seen"] = int(nd["status_bits"], 2)

        # Where the car was placed when this row was logged (blank outside the Distance test)
        test = self.test_var.get() if self.category_var.get() in self.test_options else ""
        row["Test"] = test
        size_test = test == "Size test" and self.category_var.get() == "Car Detection"
        placement = self.current_placement()
        if placement:
            lane, dist, target = placement
            if lane or dist or target:
                self.positions_seen.add(placement)
            row.update(Lane_Position=lane, Placed_Distance_cm=dist, Target_Sensor=target)
        elif size_test:
            row["Target_Sensor"] = self.current_target()
        # Size test object, and Passthrough pass marks (blank otherwise)
        if size_test:
            size, color = self.size_var.get(), self.color_var.get()
            if size or color:
                self.objects_seen.add((size, color))
            row.update(Object_Size=size, Object_Color=color)
        row["Pass_Mark"] = pass_mark
        cond = self.current_condition()
        if cond:
            self.conditions_seen.add(cond)
        row["Condition"] = cond
        row["Link_Distance_m"] = self._clean(self.distance_var.get()) if self.test_var.get() == "Link robustness test" else ""
        self.log_rows.append(row)
        self.csv_writer.writerow(row)
        self.csv_file.flush()

if __name__ == "__main__":
    root = tk.Tk()
    app = TrafficHMI(root)
    root.protocol("WM_DELETE_WINDOW", app.on_close)
    root.mainloop()