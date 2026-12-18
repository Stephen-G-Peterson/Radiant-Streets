#!/usr/bin/env python3
"""
radiant_parse.py - Radiant Streets test-log parser (v2, Traffic_Light_HMI format)

Reads the CSV files written by Traffic_Light_HMI.py and turns them into
test-report material. The test type is read from the file name the HMI gives
the log (e.g. CarDetection_Distance_MultiDist_MultiLane_traffic_log_...csv),
so the right analysis runs automatically.

  Communication tests  -> packet loss per light, counter resets, longest gap
  Distance test        -> detection map: Left/Center/Right x distance grid
  Size / Passthrough   -> detection events, light response, green-wave check
  Unnamed logs         -> everything

Usage
  python radiant_parse.py LOG.csv
  python radiant_parse.py C:/Users/user/Documents/PLC-Logs/*.csv -o results
  python radiant_parse.py LOG.csv --light 0 --dir north --role arr   # pin the sensor for the grid

Outputs (one subfolder per log, plus all_runs.csv in the output folder):
  report.md, events.csv, successful_detections.csv, placement_grid.csv,
  sensor_health.csv, timeline.png, detection_map.png
"""
import argparse
import glob
import re
from pathlib import Path

import numpy as np
import pandas as pd

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    HAVE_MPL = True
except ImportError:          # reports still work; only the PNG charts are skipped
    HAVE_MPL = False

LIGHTS = (0, 1)
DIRS = ("north", "east", "south", "west")
AXIS_OF = {"north": "ns", "south": "ns", "east": "ew", "west": "ew"}
LANES = ("Left", "Center", "Right")
INVALID_LOW_CM = 0.0      # readings at or below this are "no reading"
OUT_OF_RANGE_CM = 800.0   # firmware reports 8000 mm (800.0 cm) when nothing is in range

# ---- status-bit map (matches the HMI's "Status Variable Breakdown") --------
# Confirmed on the system (and in the FDR block diagrams):
#   PRIMARY arrival (bits 1/0)   = this light's own car sensors saw a car coming
#   SECONDARY arrival (bits 7/6) = message from the other light, e.g. L0 N_Departure -> L1 NS Secondary
SENSOR_ARRIVAL_BIT = {"ns": 1, "ew": 0}   # NS/EW Primary
COMMS_ARRIVAL_BIT = {"ns": 7, "ew": 6}    # NS/EW Secondary
DEPARTURE_BIT = {"north": 5, "east": 4, "south": 3, "west": 2}
# ---- color-bit map: bit0 green, bit1 yellow, bit2 red, bit3 active axis (0 = N-S)
GREEN_BIT, AXIS_BIT = 0, 3

# Light 0 is the southern node, light 1 the northern node: a car leaving L0
# northbound heads to L1, and a car leaving L1 southbound heads to L0.
ADJACENT = {(0, "north"): 1, (1, "south"): 0}


# --------------------------------------------------------------------- load
def parse_name(path):
    """Test metadata from the HMI file name."""
    name = Path(path).name
    meta = {"file": name, "category": "", "test": "", "size": "", "color": "",
            "distance": "", "lane": "", "sensor": "", "trial": is_trial(name)}
    bare = re.sub(r"^trial_", "", name, flags=re.I)
    m = re.match(r"^(CarDetection|Communication)_([A-Za-z]+)_(.*?)_?traffic_log_", bare)
    if not m:
        return meta
    meta["category"], meta["test"] = m.group(1), m.group(2)
    extra = [x for x in m.group(3).split("_") if x]
    if meta["test"] == "Size" and extra and extra[0] == "MultiObject":
        meta["size"], meta["color"] = "several", "several"
    elif meta["test"] == "Passthrough" and extra:
        meta["passes"] = extra[0].replace("passes", "")
    elif meta["test"] == "Size" and extra:
        meta["size"] = extra[0]
        meta["color"] = extra[1] if len(extra) > 1 else ""
    elif meta["test"] == "Distance" and extra:
        if extra[0] == "RegionMap":              # full loop of distances and lane positions
            meta["distance"], meta["lane"] = "all", "all"
            rest = extra[1:]
        else:
            meta["distance"] = extra[0]
            meta["lane"] = extra[1] if len(extra) > 1 else ""
            rest = extra[2:]
        if rest:
            meta["sensor"] = "several" if rest[0] == "MultiSensor" else rest[0]
    elif meta["test"] == "LinkRobustness" and extra:
        meta["condition"] = "several" if extra[0] == "MultiCondition" else extra[0]
        if len(extra) > 1:
            meta["distance"] = extra[1]
    elif meta["test"] == "Latency" and extra:
        meta["handoffs"] = extra[0].replace("handoffs", "")
    elif meta["test"] == "PacketDistance" and extra:
        meta["distance"] = extra[0]
    return meta


def is_trial(name):
    """Trial runs: saved as TRIAL_... by the HMI, or renamed trial_... afterwards."""
    return Path(name).name.lower().startswith("trial_")


def num(s):
    return pd.to_numeric(s, errors="coerce")


def bits(s):
    """'00010010' strings -> ints (NaN if blank)."""
    return s.astype(str).str.strip().map(lambda b: int(b, 2) if re.fullmatch(r"[01]+", b) else np.nan)


class EmptyLog(Exception):
    pass


def set_bit_cols(df, p, st):
    for ax in ("ns", "ew"):
        df[p + f"arr_{ax}"] = (st // (1 << SENSOR_ARRIVAL_BIT[ax])) % 2 == 1   # own car sensor (Primary)
        df[p + f"comm_{ax}"] = (st // (1 << COMMS_ARRIVAL_BIT[ax])) % 2 == 1   # from other light (Secondary)
    for d, bit in DEPARTURE_BIT.items():
        df[p + f"dep_{d}"] = (st // (1 << bit)) % 2 == 1


def with_seen_bits(df):
    """Copy of df whose arrival/departure/hand-off bits include short pulses between rows."""
    if not any(f"L{L}_seen" in df for L in LIGHTS):
        return df
    df = df.copy()
    for L in LIGHTS:
        if f"L{L}_seen" in df:
            set_bit_cols(df, f"L{L}_", df[f"L{L}_seen"])
    return df


def load(path):
    try:
        df = pd.read_csv(path, dtype=str, keep_default_na=False)
    except pd.errors.EmptyDataError:
        raise EmptyLog("empty file (0 bytes)")
    if "PC_Time" not in df.columns:
        raise EmptyLog("not an HMI log (no PC_Time column)")
    df = df[pd.to_datetime(df["PC_Time"], errors="coerce").notna()].reset_index(drop=True)
    if len(df) < 2:
        raise EmptyLog(f"only {len(df)} data row(s): connected, but little or no telemetry arrived")
    t = pd.to_datetime(df["PC_Time"], errors="coerce")
    df["t"] = (t - t.iloc[0]).dt.total_seconds()
    for L in LIGHTS:
        p = f"L{L}_"
        st, co = bits(df[p + "StatusBits"]), bits(df[p + "ColorBits"])
        df[p + "status"], df[p + "color"] = st, co
        axis = (co // (1 << AXIS_BIT)) % 2
        green = (co // (1 << GREEN_BIT)) % 2 == 1
        df[p + "green_ns"] = green & (axis == 0)
        df[p + "green_ew"] = green & (axis == 1)
        set_bit_cols(df, p, st)
        # Updated HMI: every bit seen in ANY packet since the previous 1 s row (catches short pulses)
        if p + "StatusSeen" in df:
            df[p + "seen"] = bits(df[p + "StatusSeen"]).fillna(st)
    for c in ("Test", "Lane_Position", "Placed_Distance_cm", "Target_Sensor",
              "Object_Size", "Object_Color", "Pass_Mark", "Condition", "Link_Distance_m"):
        if c not in df:
            df[c] = ""                       # logs made before the lane dropdown
    # Sensor readings: FAIL, 0 cm (no reading yet, e.g. right after boot) and
    # >= 800 cm (firmware's 8000 mm "nothing seen") are not real distances.
    for L, d, r in all_sensors():
        col = sensor_col(L, d, r)
        df[col + "__raw"] = df[col].astype(str).str.strip()
        v = num(df[col])
        df[col] = v.where((v > INVALID_LOW_CM) & (v < OUT_OF_RANGE_CM))
    # Light uptime in seconds: if it stops advancing, the light went silent.
    for L in LIGHTS:
        df[f"L{L}_up_s"] = df[f"L{L}_Uptime"].map(uptime_s)
    return df


def uptime_s(text):
    m = re.fullmatch(r"\s*(\d+):(\d\d):(\d\d)(?:\.(\d+))?\s*", str(text))
    if not m:
        return np.nan
    h, mi, se, ms = m.groups()
    return int(h) * 3600 + int(mi) * 60 + int(se) + (int(ms) / 1000 if ms else 0)


def present_lights(df):
    """Lights that actually sent telemetry. A light that was never connected keeps the HMI's
    starting values (uptime 00:00:00, counters 0), so it is left out of the results."""
    out = []
    for L in LIGHTS:
        up = df[f"L{L}_up_s"]
        if up.nunique(dropna=True) > 1 or num(df[f"L{L}_Recv"]).fillna(0).max() > 0:
            out.append(L)
    return out


def gaps_and_reboots(df, min_s=5):
    """Silent periods (uptime frozen or no rows) and reboots (uptime went backwards), per light."""
    t = df["t"]
    out = {"row_gaps": [], "silent": {}, "reboots": {}}
    dt = t.diff()
    for i in np.flatnonzero(dt.to_numpy() > min_s):
        out["row_gaps"].append((float(t.iat[i - 1]), float(t.iat[i])))
    for L in LIGHTS:
        up = df[f"L{L}_up_s"]
        frozen = (up.diff() == 0).to_numpy()
        runs, i, n = [], 0, len(up)
        while i < n:
            if frozen[i]:
                j = i
                while j + 1 < n and frozen[j + 1]:
                    j += 1
                a, b = float(t.iat[i - 1]) if i else float(t.iat[i]), float(t.iat[j])
                if b - a >= min_s:
                    runs.append((a, b))
                i = j + 1
            else:
                i += 1
        out["silent"][L] = runs
        out["reboots"][L] = [float(t.iat[i]) for i in np.flatnonzero((up.diff() < -1).to_numpy())]
    return out


def sensor_col(L, d, role):
    return f"L{L}_{d.capitalize()}_{'Arr' if role == 'arr' else 'Dep'}"


def all_sensors():
    return [(L, d, r) for L in LIGHTS for d in DIRS for r in ("arr", "dep")]


# ----------------------------------------------------------------- analyses
def sensor_health(df):
    rows = []
    for L, d, r in all_sensors():
        col = sensor_col(L, d, r)
        raw = df[col + "__raw"]
        rv = num(raw)
        v = df[col]
        rows.append({"light": L, "dir": d, "role": r, "column": col,
                     "fail_rows": int((raw == "FAIL").sum()),
                     "fail_pct": round(100 * (raw == "FAIL").mean(), 1),
                     "zero_rows": int((rv <= INVALID_LOW_CM).sum()),
                     "out_of_range_rows": int((rv >= OUT_OF_RANGE_CM).sum()),
                     "median_cm": round(v.median(), 1) if v.notna().any() else np.nan,
                     "min_cm": round(v.min(), 1) if v.notna().any() else np.nan})
    return pd.DataFrame(rows)


def comms(df):
    out = {}
    for L in LIGHTS:
        recv, exp = num(df[f"L{L}_Recv"]).fillna(0), num(df[f"L{L}_Exp"]).fillna(0)
        resets = int((exp.diff() < -5).sum())          # a light rebooted mid-run
        seg = (exp.diff() < -5).cumsum()
        tot_r = int(recv.groupby(seg).last().sum())
        tot_e = int(exp.groupby(seg).last().sum())
        moved = recv.diff().fillna(1) != 0
        stall = df["t"].groupby(moved.cumsum()).agg(lambda x: x.iloc[-1] - x.iloc[0])
        out[L] = {"received": tot_r, "expected": tot_e, "lost": max(0, tot_e - tot_r),
                  "loss_pct": 100 * max(0, tot_e - tot_r) / tot_e if tot_e else np.nan,
                  "resets": resets, "longest_gap_s": float(stall.max()) if len(stall) else 0.0,
                  "rate_hz": tot_r / df["t"].iloc[-1] if df["t"].iloc[-1] > 0 else np.nan}
    return out


def rising_events(df, col):
    on = df[col].fillna(False).to_numpy(bool)
    edges = np.flatnonzero(on & ~np.r_[False, on[:-1]])
    ends = np.flatnonzero(on & ~np.r_[on[1:], False])
    return list(zip(edges, ends))


def first_true_after(df, col, t0, window):
    m = (df["t"] >= t0) & (df["t"] <= t0 + window) & df[col].fillna(False)
    return float(df.loc[m, "t"].iloc[0] - t0) if m.any() else None


def events(df, window, present=LIGHTS):
    ev = []
    for L in LIGHTS:
        p = f"L{L}_"
        for ax in ("ns", "ew"):
          for src, kind in (("arr", "arrival"), ("comm", "remote arrival")):
            for i, j in rising_events(df, p + f"{src}_{ax}"):
                t0 = df["t"].iat[i]
                rt = first_true_after(df, p + f"green_{ax}", t0, window)
                ev.append({"time_s": t0, "light": L, "kind": kind, "dir": ax.upper(),
                           "duration_s": df["t"].iat[j] - t0 + 1, "target_light": L,
                           "check": f"{ax.upper()} green within {window:g}s",
                           "response_s": rt, "result": "PASS" if rt is not None else "FAIL"})
        for d in DIRS:
            for i, j in rising_events(df, p + f"dep_{d}"):
                t0 = df["t"].iat[i]
                tgt = ADJACENT.get((L, d))
                e = {"time_s": t0, "light": L, "kind": "departure", "dir": d,
                     "duration_s": df["t"].iat[j] - t0 + 1, "target_light": tgt,
                     "check": "", "response_s": None, "result": "LOGGED"}
                if tgt is not None and tgt not in present:
                    e.update(check=f"L{tgt} not connected in this log", result="LOGGED")
                elif tgt is not None:
                    ax = AXIS_OF[d]
                    rt = first_true_after(df, f"L{tgt}_comm_{ax}", t0, window)
                    e.update(check=f"L{tgt} {ax.upper()} Secondary (comms) arrival within {window:g}s",
                             response_s=rt, result="PASS" if rt is not None else "FAIL")
                ev.append(e)
    ev = pd.DataFrame(ev)
    if len(ev):
        ev = ev.sort_values("time_s").reset_index(drop=True)
        ev["clock"] = ev["time_s"].map(hms)
    return ev


def placement_grid(df, args):
    """Distance test: detection rate for every (distance, lane) the car was placed at."""
    placed = df[(df["Lane_Position"] != "") | (df["Placed_Distance_cm"] != "")].copy()
    if placed.empty:
        return None, None, None
    # drop the first row(s) after each move: the car may still have been in motion
    key = placed["Lane_Position"] + "|" + placed["Placed_Distance_cm"]
    changed = key != key.shift()
    if args.settle:
        keep = changed.astype(int).rolling(args.settle, min_periods=1).max() == 0
    else:
        keep = pd.Series(True, index=placed.index)
    placed = placed[keep.to_numpy()]

    unplaced = df[(df["Lane_Position"] == "") & (df["Placed_Distance_cm"] == "")]
    base_rows = unplaced if len(unplaced) >= 3 else df.head(5)

    # which sensor is the car under? pinned by flags, else the one that dropped most
    cands = [(args.light, args.dir, args.role)] if args.dir else all_sensors()
    best, best_drop = None, -np.inf
    for L, d, r in cands:
        col = sensor_col(L, d, r)
        base = args.baseline_cm or num(base_rows[col]).median()
        drop = base - num(placed[col]).median()
        if pd.notna(drop) and drop > best_drop:
            best, best_drop = (L, d, r, base), drop
    if best is None:
        return None, None, None
    L, d, r, base = best
    col = sensor_col(L, d, r)
    bit_col = f"L{L}_arr_{AXIS_OF[d]}" if r == "arr" else f"L{L}_dep_{d}"

    placed["reading"] = num(placed[col])
    placed["sensor_hit"] = placed["reading"] <= base - args.delta_cm
    placed["bit_hit"] = placed[bit_col].fillna(False)
    g = placed.groupby(["Placed_Distance_cm", "Lane_Position"]).agg(
        rows=("reading", "size"), median_cm=("reading", "median"),
        sensor_pct=("sensor_hit", "mean"), bit_pct=("bit_hit", "mean")).reset_index()
    g["sensor_pct"] = (100 * g["sensor_pct"]).round(0)
    g["bit_pct"] = (100 * g["bit_pct"]).round(0)
    g["median_cm"] = g["median_cm"].round(1)
    g["detected"] = np.where(g["bit_pct"] >= args.pass_pct, "YES", "NO")
    g = g[g["rows"] >= args.min_rows]     # drop half-typed / in-between positions
    if g.empty:
        return None, None, None
    g["_d"] = num(g["Placed_Distance_cm"])
    g = g.sort_values(["_d", "Lane_Position"]).drop(columns="_d")
    focus = {"light": L, "dir": d, "role": r, "column": col, "bit": bit_col,
             "baseline_cm": round(float(base), 1)}
    return g, focus, placed


SENSOR_ORDER = [sensor_col(L, d, r) for L in LIGHTS for d in DIRS for r in ("arr", "dep")]


def bit_for(col):
    """Status-bit column that should go high when the car is under this sensor."""
    m = re.match(r"L(\d)_(North|East|South|West)_(Arr|Dep)$", col)
    L, d, r = int(m.group(1)), m.group(2).lower(), m.group(3).lower()
    return f"L{L}_arr_{AXIS_OF[d]}" if r == "arr" else f"L{L}_dep_{d}"


def pretty(col):
    return col.replace("_", " ")


def baseline_check(df, tgt, placed, args):
    """Was the road really empty for sensor tgt at the start of the run?

    Looks at the rows before the first placement (placed = boolean mask of rows with a target set).
    If tgt's status bit was set in most of them, something was already under the sensor and the
    start-of-run reading isn't the floor. Then it looks for a clear-road stretch later in the log
    (nothing placed, bit low, valid reading) to use as the floor instead.
    Returns {"ok": True/False/None, "lead_rows", "lead_bit_pct", "fallback_cm", "fallback_rows", "base_cm"}.
    base_cm is the floor to score against: the clear start if ok, else the later clear stretch
    (None = keep the old baseline). ok is None when --baseline-cm was given (nothing to check)."""
    res = {"ok": None, "lead_rows": 0, "lead_bit_pct": None, "fallback_cm": None, "fallback_rows": 0,
           "base_cm": None}
    if args.baseline_cm:
        return res
    bit = bit_for(tgt)
    first = int(placed.to_numpy().argmax()) if placed.any() else len(df)
    lead = df.iloc[:first]
    res["lead_rows"] = len(lead)
    if len(lead) >= 3:
        res["lead_bit_pct"] = round(100 * lead[bit].fillna(False).mean())
        res["ok"] = res["lead_bit_pct"] < args.pass_pct
        lead_cm = num(lead[tgt]).dropna()
        if res["ok"] and len(lead_cm) >= 3:
            res["base_cm"] = float(lead_cm.median())     # the clear start is the floor
    else:
        res["ok"] = False                    # no empty-road rows at the start to check
    if not res["ok"]:
        clear = num(df.loc[~placed & ~df[bit].fillna(False), tgt]).dropna()
        if len(clear) >= 3:
            res["fallback_cm"] = res["base_cm"] = float(clear.median())
            res["fallback_rows"] = len(clear)
    return res


def baseline_warnings(checks):
    """Report lines for every sensor whose run didn't start with a clear road."""
    out = []
    for tgt, c in checks.items():
        if c["ok"] is not False:
            continue
        if c["lead_bit_pct"] is None:
            why = (f"the log has {'no rows' if not c['lead_rows'] else 'only ' + str(c['lead_rows']) + ' row(s)'} "
                   f"before the first placement, so there's no empty-road reading at the start to check")
        else:
            why = (f"its status bit was already set in {c['lead_bit_pct']}% of the {c['lead_rows']} rows before "
                   f"the first placement, so an object was probably sitting under it")
        if c["fallback_cm"] is not None:
            fix = (f"Its Empty (cm) uses **{c['fallback_cm']:.1f} cm** instead, measured later in the log when "
                   f"nothing was placed and the bit was low ({c['fallback_rows']} rows).")
        else:
            fix = ("No clear-road stretch was found later in the log, so Empty (cm) still shows the "
                   "start-of-run value and this sensor's 'Why missed' reasons may be wrong.")
        out += [f"> ⚠ **Run didn't start blank at {pretty(tgt)}:** {why}. {fix} "
                f"Start the next run with the road clear for 10–15 s.", ""]
    return out


def baseline_summary(checks):
    vals = [c["ok"] for c in checks.values() if c["ok"] is not None]
    return "" if not vals else all(vals)


def score_spot(df, sub, tgt, base_mask, args, base_override=None):
    """Score one placement: did tgt's status bit go high, and did its reading drop?
    base_mask(col) picks the rows used as that sensor's empty-road reading;
    base_override replaces tgt's baseline (used when the run didn't start blank)."""
    def base(col):
        return args.baseline_cm or num(df.loc[base_mask(col), col]).median()
    b = base_override if base_override is not None else base(tgt)
    reading = num(sub[tgt])
    bit = sub[bit_for(tgt)].fillna(False)
    also = [pretty(c) for c in SENSOR_ORDER if c != tgt and
            (num(sub[c]) <= base(c) - args.delta_cm).mean() >= 0.5]
    bit_pct = round(100 * bit.mean())
    sensor_pct = round(100 * (reading <= b - args.delta_cm).mean())
    if bit_pct >= args.pass_pct:
        why = ""
    elif sensor_pct >= args.pass_pct:
        why = "sensor saw it, bit stayed low (check logic/threshold)"
    else:
        why = "sensor didn't see it (aim/range)"
    return {"rows": len(sub), "baseline_cm": round(float(b), 1), "median_cm": round(float(reading.median()), 1),
            "sensor_pct": sensor_pct, "bit_pct": bit_pct,
            "detected": "YES" if bit_pct >= args.pass_pct else "NO", "why_missed": why,
            "also_triggered": ", ".join(also)}


def drop_settling(rows, cols, settle):
    key = rows[cols].astype(str).agg("|".join, axis=1)
    changed = key != key.shift()
    if settle:
        rows = rows[(changed.astype(int).rolling(settle, min_periods=1).max() == 0).to_numpy()]
    return rows


SIZE_ORDER = ["8x8", "5x5"]
COLOR_ORDER = ["Black", "Gray", "White", "Gold"]
COLORS_FOR_SIZE = {"8x8": ["Black", "Gray", "White", "Gold"], "5x5": ["Black", "White"]}


def object_grid(df, args):
    """Size test: score each object (size x color) under the sensor it was placed at."""
    objs = df[(df["Object_Size"] != "") | (df["Object_Color"] != "")].copy()
    if objs.empty:
        return None, None
    auto = None
    if (objs["Target_Sensor"] == "").all():
        # no sensor picked: use the one whose reading dropped most while objects were down
        rest = df.drop(objs.index)
        base_rows = rest if len(rest) >= 3 else df.head(5)
        drops = {c: num(base_rows[c]).median() - num(objs[c]).median() for c in SENSOR_ORDER}
        drops = {c: v for c, v in drops.items() if pd.notna(v)}
        if not drops:
            return None, None
        auto = max(drops, key=drops.get)
        objs["Target_Sensor"] = auto
        base_mask = lambda col: (df["Object_Size"] == "") & (df["Object_Color"] == "")
    objs = objs[objs["Target_Sensor"] != ""]                    # Car moving rows left out
    # rows where something was down: under a picked sensor, or (auto mode) any object selected
    placed = (df["Target_Sensor"] != "") if not auto else \
        ((df["Object_Size"] != "") | (df["Object_Color"] != ""))
    objs = drop_settling(objs, ["Target_Sensor", "Object_Size", "Object_Color"], args.settle)
    out, checks = [], {}
    for (tgt, size, color), sub in objs.groupby(["Target_Sensor", "Object_Size", "Object_Color"]):
        if len(sub) < args.min_rows or tgt not in df.columns:
            continue
        if tgt not in checks:
            checks[tgt] = baseline_check(df, tgt, placed, args)
        mask = base_mask if auto else (lambda col, t=tgt: ~df["Target_Sensor"].isin([t, col]))
        out.append({"Target_Sensor": tgt, "Object_Size": size, "Object_Color": color,
                    **score_spot(df, sub, tgt, mask, args, checks[tgt]["base_cm"]),
                    "baseline_flag": checks[tgt]["ok"] is False})
    df.attrs["baseline_checks"] = checks
    if not out:
        return None, auto
    g = pd.DataFrame(out)
    g["_s"] = g["Target_Sensor"].map(lambda c: SENSOR_ORDER.index(c) if c in SENSOR_ORDER else 99)
    g["_z"] = g["Object_Size"].map(lambda z: SIZE_ORDER.index(z) if z in SIZE_ORDER else 9)
    g["_c"] = g["Object_Color"].map(lambda c: COLOR_ORDER.index(c) if c in COLOR_ORDER else 9)
    return g.sort_values(["_s", "_z", "_c"]).drop(columns=["_s", "_z", "_c"]).reset_index(drop=True), auto


def rises(df, col, start, end):
    """Times a status signal went from low to high within [start, end)."""
    on = df[col].fillna(False).to_numpy(bool)
    t = df["t"].to_numpy()
    m = on & ~np.r_[False, on[:-1]] & (t >= start) & (t < end)
    return t[m]


def pass_analysis(df, args, present):
    """Passthrough test: check each marked pass, in either direction, step by step."""
    df = with_seen_bits(df)
    marks = df.loc[df["Pass_Mark"].astype(str).str.strip() != "", ["t", "Pass_Mark"]]
    if marks.empty:
        return None
    mt, ids, t_end = marks["t"].tolist(), marks["Pass_Mark"].tolist(), float(df["t"].iloc[-1])
    out = []
    for k, (t0, pid) in enumerate(zip(mt, ids)):
        start = t0 - args.pass_pre
        nxt = mt[k + 1] - args.pass_pre if k + 1 < len(mt) else t_end + 1
        end = min(nxt, t0 + args.pass_window)
        rec = {"pass": pid, "time_s": t0, "clock": hms(t0), "direction": "", "arrival_s": None,
               "departure_s": None, "told_s": None, "green_s": None, "reached_s": None,
               "result": "", "failed_step": "", "note": ""}
        deps = [(r[0], L, d, T) for (L, d), T in ADJACENT.items() if L in present
                for r in [rises(df, f"L{L}_dep_{d}", start, end)] if len(r)]
        if not deps:
            seen = [f"L{L} {ax.upper()} arrival" for L in present for ax in ("ns", "ew")
                    if len(rises(df, f"L{L}_arr_{ax}", start, end))]
            rec.update(result="FAIL", failed_step="no departure toward the other light" +
                       (f" (saw {', '.join(seen)})" if seen else " (nothing detected)"))
            out.append(rec)
            continue
        td, L, d, T = min(deps)
        ax = AXIS_OF[d]
        rec["direction"] = f"L{L} → L{T} ({d}bound)"
        a = rises(df, f"L{L}_arr_{ax}", start, td + 0.5)
        rec["arrival_s"] = round(float(a[0] - t0), 1) if len(a) else None
        rec["departure_s"] = round(float(td - t0), 1)
        if rec["arrival_s"] is None:
            rec["note"] = f"approach to L{L} not detected"
        if T not in present:
            rec.update(result="PARTIAL", failed_step=f"L{T} not connected, hand-off not checked")
        else:
            told = rises(df, f"L{T}_comm_{ax}", td, end)
            if len(told):
                rec["told_s"] = round(float(told[0] - td), 1)
                g = first_true_after(df, f"L{T}_green_{ax}", told[0], args.window)
                rec["green_s"] = None if g is None else round(float(told[0] - td + g), 1)
            reached = rises(df, f"L{T}_arr_{ax}", td, end)
            rec["reached_s"] = round(float(reached[0] - td), 1) if len(reached) else None
            if rec["told_s"] is None:
                rec.update(result="FAIL", failed_step=f"L{T} never got the message")
            elif rec["green_s"] is None:
                rec.update(result="FAIL", failed_step=f"L{T} got the message, no {ax.upper()} green within {args.window:g} s")
            else:
                rec["result"] = "PASS"
        out.append(rec)
    return pd.DataFrame(out)


# ---- Communication: link robustness + latency --------------------------------
CONDITION_ORDER = ["Baseline", "Blocked", "Interference", "Range"]


def binom_upper(k, n, conf=0.95):
    """One-sided upper bound on a loss rate after k losses in n packets (exact, Clopper-Pearson).
    With k = 0 this is about 3/n: the 'rule of three'."""
    if n <= 0:
        return float("nan")
    import math
    alpha = 1 - conf

    def cdf(p):                       # P(X <= k) for X ~ Binomial(n, p)
        if p <= 0:
            return 1.0
        if p >= 1:
            return 0.0 if k < n else 1.0
        tot = 0.0
        for i in range(k + 1):
            tot += math.exp(math.lgamma(n + 1) - math.lgamma(i + 1) - math.lgamma(n - i + 1)
                            + i * math.log(p) + (n - i) * math.log1p(-p))
        return tot
    lo, hi = k / n, 1.0
    for _ in range(60):
        mid = (lo + hi) / 2
        if cdf(mid) > alpha:
            lo = mid
        else:
            hi = mid
    return hi


def link_conditions(df, present):
    """Packets expected / received per condition, per light, from the cumulative counters."""
    rows = df[df["Condition"] != ""]
    if rows.empty:
        return None
    out = []
    for L in present:
        exp = num(df[f"L{L}_Exp"]).fillna(0)
        recv = num(df[f"L{L}_Recv"]).fillna(0)
        d_exp, d_recv = exp.diff(), recv.diff()
        ok = (d_exp >= 0) & (d_recv >= 0) & (df["Condition"] != "")   # counter resets are skipped
        g = pd.DataFrame({"cond": df["Condition"], "d_exp": d_exp, "d_recv": d_recv,
                          "dist": df["Link_Distance_m"]})[ok]
        for cond, sub in g.groupby("cond"):
            e, r = int(sub.d_exp.sum()), int(sub.d_recv.sum())
            lost = max(0, e - r)
            dists = sorted({d for d in sub.dist if d})
            out.append({"condition": cond, "light": L, "minutes": round(len(sub) / 60, 1),
                        "distance_m": ", ".join(dists), "expected": e, "received": r, "lost": lost,
                        "loss_pct": 100 * lost / e if e else float("nan"),
                        "upper95_pct": 100 * binom_upper(lost, e) if e else float("nan")})
    if not out:
        return None
    t = pd.DataFrame(out)
    t["_o"] = t.condition.map(lambda c: CONDITION_ORDER.index(c) if c in CONDITION_ORDER else 9)
    return t.sort_values(["_o", "light"]).drop(columns="_o").reset_index(drop=True)


def raw_path_for(path):
    p = Path(path)
    return p.with_name(p.stem + "_raw.csv")


def load_raw(path):
    rp = raw_path_for(path)
    if not rp.exists():
        return None
    raw = pd.read_csv(rp, dtype=str, keep_default_na=False)
    if raw.empty or "PC_Time_ms" not in raw:
        return None
    raw["t_ms"] = num(raw["PC_Time_ms"])
    clock = "pc"
    if "Monitor_ms" in raw:
        mon = num(raw["Monitor_ms"])
        # use the monitor's clock only if every packet has it and it never runs backwards (no monitor reset)
        if mon.notna().all() and (mon.diff().dropna() >= 0).all():
            raw["t_ms"], clock = mon, "monitor"
    raw["light"] = num(raw["Light"]).astype("Int64")
    raw["status"] = bits(raw["StatusBits"])
    raw["color"] = bits(raw["ColorBits"]) if "ColorBits" in raw else 0
    raw = raw.dropna(subset=["t_ms", "status"]).sort_values("t_ms", kind="stable").reset_index(drop=True)
    if raw.empty:
        return None
    raw["t_ms"] -= raw["t_ms"].iloc[0]
    raw.attrs["clock"] = clock
    return raw


# Hand-off pairs: departure bit on the sending light -> the receiving light's NS Secondary arrival
HANDOFF_DEP_BIT = {0: 5, 1: 3}          # L0 North Dep, L1 South Dep
SECONDARY_NS_BIT = 7
EVENT_FLAG_BIT = 4                      # color bit 4 = light firmware sends on every bit change
EVENT_MIN_GAP_MS = 20                   # firmware MIN_GAP_MS: worst-case wait before an event is sent
CLOCK_JITTER_MS = {"monitor": 2, "pc": 16}   # timestamp uncertainty of each clock


def latency_analysis(raw, window_s, present):
    """Every departure toward the other light, timed to the other light's Secondary arrival.
    Both are stamped by the PC as each light's telemetry arrives. With slow telemetry the receiving
    light can report its Secondary arrival BEFORE the sender reports the departure, so the match
    looks back by about one report interval; such hand-offs come out near zero or negative."""
    intervals, event = {}, {}
    for L in present:
        sub = raw.loc[raw["light"] == L]
        tl = sub["t_ms"]
        if len(tl) > 2:
            d = tl.diff().dropna()
            intervals[L] = (float(d.median()), float(d.quantile(0.9)))
            # updated light firmware sets color bit 4: it sends the moment any bit changes
            event[L] = bool(((num(sub["color"]).fillna(0).astype(int) // (1 << EVENT_FLAG_BIT)) % 2 == 1).all())
    if intervals and all(event.get(L) for L in intervals):
        lookback = 50.0 + CLOCK_JITTER_MS[raw.attrs.get("clock", "pc")]
    else:
        lookback = max([v[1] for v in intervals.values()], default=500.0) + 100.0
    raw.attrs["event_driven"] = bool(intervals) and all(event.get(L) for L in intervals)

    prev, deps, secs = {}, [], {0: [], 1: []}
    for t, L, st in zip(raw["t_ms"], raw["light"], raw["status"]):
        L, st = int(L), int(st)
        p = prev.get(L)
        prev[L] = st
        if p is None:
            continue
        rising = st & ~p
        if rising & (1 << HANDOFF_DEP_BIT.get(L, 99)) and (1 - L) in present:
            deps.append((t, L, 1 - L))
        if rising & (1 << SECONDARY_NS_BIT):
            secs[L].append(t)
    used, out = set(), []
    for t0, src, tgt in deps:
        cands = [ts for ts in secs.get(tgt, []) if (tgt, ts) not in used and t0 - lookback <= ts <= t0 + window_s * 1000]
        if cands:
            ts = cands[0]
            used.add((tgt, ts))
            out.append({"time_s": t0 / 1000, "from": src, "to": tgt, "latency_ms": ts - t0})
        else:
            out.append({"time_s": t0 / 1000, "from": src, "to": tgt, "latency_ms": None})
    return (pd.DataFrame(out) if out else pd.DataFrame()), intervals


def target_grid(df, args):
    """Distance test with the Target sensor dropdown: score each sensor's lane separately."""
    placed = df[df["Target_Sensor"] != ""].copy()
    if placed.empty:
        return None
    placed = drop_settling(placed, ["Target_Sensor", "Lane_Position", "Placed_Distance_cm"], args.settle)
    any_placed = df["Target_Sensor"] != ""

    out, checks = [], {}
    for (tgt, dist, lane), sub in placed.groupby(["Target_Sensor", "Placed_Distance_cm", "Lane_Position"]):
        if len(sub) < args.min_rows or tgt not in df.columns:
            continue
        if tgt not in checks:
            checks[tgt] = baseline_check(df, tgt, any_placed, args)
        # empty-road reading for a sensor = its median while the car was in some other lane
        mask = lambda col, t=tgt: ~df["Target_Sensor"].isin([t, col])
        out.append({"Target_Sensor": tgt, "Placed_Distance_cm": dist, "Lane_Position": lane,
                    **score_spot(df, sub, tgt, mask, args, checks[tgt]["base_cm"]),
                    "baseline_flag": checks[tgt]["ok"] is False})
    df.attrs["baseline_checks"] = checks
    if not out:
        return None
    g = pd.DataFrame(out)
    g["_s"] = g["Target_Sensor"].map(lambda c: SENSOR_ORDER.index(c) if c in SENSOR_ORDER else 99)
    g["_d"] = num(g["Placed_Distance_cm"])
    g["_l"] = g["Lane_Position"].map(lambda l: LANES.index(l) if l in LANES else 9)
    return g.sort_values(["_s", "_d", "_l"]).drop(columns=["_s", "_d", "_l"]).reset_index(drop=True)


# ------------------------------------------------------------------ output
def hms(sec):
    sec = int(round(sec))
    return f"{sec // 3600}:{sec % 3600 // 60:02d}:{sec % 60:02d}"


def md_table(df, cols, headers=None):
    headers = headers or cols
    out = ["| " + " | ".join(headers) + " |", "|" + "---|" * len(cols)]
    for _, r in df.iterrows():
        out.append("| " + " | ".join("" if pd.isna(r[c]) else str(r[c]) for c in cols) + " |")
    return out


def write_report(path, outdir, meta, df, args):
    outdir.mkdir(parents=True, exist_ok=True)
    test = meta["test"]
    run_comms = test in ("PacketVolume", "PacketDistance", "LinkRobustness", "")
    run_grid = test in ("Distance", "")
    # Distance test is a static placement test, so the green-response checks don't apply to it
    run_events = test in ("Size", "Passthrough", "")
    dur = float(df["t"].iloc[-1])
    R, summary = [], {**meta, "minutes": round(dur / 60, 1)}

    title = f"{meta['category']} / {test}" if test else "Unnamed log (all analyses)"
    if meta.get("trial"):
        title += " (TRIAL RUN)"
    R += [f"# {title}", "", f"`{meta['file']}`", "",
          f"- Duration **{dur / 60:.1f} min** ({hms(dur)}), {len(df)} rows at ~1 Hz"]
    for k in ("size", "color", "distance", "lane", "sensor"):
        if meta[k]:
            R.append(f"- {k.capitalize()}: **{ {'MultiDist': 'several', 'MultiLane': 'several'}.get(meta[k], meta[k]) }**")
    R.append("")

    health = sensor_health(df)
    health.to_csv(outdir / "sensor_health.csv", index=False)
    present = present_lights(df)
    absent = [L for L in LIGHTS if L not in present]
    df.attrs["present"] = present
    for L in absent:
        R += [f"> Light {L} wasn't connected in this log (no telemetry), so it's left out of the results.", ""]
    health = health[health.light.isin(present)]
    bad = health[health.fail_rows > 0]
    if len(bad):
        parts = []
        for L in LIGHTS:
            b = bad[bad.light == L]
            if len(b) == 8 and (b.fail_pct == 100).all():
                parts.append(f"**Light {L}: all 8 sensors FAIL for the whole run** (not connected, or not starting up)")
            else:
                parts += [f"L{r.light} {r.dir} {r.role} ({r.fail_pct}%)" for r in b.itertuples()]
        R += ["> **Sensor FAIL readings** (check wiring before trusting this run): " + ", ".join(parts), ""]
    summary["sensors_failing"] = len(bad)

    gr = gaps_and_reboots(df)
    lines = []
    for L in present:
        for a, b in gr["silent"][L]:
            lines.append(f"- Light {L} **silent** {hms(a)} → {hms(b)} ({(b - a) / 60:.1f} min): its uptime "
                         f"stopped advancing, so readings and bits in this stretch are stale repeats.")
        for t_ in gr["reboots"][L]:
            lines.append(f"- Light {L} **rebooted** at {hms(t_)} (uptime restarted).")
    for a, b in gr["row_gaps"]:
        lines.append(f"- **No rows logged** {hms(a)} → {hms(b)} ({b - a:.0f} s): the HMI received nothing.")
    if lines:
        R += ["## Data gaps and reboots", ""] + lines + [""]
    for L in absent:
        gr["silent"][L], gr["reboots"][L] = [], []
    silent_s = {L: sum(b - a for a, b in gr["silent"][L]) for L in LIGHTS}
    summary.update({f"silent_min_L{L}": round(silent_s[L] / 60, 1) for L in LIGHTS})
    summary.update({f"reboots_L{L}": len(gr["reboots"][L]) for L in LIGHTS})

    if run_comms:
        c = comms(df)
        P = present or list(LIGHTS)
        row = lambda label, f: f"| {label} | " + " | ".join(f(L) for L in P) + " |"
        R += ["## Packet loss", "", "| | " + " | ".join(f"Light {L}" for L in P) + " |", "|---|" + "---|" * len(P),
              row("Total Packets Received", lambda L: str(c[L]["received"])),
              row("Total Expected", lambda L: str(c[L]["expected"])),
              row("%loss", lambda L: f"{c[L]['loss_pct']:.3g}%"),
              row("Avg rate while running (Hz)", lambda L: f"{c[L]['received'] / max(1, dur - silent_s[L]):.2f}"),
              row("Longest gap (s)", lambda L: f"{c[L]['longest_gap_s']:.0f}"), ""]
        if any(c[L]["resets"] for L in P):
            R += ["> Counter reset detected (a light rebooted): " +
                  ", ".join(f"L{L} ×{c[L]['resets']}" for L in P) + ". Totals above add up every segment.", ""]
        R += ["**Actual Result:** " + "; ".join(
            f"Light {L}: {c[L]['loss_pct']:.3g}% loss ({c[L]['lost']} of {c[L]['expected']})" for L in P)
              + f" over {dur / 60:.0f} minutes"
              + ("" if not (any(silent_s.values()) or any(gr["reboots"].values()) or gr["row_gaps"]) else
                 f". **Caveat:** the loss figure only covers time both lights were running; "
                 + ", ".join(f"Light {L} was silent {silent_s[L] / 60:.1f} min" for L in LIGHTS if silent_s[L])
                 + (" and " if any(silent_s.values()) and any(gr["reboots"].values()) else "")
                 + ", ".join(f"Light {L} rebooted {len(gr['reboots'][L])}×" for L in LIGHTS if gr["reboots"][L])
                 + ". Not a valid run for the 60-minute test unless re-run without interruption")
              + ".", ""]
        for L in P:
            summary[f"loss_pct_L{L}"] = round(c[L]["loss_pct"], 4)

    tg = target_grid(df, args) if run_grid else None
    if tg is not None:
        checks = df.attrs.get("baseline_checks", {})
        summary["baseline_ok"] = baseline_summary(checks)
        tg["empty_cm"] = tg.apply(lambda r: f"{r.baseline_cm} ⚠" if r.baseline_flag else r.baseline_cm, axis=1)
        tg.to_csv(outdir / "placement_grid.csv", index=False)
        tg["position"] = tg.apply(lambda r: f"{r.Placed_Distance_cm} cm {r.Lane_Position}".strip(), axis=1)
        pos_key = tg.drop_duplicates("position").assign(
            _d=lambda x: num(x.Placed_Distance_cm),
            _l=lambda x: x.Lane_Position.map(lambda l: LANES.index(l) if l in LANES else 9))
        positions = list(pos_key.sort_values(["_d", "_l"]).position)
        R += ["## Detection by sensor (Distance test)", "",
              f"Each sensor's lane was scored on its own status bit. Detected = bit set in "
              f"≥ {args.pass_pct:g}% of the rows for that spot (first {args.settle} row(s) after each move "
              f"skipped). Empty (cm) is each sensor's reading during the clear-road start of the run "
              f"(or, if there wasn't one, while the car was elsewhere).", ""]
        R += baseline_warnings(checks)
        dists = sorted(dict.fromkeys(tg["Placed_Distance_cm"]), key=lambda d: (num(pd.Series([d])).iat[0], d))
        lanes = [l for l in LANES if l in set(tg["Lane_Position"])] + \
                [l for l in dict.fromkeys(tg["Lane_Position"]) if l not in LANES]
        cell = lambda h: ("–" if h.empty else
                          f"{'✅' if h.detected.iat[0] == 'YES' else '❌'} {h.bit_pct.iat[0]}% · {h.median_cm.iat[0]} cm")
        if len(dists) > 1 and len(lanes) > 1:
            # full region: one small distance x lane map per sensor
            for tgt in dict.fromkeys(tg["Target_Sensor"]):
                t_ = tg[tg.Target_Sensor == tgt]
                R += [f"**{pretty(tgt)}**: detected at {(t_.detected == 'YES').sum()} of {len(t_)} spots", "",
                      "| Distance | " + " | ".join(l or "(no lane)" for l in lanes) + " |",
                      "|---|" + "---|" * len(lanes)]
                for dd in dists:
                    R.append(f"| {dd} cm | " + " | ".join(
                        cell(t_[(t_.Placed_Distance_cm == dd) & (t_.Lane_Position == ln)]) for ln in lanes) + " |")
                R.append("")
        else:
            R += ["| Sensor | " + " | ".join(positions) + " |", "|---|" + "---|" * len(positions)]
            for tgt in dict.fromkeys(tg["Target_Sensor"]):
                R.append(f"| {pretty(tgt)} | " + " | ".join(
                    cell(tg[(tg.Target_Sensor == tgt) & (tg.position == pos)]) for pos in positions) + " |")
        R += ["", "Each cell: status-bit detection rate · median reading.", ""]
        R += md_table(tg.assign(sensor=tg.Target_Sensor.map(pretty)),
                      ["sensor", "Placed_Distance_cm", "Lane_Position", "rows", "empty_cm", "median_cm",
                       "bit_pct", "detected", "why_missed", "also_triggered"],
                      ["Sensor", "Distance", "Lane", "Rows", "Empty (cm)", "Median (cm)", "Bit %",
                       "Detected", "Why missed", "Other sensors that saw it"]) + [""]
        miss = tg[tg.detected == "NO"]
        cross = tg[tg.also_triggered != ""]
        R += [f"**Actual Result:** {len(tg) - len(miss)} of {len(tg)} sensor positions detected the car"
              + (f"; missed at {', '.join(pretty(r.Target_Sensor) + ' (' + r.position + ': ' + r.why_missed.split(' (')[0] + ')' for r in miss.itertuples())}"
                 if len(miss) else "")
              + (f". {len(cross)} position(s) also triggered a neighbouring sensor." if len(cross) else
                 ". No neighbouring sensor was triggered."), ""]
        summary.update(positions=len(tg), positions_detected=len(tg) - len(miss))
        plot_matrix(outdir, [pretty(t) for t in dict.fromkeys(tg["Target_Sensor"])], positions,
                    {(pretty(r.Target_Sensor), r.position): r.bit_pct for r in tg.itertuples()},
                    "Detection by sensor", "Placement", "Target sensor", fname="detection_matrix.png")
        plot_intersection(outdir, tg, args)
    elif run_grid:
        g, focus, placed = placement_grid(df, args)
        if g is not None:
            g.to_csv(outdir / "placement_grid.csv", index=False)
            R += ["## Detection map (Distance test)", "",
                  f"Sensor: **Light {focus['light']} {focus['dir']} {focus['role']}** (`{focus['column']}`), "
                  f"empty-road baseline {focus['baseline_cm']} cm. A spot counts as detected when the "
                  f"status bit was set in ≥ {args.pass_pct:g}% of its rows "
                  f"(first {args.settle} row(s) after each move skipped).", ""]
            pivot = g.assign(cell=g.apply(lambda r: f"{'✅' if r.detected == 'YES' else '❌'} "
                                                     f"{r.bit_pct:.0f}% · {r.median_cm} cm", axis=1))
            dists = list(dict.fromkeys(g["Placed_Distance_cm"]))
            lanes = [l for l in LANES if l in set(g["Lane_Position"])] + \
                    [l for l in dict.fromkeys(g["Lane_Position"]) if l not in LANES]
            R += ["| Distance (cm) | " + " | ".join(l or "(no lane)" for l in lanes) + " |",
                  "|---|" + "---|" * len(lanes)]
            for dd in dists:
                cells = []
                for ln in lanes:
                    hit = pivot[(pivot.Placed_Distance_cm == dd) & (pivot.Lane_Position == ln)]
                    cells.append(hit.cell.iat[0] if len(hit) else "–")
                R.append(f"| {dd or '(none)'} | " + " | ".join(cells) + " |")
            R += ["", "Each cell: status-bit detection rate · median sensor reading.", ""]
            R += md_table(g, ["Placed_Distance_cm", "Lane_Position", "rows", "median_cm",
                              "sensor_pct", "bit_pct", "detected"],
                          ["Distance", "Lane", "Rows", "Median (cm)", "Sensor %", "Bit %", "Detected"]) + [""]
            yes = g[g.detected == "YES"]
            R += [f"**Actual Result:** car detected at {len(yes)} of {len(g)} positions. "
                  f"Detected at: {', '.join(f'{r.Lane_Position} {r.Placed_Distance_cm} cm' for r in yes.itertuples()) or 'none'}.", ""]
            summary.update(positions=len(g), positions_detected=len(yes))
            plot_map(outdir, g, focus, lanes, dists)
        elif test == "Distance":
            R += ["## Detection map", "", "_No rows have a lane or distance filled in. Set the "
                  "Lane / cm boxes in the HMI while logging._", ""]

    # ---- Size test: every object (size x color) under its sensor
    og, auto = object_grid(df, args) if test in ("Size", "") else (None, None)
    if og is not None:
        checks = df.attrs.get("baseline_checks", {})
        summary["baseline_ok"] = baseline_summary(checks)
        og["empty_cm"] = og.apply(lambda r: f"{r.baseline_cm} ⚠" if r.baseline_flag else r.baseline_cm, axis=1)
        og.to_csv(outdir / "placement_grid.csv", index=False)
        og[og.detected == "YES"].to_csv(outdir / "successful_detections.csv", index=False)
        run_events = False                       # static placement: green-response checks don't apply
        R += ["## Detection by object (Size test)", "",
              f"Each object was scored on {'the sensor it was placed under' if not auto else f'`{auto}` (picked automatically: the sensor that dropped most)'}. "
              f"Detected = status bit set in ≥ {args.pass_pct:g}% of that object's rows. n/a = that size doesn't come in that color.", ""]
        R += baseline_warnings(checks)
        sizes = [z for z in SIZE_ORDER if z in set(og.Object_Size)] + \
                [z for z in dict.fromkeys(og.Object_Size) if z not in SIZE_ORDER]
        colors = [c for c in COLOR_ORDER if any(c in COLORS_FOR_SIZE.get(z, COLOR_ORDER) for z in sizes)]
        for tgt in dict.fromkeys(og.Target_Sensor):
            t_ = og[og.Target_Sensor == tgt]
            R += [f"**{pretty(tgt)}**: detected {(t_.detected == 'YES').sum()} of {len(t_)} objects", "",
                  "| Size | " + " | ".join(colors) + " |", "|---|" + "---|" * len(colors)]
            for z in sizes:
                cells = []
                for c in colors:
                    h = t_[(t_.Object_Size == z) & (t_.Object_Color == c)]
                    if not h.empty:
                        cells.append(f"{'✅' if h.detected.iat[0] == 'YES' else '❌'} {h.bit_pct.iat[0]}% · {h.median_cm.iat[0]} cm")
                    else:
                        cells.append("n/a" if c not in COLORS_FOR_SIZE.get(z, COLOR_ORDER) else "not tested")
                R.append(f"| {z.replace('x', '×')} cm | " + " | ".join(cells) + " |")
            R.append("")
        R += md_table(og.assign(sensor=og.Target_Sensor.map(pretty)),
                      ["sensor", "Object_Size", "Object_Color", "rows", "empty_cm", "median_cm", "bit_pct",
                       "detected", "why_missed", "also_triggered"],
                      ["Sensor", "Size", "Color", "Rows", "Empty (cm)", "Median (cm)", "Bit %", "Detected",
                       "Why missed", "Other sensors that saw it"]) + [""]
        miss = og[og.detected == "NO"]
        missed = ", ".join("%s %s at %s (%s)" % (r.Object_Size, r.Object_Color, pretty(r.Target_Sensor),
                                                  r.why_missed.split(" (")[0]) for r in miss.itertuples())
        R += [f"**Actual Result:** {len(og) - len(miss)} of {len(og)} objects detected"
              + (f"; missed {missed}" if len(miss) else "") + ".", ""]
        summary.update(objects=len(og), objects_detected=len(og) - len(miss))
        plot_matrix(outdir, [f"{pretty(r.Target_Sensor)} {r.Object_Size}" for r in og.drop_duplicates(["Target_Sensor", "Object_Size"]).itertuples()],
                    colors,
                    {(f"{pretty(r.Target_Sensor)} {r.Object_Size}", r.Object_Color): r.bit_pct for r in og.itertuples()},
                    "Detection by object", "Color", "Sensor and size")

    # ---- Link robustness: loss per condition
    lc = link_conditions(df, present) if test in ("LinkRobustness", "") else None
    if lc is not None:
        lc.to_csv(outdir / "link_conditions.csv", index=False)
        R += ["## Link robustness by condition", "",
              f"Packets lost per condition, from each light's received / expected counters. "
              f"\"95% bound\" = the highest loss rate still consistent with what was seen (with zero losses, about 3 ÷ packets). "
              f"Requirement line: {args.loss_req:g}%.", ""]
        tbl = lc.assign(
            cond=lc.apply(lambda r: r.condition + (f" ({r.distance_m} m)" if r.distance_m else ""), axis=1),
            loss=lc.apply(lambda r: f"{r.lost} of {r.expected} ({r.loss_pct:.3g}%)", axis=1),
            bound=lc.upper95_pct.map(lambda v: f"< {v:.2g}%"),
            verdict=lc.upper95_pct.map(lambda v: "PASS" if v < args.loss_req else "not proven yet"))
        R += md_table(tbl, ["cond", "light", "minutes", "loss", "bound", "verdict"],
                      ["Condition", "Light", "Minutes", "Lost", "95% bound", f"Under {args.loss_req:g}%?"]) + [""]
        short = tbl[tbl.verdict != "PASS"]
        if len(short):
            R += [f"> Not enough packets yet to prove under {args.loss_req:g}% for: "
                  + ", ".join(f"{r.cond} L{r.light}" for r in short.itertuples())
                  + f". Zero losses need about {int(300 / args.loss_req):,} packets per light to prove it.", ""]
        R += ["**Actual Result:** " + "; ".join(
            f"{c}: {', '.join(f'L{r.light} {r.lost}/{r.expected}' for r in g.itertuples())}"
            for c, g in tbl.groupby("cond", sort=False)) + ".", ""]
        for r in lc.itertuples():
            summary[f"loss_{r.condition}_L{r.light}"] = round(r.loss_pct, 4)
        plot_link(outdir, lc, args)
    elif test == "LinkRobustness":
        R += ["## Link robustness by condition", "", "_No rows have a condition set. Tap a condition button while logging._", ""]

    # ---- Latency: departure -> the other light's Secondary arrival (from the raw log)
    if test in ("Latency", "Passthrough", ""):
        raw = load_raw(path)
        if raw is None and test == "Latency":
            R += ["## Hand-off latency", "", "_No `_raw.csv` beside this log. Latency needs the raw log the "
                  "updated HMI writes; re-run the test with it._", ""]
        elif raw is not None:
            lt, iv = latency_analysis(raw, args.latency_window, present)
            if len(lt):
                lt.to_csv(outdir / "latency.csv", index=False)
                got = lt.dropna(subset=["latency_ms"])
                miss = lt[lt.latency_ms.isna()]
                clock = raw.attrs.get("clock", "pc")
                event_fw = raw.attrs.get("event_driven", False)
                if event_fw:
                    res = CLOCK_JITTER_MS[clock]
                else:
                    res = max([v[0] for v in iv.values()] + [CLOCK_JITTER_MS[clock]])
                who = "the monitor ESP32" if clock == "monitor" else "the PC"
                R += ["## Hand-off latency", "",
                      f"Time from a departure on one light to the other light's NS Secondary arrival, both stamped "
                      f"by {who} as each packet arrived (one clock for both lights).", ""]
                if len(got):
                    q = got.latency_ms
                    R += [f"| Hand-offs timed | Missed (none within {args.latency_window:g} s) | Median | 90th percentile | Fastest | Slowest |",
                          "|---|---|---|---|---|---|",
                          f"| {len(got)} | {len(miss)} | {q.median():.0f} ms | {q.quantile(0.9):.0f} ms | {q.min():.0f} ms | {q.max():.0f} ms |", ""]
                    by = [f"L{a}→L{b}: median {g.latency_ms.median():.0f} ms ({len(g)})" for (a, b), g in got.groupby(["from", "to"])]
                    R += ["By direction: " + "; ".join(by) + ".", ""]
                negative = len(got) and got.latency_ms.min() < 0
                if len(got) and not event_fw and (negative or got.latency_ms.median() < res / 2):
                    why = (" Some came out negative: the receiving light reported before the sender." if negative else "")
                    R += [f"> **Telemetry too slow to resolve this hand-off.** The lights report only every ~{res:.0f} ms, "
                          f"longer than the hand-off itself.{why} Honest claim from this run: latency is under about "
                          f"{res:.0f} ms. The median of many hand-offs is a fair estimate, but each one is ±{res:.0f} ms.", ""]
                if event_fw:
                    R += [f"> **Precision:** both lights run the event-driven firmware, so the hand-off message and the "
                          f"telemetry leave in the same PLC scan. Timed on {who}'s clock, each value is good to about "
                          f"±{res:.0f} ms. It is the real end-to-end hand-off time (departure seen → other light's PLC "
                          f"has the message), including each light's scan time and the up-to-{EVENT_MIN_GAP_MS} ms send "
                          f"spacing."
                          + ("" if clock == "monitor" else " Flash the updated monitor sketch to time on the monitor's "
                             "clock (±2 ms) instead of the PC's."), ""]
                else:
                    R += [f"> **Precision:** each light reported its status about every "
                          + ", ".join(f"{v[0]:.0f} ms (L{L})" for L, v in iv.items())
                          + f". A bit change can wait up to one report before it is seen, so each latency is good to "
                            f"about ±{res:.0f} ms. This is the old light firmware; the event-driven Communication "
                            f"block fixes it.", ""]
                if len(got):
                    R += [f"**Actual Result:** {len(got)} hand-offs timed; median {got.latency_ms.median():.0f} ms, "
                          f"90% under {got.latency_ms.quantile(0.9):.0f} ms (±{res:.0f} ms); {len(miss)} missed.", ""]
                    summary.update(handoffs=len(got), handoffs_missed=len(miss),
                                   latency_median_ms=round(float(got.latency_ms.median())),
                                   latency_p90_ms=round(float(got.latency_ms.quantile(0.9))),
                                   latency_resolution_ms=round(res) if res == res else None)
                    plot_latency(outdir, got, res)
            elif test == "Latency":
                R += ["## Hand-off latency", "", "_No departures toward the other light were seen in the raw log._", ""]

    # ---- Passthrough test: every marked pass, either direction
    pa = pass_analysis(df, args, present) if test in ("Passthrough", "") else None
    if pa is not None:
        pa.to_csv(outdir / "passes.csv", index=False)
        pa[pa.result == "PASS"].to_csv(outdir / "successful_detections.csv", index=False)
        run_events = False                       # the per-pass check replaces the raw event list
        R += ["## Passes (Passthrough test)", "",
              f"Each Mark pass press opens a window from {args.pass_pre:g} s before it until the next press "
              f"(at most {args.pass_window:g} s). In it the parser finds the first departure toward the other light, "
              f"then checks that the other light got the message (its Secondary arrival bit) and turned green. Times after the press; "
              f"'told' and 'green' are seconds after the departure.", ""]
        fmt = lambda v: "✗" if v is None or (isinstance(v, float) and np.isnan(v)) else f"✓ {v:g} s"
        tbl = pa.assign(arr=pa.arrival_s.map(fmt), dep=pa.departure_s.map(fmt), told=pa.told_s.map(fmt),
                        green=pa.green_s.map(fmt), reached=pa.reached_s.map(fmt),
                        why=(pa.failed_step + ("; " + pa.note).where(pa.note != "", "")).str.strip("; "))
        R += md_table(tbl, ["pass", "clock", "direction", "arr", "dep", "told", "green", "reached", "result", "why"],
                      ["Pass", "Time", "Direction", "Seen arriving", "Departed", "Next light told", "Next light green",
                       "Reached next light", "Result", "Notes"]) + [""]
        ok = pa[pa.result == "PASS"]
        by_dir = [f"{d}: {(g.result == 'PASS').sum()}/{len(g)}" for d, g in pa[pa.direction != ""].groupby("direction")]
        fails = pa[pa.result != "PASS"]
        R += [f"**Actual Result:** {len(ok)} of {len(pa)} passes completed the hand-off"
              + (f" ({'; '.join(by_dir)})" if by_dir else "")
              + (f". Median: next light told {ok.told_s.median():g} s and green {ok.green_s.median():g} s after the car left"
                 if len(ok) else "")
              + (f". Not completed: {', '.join(f'pass {r.pass_} ({r.failed_step})' for r in fails.rename(columns={'pass': 'pass_'}).itertuples())}"
                 if len(fails) else "") + ".", ""]
        summary.update(passes=len(pa), passes_ok=len(ok))
        df.attrs["pass_marks"] = list(zip(pa.time_s, pa["pass"], pa.result))

    ev = events(df, args.window, present) if run_events else pd.DataFrame()
    if len(ev):
        ev = ev[ev.light.isin(present)].reset_index(drop=True)
    if run_events:
        R += ["## Detection events", ""]
        if ev.empty:
            R += ["_No arrival or departure bits went high in this log._", ""]
        else:
            ev.to_csv(outdir / "events.csv", index=False)
            ev[ev.result == "PASS"].to_csv(outdir / "successful_detections.csv", index=False)
            s = ev.groupby(["light", "kind", "dir"]).agg(
                count=("result", "size"), passed=("result", lambda x: (x == "PASS").sum()),
                failed=("result", lambda x: (x == "FAIL").sum()),
                median_response_s=("response_s", "median")).reset_index()
            s["median_response_s"] = s["median_response_s"].round(1)
            R += md_table(s, ["light", "kind", "dir", "count", "passed", "failed", "median_response_s"],
                          ["Light", "Event", "Dir", "Count", "PASS", "FAIL", "Median response (s)"]) + [""]
            fails = ev[ev.result == "FAIL"]
            if len(fails):
                R += ["### Failed events", ""] + md_table(
                    fails, ["clock", "light", "kind", "dir", "check"],
                    ["Time", "Light", "Event", "Dir", "What didn't happen"]) + [""]
            arr, dep = ev[ev.kind == "arrival"], ev[(ev.kind == "departure") & (ev.result != "LOGGED")]
            rem = ev[ev.kind == "remote arrival"]
            R += [f"**Actual Result:** {len(arr)} sensor arrivals, {(arr.result == 'PASS').sum()} answered with a green "
                  f"within {args.window:g} s; {len(dep)} departures toward the other light, "
                  f"{(dep.result == 'PASS').sum()} reached it as a Secondary (comms) arrival; "
                  f"{len(rem)} comms arrivals received, {(rem.result == 'PASS').sum()} answered with a green.", ""]
            summary.update(arrivals=len(arr), arrivals_pass=int((arr.result == "PASS").sum()),
                           departures=len(dep), departures_pass=int((dep.result == "PASS").sum()))

    plot_timeline(outdir, df, ev)
    R += ["Files: " + ", ".join(f"`{p.name}`" for p in sorted(outdir.iterdir()) if p.name != "report.md"), ""]
    (outdir / "report.md").write_text("\n".join(R), encoding="utf-8")
    return summary


def plot_timeline(outdir, df, ev):
    if not HAVE_MPL:
        return
    m = df["t"] / 60
    fig, axes = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
    pal = {"north": "#2f6db5", "east": "#d08a1e", "south": "#2a9d63", "west": "#9b4dca"}
    gr = gaps_and_reboots(df)
    present = df.attrs.get("present", list(LIGHTS))
    for L, ax in zip(LIGHTS, axes):
        if L not in present:
            ax.text(0.5, 0.5, f"Light {L}: not connected in this log", transform=ax.transAxes,
                    ha="center", va="center", color="#888", fontsize=11)
            ax.set_yticks([]); ax.set_ylabel(f"Light {L}")
            ax.spines[["top", "right"]].set_visible(False)
            continue
        for a, b in gr["silent"][L]:
            ax.axvspan(a / 60, b / 60, color="#888", alpha=0.18, lw=0,
                       label="Light silent (stale data)" if L == 0 else None)
        for t_ in gr["reboots"][L]:
            ax.axvline(t_ / 60, color="#d1495b", lw=1, ls="--", label="Reboot" if L == 0 else None)
        has_data = False
        for d in DIRS:
            v = num(df[sensor_col(L, d, "arr")])
            has_data |= v.notna().any()
            # break the line across row gaps instead of drawing a straight bridge
            v = v.where(df["t"].diff().fillna(0) <= 5)
            ax.plot(m, v, lw=1, color=pal[d], label=d.capitalize() if L == 0 else None)
        if not has_data:
            ax.text(0.5, 0.5, f"Light {L}: no valid sensor readings (all FAIL)", transform=ax.transAxes,
                    ha="center", va="center", color="#888", fontsize=11)
            ax.set_yticks([])
        for axis_name, shade in (("ns", "#2f6db5"), ("ew", "#d08a1e")):
            on = df[f"L{L}_arr_{axis_name}"].fillna(False).to_numpy(bool)
            ax.fill_between(m, 0, 1, where=on, transform=ax.get_xaxis_transform(),
                            color=shade, alpha=0.12, step="post", linewidth=0)
        for tm, pid, res in df.attrs.get("pass_marks", []):
            ax.axvline(tm / 60, color="#2f8f4e" if res == "PASS" else "#d1495b", lw=0.8, ls=":",
                       label=("Pass mark (green ok, red not)" if L == present[0] and pid == df.attrs["pass_marks"][0][1] else None))
        if len(ev):
            f = ev[(ev.light == L) & (ev.result == "FAIL")]
            ax.scatter(f.time_s / 60, np.zeros(len(f)), marker="x", color="#d1495b", zorder=4,
                       label="Failed event", transform=ax.get_xaxis_transform(), clip_on=False)
        ax.set_ylabel(f"Light {L}\narrival sensor (cm)")
        ax.spines[["top", "right"]].set_visible(False)
    h, l = [], []
    for ax in axes:
        hh, ll = ax.get_legend_handles_labels()
        for a, b in zip(hh, ll):
            if b not in l:
                h.append(a); l.append(b)
    axes[0].legend(h, l, ncol=7, frameon=False, fontsize=8, loc="lower left", bbox_to_anchor=(0, 1.0))
    axes[-1].set_xlabel("Minutes into log  (shaded = arrival bit set; blue N-S, orange E-W)")
    fig.tight_layout()
    fig.savefig(outdir / "timeline.png", dpi=130)
    plt.close(fig)


# ---- intersection map --------------------------------------------------------
# Each arm is drawn as if it were the north arm, then rotated into place.
# Right-hand traffic: on the north arm the arrival lane (cars heading south toward
# the light) is the west lane, the departure lane (cars leaving north) the east lane.
# Left/Center/Right are from the driver's view in that lane. Flip these if needed.
ARRIVAL_ON_LEFT_LOOKING_OUT = True     # arrival lane is on your left standing at the light, looking down the arm
LANE_VIEW = "driver"                   # "driver" = L/C/R as the car sees it; "light" = as seen from the light
ARM_ROTATION = {"north": 0, "east": -90, "south": 180, "west": 90}
MAP_COLORS = {"yes": "#3B6D11", "partial": "#97C459", "no": "#E24B4A", "untested": "#E4E2DA"}


def plot_intersection(outdir, tg, args):
    """Top-down four-way intersection per light, each sensor's lane filled with its tested spots."""
    if not HAVE_MPL or tg is None or tg.empty:
        return
    from matplotlib.patches import Polygon, Patch, Circle
    from matplotlib.lines import Line2D

    dists = sorted({d for d in tg.Placed_Distance_cm if d != ""}, key=lambda d: float(d) if d.replace(".", "", 1).isdigit() else 1e9)
    if not dists:
        dists = [""]
    n = len(dists)
    L, gap = 0.55, 0.12                         # cell length along the arm, gap from the box
    arm_end = 1 + gap + n * L + 0.42
    lights = sorted({int(t[1]) for t in tg.Target_Sensor if re.match(r"L\d_", t)})

    def rot(pts, deg):
        r = np.deg2rad(deg)
        c, s_ = np.cos(r), np.sin(r)
        return [(x * c - y * s_, x * s_ + y * c) for x, y in pts]

    def lane_x(role, lane):
        """x-range of a lane-position column on the canonical (north) arm."""
        arr_side = -1 if ARRIVAL_ON_LEFT_LOOKING_OUT else 1          # -1 = west (x<0)
        side = arr_side if role == "Arr" else -arr_side
        cols = ["Right", "Center", "Left"]                           # outer edge -> center line, arrival driver's view
        # the arrival driver faces the light (toward -y); their right is the outer edge.
        # the departure driver faces away (toward +y); their right is also the outer edge.
        if LANE_VIEW == "light" and role == "Arr":
            cols = cols[::-1]
        k = cols.index(lane) if lane in cols else 1
        outer, inner = side * 1.0, 0.0
        w = (inner - outer) / 3
        return outer + k * w, outer + (k + 1) * w

    fig, axes = plt.subplots(1, len(lights), figsize=(max(8.0, 6.6 * len(lights)), 7.6), squeeze=False)
    for ax, Lid in zip(axes[0], lights):
        ax.set_aspect("equal"); ax.axis("off")
        lim = arm_end + 1.0
        ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim)
        # roads and the intersection box
        for arm, deg in ARM_ROTATION.items():
            ax.add_patch(Polygon(rot([(-1, 1), (1, 1), (1, arm_end), (-1, arm_end)], deg),
                                 closed=True, fc="#B4B2A9", ec="none", zorder=1))
            (x0, y0), (x1, y1) = rot([(0, 1), (0, arm_end)], deg)
            ax.plot([x0, x1], [y0, y1], color="white", lw=1.4, ls=(0, (4, 3)), zorder=2)
            lx, ly = rot([(0, arm_end + 0.42)], deg)[0]
            ax.text(lx, ly, arm.capitalize(), ha="center", va="center", fontsize=11, fontweight="bold", color="#2C2C2A")
            for role in ("Arr", "Dep"):
                xa, xb = lane_x(role, "Center")
                tx, ty = rot([((xa + xb) / 2 * 3 if False else (lane_x(role, "Left")[1] + lane_x(role, "Right")[0]) / 2,
                               1 + gap + n * L + 0.22)], deg)[0]
                ax.text(tx, ty, role, ha="center", va="center", fontsize=7, color="#444441", zorder=6)
        ax.add_patch(Polygon([(-1, -1), (1, -1), (1, 1), (-1, 1)], closed=True, fc="#B4B2A9", ec="none", zorder=1))
        ax.add_patch(Polygon([(-0.38, -0.38), (0.38, -0.38), (0.38, 0.38), (-0.38, 0.38)], closed=True,
                             fc="#444441", ec="#2C2C2A", zorder=3))
        ax.text(0, 0, f"L{Lid}", ha="center", va="center", color="white", fontsize=11, fontweight="bold", zorder=4)

        # each sensor's lane: one cell per tested distance x lane position
        sub = tg[tg.Target_Sensor.str.startswith(f"L{Lid}_")]
        tested = 0
        for arm, deg in ARM_ROTATION.items():
            for role in ("Arr", "Dep"):
                col = f"L{Lid}_{arm.capitalize()}_{role}"
                cells = sub[sub.Target_Sensor == col]
                for i, d in enumerate(dists):
                    for lane in LANES:
                        xa, xb = lane_x(role, lane)
                        ya, yb = 1 + gap + i * L, 1 + gap + (i + 1) * L
                        h = cells[(cells.Placed_Distance_cm == d) &
                                  ((cells.Lane_Position == lane) | ((cells.Lane_Position == "") & (lane == "Center")))]
                        if h.empty:
                            fc, txt = MAP_COLORS["untested"], ""
                        else:
                            tested += 1
                            pct = int(h.bit_pct.iat[0])
                            fc = MAP_COLORS["yes" if pct >= args.pass_pct else ("partial" if pct > 0 else "no")]
                            txt = f"{pct}"
                        pts = rot([(xa + 0.02, ya + 0.02), (xb - 0.02, ya + 0.02), (xb - 0.02, yb - 0.02), (xa + 0.02, yb - 0.02)], deg)
                        ax.add_patch(Polygon(pts, closed=True, fc=fc, ec="white", lw=0.6, zorder=4))
                        if txt:
                            cx, cy = rot([((xa + xb) / 2, (ya + yb) / 2)], deg)[0]
                            ax.text(cx, cy, txt, ha="center", va="center", fontsize=6,
                                    color="white" if fc in (MAP_COLORS["yes"], MAP_COLORS["no"]) else "#173404", zorder=5)
                            if h.also_triggered.iat[0]:
                                ox, oy = rot([(xb - 0.1, yb - 0.12)], deg)[0]
                                ax.add_patch(Circle((ox, oy), 0.045, fc="#EF9F27", ec="#633806", lw=0.4, zorder=6))
        # distance labels along the north arm
        for i, d in enumerate(dists):
            x_lab = -1.12 if ARRIVAL_ON_LEFT_LOOKING_OUT else 1.12
            ax.text(x_lab, 1 + gap + (i + 0.5) * L, f"{d} cm" if d else "", ha="right" if x_lab < 0 else "left",
                    va="center", fontsize=7, color="#5F5E5A")
        ok = tg[(tg.Target_Sensor.str.startswith(f"L{Lid}_")) & (tg.detected == "YES")]
        ax.text(0, lim - 0.05, f"Light {Lid}: detected at {len(ok)} of {tested} spots", ha="center", va="top",
                fontsize=12, color="#2C2C2A")

    handles = [Patch(fc=MAP_COLORS["yes"], label=f"Detected (bit set ≥{args.pass_pct:g}%)"),
               Patch(fc=MAP_COLORS["partial"], label="Partial (edge of range)"),
               Patch(fc=MAP_COLORS["no"], label="Missed"),
               Patch(fc=MAP_COLORS["untested"], label="Not tested"),
               Line2D([0], [0], marker="o", color="none", markerfacecolor="#EF9F27", markersize=7,
                      label="Another sensor also fired")]
    fig.legend(handles=handles, loc="lower center", ncol=3, frameon=False, fontsize=8.5, bbox_to_anchor=(0.5, 0.0))
    view = "the driver's view" if LANE_VIEW == "driver" else "the light's view"
    fig.text(0.5, 0.105, f"Each lane runs from the spot closest to the light out to {dists[-1]} cm; left / center / right\n"
                         f"across the lane are from {view}. Numbers are the % of rows with the status bit set.",
             ha="center", va="center", fontsize=8, color="#5F5E5A")
    fig.tight_layout(rect=(0, 0.14, 1, 1))
    fig.savefig(outdir / "detection_map.png", dpi=150)
    plt.close(fig)


def plot_link(outdir, lc, args):
    if not HAVE_MPL:
        return
    conds = list(dict.fromkeys(lc.condition))
    lights = sorted(lc.light.unique())
    fig, ax = plt.subplots(figsize=(max(6.5, 1.9 * len(conds) + 2), 4.6))
    w = 0.8 / max(1, len(lights))
    shades = {0: "#185FA5", 1: "#85B7EB"}
    for j, L in enumerate(lights):
        sub = lc[lc.light == L].set_index("condition").reindex(conds)
        x = np.arange(len(conds)) + (j - (len(lights) - 1) / 2) * w
        ax.bar(x, sub.loss_pct, width=w * 0.9, color=shades.get(L, "#888"), label=f"Light {L} measured loss")
        ax.errorbar(x, sub.loss_pct, yerr=[np.zeros(len(x)), (sub.upper95_pct - sub.loss_pct).clip(lower=0)],
                    fmt="none", ecolor="#444441", capsize=5, lw=1.2)
        for xi, lp, ub, n in zip(x, sub.loss_pct, sub.upper95_pct, sub.expected):
            if lp == lp:
                ax.text(xi, ub, f"{lp:.2g}%\n{int(n):,} pkts", ha="center", va="bottom", fontsize=7.5, color="#2C2C2A")
    ax.axhline(args.loss_req, color="#A32D2D", ls="--", lw=1.2, label=f"Requirement: under {args.loss_req:g}%")
    labels = []
    for c in conds:
        d = lc[lc.condition == c].distance_m.iloc[0]
        labels.append(c + (f"\n{d} m" if d else ""))
    ax.set_xticks(np.arange(len(conds)), labels)
    ax.set_ylabel("Packet loss (%)")
    ax.set_ylim(0, max(args.loss_req * 2, float(np.nanmax(lc.upper95_pct)) * 1.35))
    ax.spines[["top", "right"]].set_visible(False)
    ax.legend(frameon=False, fontsize=8, loc="upper left")
    ax.set_title("Packet loss by condition (whisker = 95% upper bound)", loc="left", fontsize=10.5)
    fig.tight_layout()
    fig.savefig(outdir / "link_conditions.png", dpi=150)
    plt.close(fig)


def plot_latency(outdir, got, res):
    if not HAVE_MPL:
        return
    pairs = sorted({(a, b) for a, b in zip(got["from"], got["to"])})
    fig, ax = plt.subplots(figsize=(8, 1.4 + 0.8 * len(pairs)))
    rng = np.random.default_rng(0)
    for i, (a, b) in enumerate(pairs):
        v = got[(got["from"] == a) & (got["to"] == b)].latency_ms
        ax.scatter(v, i + rng.uniform(-0.15, 0.15, len(v)), s=26, color="#185FA5", alpha=0.8, zorder=3)
        ax.plot([v.median()] * 2, [i - 0.3, i + 0.3], color="#2C2C2A", lw=2.5, zorder=4)
        ax.text(v.median(), i + 0.36, f"median {v.median():.0f} ms", ha="center", fontsize=8, color="#2C2C2A")
    ax.set_yticks(range(len(pairs)), [f"L{a} → L{b}" for a, b in pairs])
    ax.set_ylim(-0.6, len(pairs) - 0.2)
    ax.set_xlim(min(0, float(got.latency_ms.min()) * 1.15), float(got.latency_ms.max()) * 1.15 + 10)
    ax.set_xlabel(f"Departure to the other light's Secondary arrival (ms), each dot one hand-off, ±{res:.0f} ms")
    ax.grid(axis="x", alpha=0.3)
    ax.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig(outdir / "latency.png", dpi=150)
    plt.close(fig)


def plot_matrix(outdir, rows, cols, vals, title, xlabel, ylabel, fname="detection_map.png"):
    if not HAVE_MPL:
        return
    grid = np.array([[vals.get((r, c), np.nan) for c in cols] for r in rows], dtype=float)
    fig, ax = plt.subplots(figsize=(min(1.7 * len(cols) + 2.8, 1.0 * len(cols) + 3.5), 0.42 * len(rows) + 1.6))
    im = ax.imshow(grid, cmap="Greens", vmin=0, vmax=100, aspect="auto")
    for i in range(len(rows)):
        for j in range(len(cols)):
            if not np.isnan(grid[i, j]):
                ax.text(j, i, f"{grid[i, j]:.0f}%", ha="center", va="center",
                        color="white" if grid[i, j] > 60 else "#222", fontsize=9)
    ax.set_xticks(range(len(cols)), [c.replace(" cm ", " cm\n") for c in cols], fontsize=9)
    ax.set_yticks(range(len(rows)), rows, fontsize=9)
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.set_title(title, loc="left", fontsize=11)
    fig.colorbar(im, ax=ax, label="% rows with status bit set", shrink=0.8)
    fig.tight_layout()
    fig.savefig(outdir / fname, dpi=130)
    plt.close(fig)


def plot_map(outdir, g, focus, lanes, dists):
    if not HAVE_MPL:
        return
    grid = np.full((len(dists), len(lanes)), np.nan)
    for r in g.itertuples():
        grid[dists.index(r.Placed_Distance_cm), lanes.index(r.Lane_Position)] = r.bit_pct
    fig, ax = plt.subplots(figsize=(1.6 * len(lanes) + 2, 0.7 * len(dists) + 1.6))
    im = ax.imshow(grid, cmap="Greens", vmin=0, vmax=100, aspect="auto")
    for i in range(len(dists)):
        for j in range(len(lanes)):
            if not np.isnan(grid[i, j]):
                ax.text(j, i, f"{grid[i, j]:.0f}%", ha="center", va="center",
                        color="white" if grid[i, j] > 60 else "#222", fontsize=10)
    ax.set_xticks(range(len(lanes)), [l or "(none)" for l in lanes])
    ax.set_yticks(range(len(dists)), [f"{d} cm" if d else "(none)" for d in dists])
    ax.set_xlabel("Position across lane")
    ax.set_ylabel("Distance from light")
    ax.set_title(f"Detection map: L{focus['light']} {focus['dir']} {focus['role']}", loc="left", fontsize=11)
    fig.colorbar(im, ax=ax, label="% rows with status bit set", shrink=0.8)
    fig.tight_layout()
    fig.savefig(outdir / "detection_map.png", dpi=130)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="+")
    ap.add_argument("-o", "--out", default="results")
    ap.add_argument("--window", type=float, default=25, help="seconds allowed for a response (default 25)")
    ap.add_argument("--delta-cm", type=float, default=5, help="drop below baseline that counts as a hit (default 5)")
    ap.add_argument("--baseline-cm", type=float, help="empty-road reading; default = measured from the log")
    ap.add_argument("--pass-pct", type=float, default=50, help="bit-set %% for a grid spot to count as detected")
    ap.add_argument("--settle", type=int, default=1, help="rows skipped after each car move (default 1)")
    ap.add_argument("--min-rows", type=int, default=2, help="grid spots with fewer rows are ignored (default 2)")
    ap.add_argument("--light", type=int, default=0, help="grid sensor light (with --dir)")
    ap.add_argument("--dir", choices=DIRS, help="grid sensor direction; default = auto")
    ap.add_argument("--role", choices=("arr", "dep"), default="arr", help="grid sensor role (with --dir)")
    ap.add_argument("--include-trials", action="store_true", help="also parse TRIAL_/trial_ logs (skipped by default)")
    ap.add_argument("--loss-req", type=float, default=0.1, help="packet-loss requirement in %% (default 0.1)")
    ap.add_argument("--latency-window", type=float, default=5, help="seconds a hand-off may take before it counts as missed (default 5)")
    ap.add_argument("--pass-window", type=float, default=60, help="longest a pass can take, seconds (default 60)")
    ap.add_argument("--pass-pre", type=float, default=3, help="seconds before a Mark pass press that count (default 3)")
    args = ap.parse_args()

    # expand wildcards ourselves: the Windows command prompt passes *.csv through as-is
    files = [Path(f) for pat in args.csv for f in (sorted(glob.glob(pat)) if any(c in pat for c in "*?[") else [pat])]
    if not files:
        raise SystemExit("No CSV files matched.")
    files = [f for f in files if not f.name.lower().endswith("_raw.csv")]   # read alongside their main log
    if not files:
        raise SystemExit("No CSV files matched.")
    trials = [f for f in files if is_trial(f.name)]
    if trials and not args.include_trials:
        files = [f for f in files if not is_trial(f.name)]
        print(f"Skipping {len(trials)} trial run(s) (add --include-trials to parse them).")
        if not files:
            raise SystemExit("Only trial runs matched.")
    rollup = []
    skipped = []
    for f in files:
        meta = parse_name(f)
        outdir = Path(args.out) / f.stem          # always one subfolder per log
        try:
            df = load(f)
            s = write_report(f, outdir, meta, df, args)
        except PermissionError as e:
            # usually a results file (or the log itself) is open in Excel
            locked = getattr(e, "filename", None) or str(f)
            print(f"SKIPPED {f.name}: '{locked}' is open in another program (close it in Excel and rerun).")
            skipped.append(f.name)
            continue
        except EmptyLog as e:
            print(f"SKIPPED {f.name}: {e}.")
            skipped.append(f.name)
            continue
        except Exception as e:
            # one bad log shouldn't stop the batch; send this line if it happens
            print(f"SKIPPED {f.name}: couldn't parse it ({type(e).__name__}: {e}).")
            skipped.append(f.name)
            continue
        rollup.append(s)
        print(f"{f.name}: {meta['test'] or 'unnamed'} -> {outdir / 'report.md'}")
    if skipped:
        print(f"{len(skipped)} log(s) skipped: {', '.join(skipped)}")
    if not HAVE_MPL:
        print("Note: matplotlib isn't installed, so the PNG charts were skipped. "
              "Install it with:  python -m pip install matplotlib")
    if rollup:
        Path(args.out).mkdir(parents=True, exist_ok=True)
        pd.DataFrame(rollup).to_csv(Path(args.out) / "all_runs.csv", index=False)
        print(f"Roll-up of {len(rollup)} run(s) -> {Path(args.out) / 'all_runs.csv'}")


if __name__ == "__main__":
    main()
