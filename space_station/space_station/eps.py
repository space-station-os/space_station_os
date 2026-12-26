"""
EPSWidget — Electrical Power System console (generation, storage, distribution).

Telemetry display for the ssos_eps physics package. Subscribes to the /ssos/eps
topics, degrades gracefully ("—" / "NO DATA") when a publisher is absent, and
never crashes on missing data.

============================================================================
TOPIC CONTRACT  (matched against ssos_eps eps_node)
============================================================================
  /ssos/eps/diagnostics        diagnostic_msgs/DiagnosticArray
        status "eps":          generation_w, available_power_w, load_demand_w,
                               load_served_w, unserved_load_w, power_balance_w,
                               battery_power_w, battery_charge_w,
                               battery_discharge_w, shunted_power_w,
                               battery_soc, stored_energy_kwh, in_eclipse
        status "eps/solar":    illumination, beta_deg, gimbal_locked,
                               panel_temperature_c, ssu_voltage_v,
                               ssu_current_a, degradation_factor
        status "eps/bcdu":     charging, discharging, idle, fault, degraded
        status "eps/battery":  max_temperature_c, failed_orus, overheated_orus
        status "eps/loads":    load:<id> -> "served/requested W, p<prio>,
                               ddcu <n>[, shed]"

  /ssos/eps/bcdu/status               space_station_interfaces/BCDUStatus
  /ssos/eps/bcdu/channel_<n>/status   space_station_interfaces/BCDUStatus  (12)
  /ssos/eps/battery/oru_<n>/state     sensor_msgs/BatteryState             (24)
  /ssos/eps/mbsu/mbsu_<n>/status      space_station_interfaces/MBSUStatus   (4)
  /ssos/eps/ddcu/ddcu_<n>/status      space_station_interfaces/DDCUStatus   (8)
  /ssos/eps/heartbeat                 space_station_interfaces/SubsystemHeartbeat

EPS health (classify_health) is shared with the overview and the sidebar:
  NOMINAL   heartbeat healthy
  DEGRADED  heartbeat unhealthy, "eps" diagnostic at WARN
  FAULT     heartbeat unhealthy, "eps" diagnostic at ERROR (load not supplied)
  STALE     no heartbeat for HEARTBEAT_STALE_S
  NO DATA   nothing received yet

Measurements have their own freshness, independent of the heartbeat: a source
quiet for STALE_S keeps its last reading, greyed and marked STALE, a value that
never arrived reads NO DATA, and the plots only take newly received samples.
============================================================================
"""

from PyQt5.QtWidgets import (
    QWidget, QLabel, QVBoxLayout, QHBoxLayout, QGridLayout, QFrame
)
from PyQt5.QtCore import QTimer

import re
import time

from sensor_msgs.msg import BatteryState
try:
    from diagnostic_msgs.msg import DiagnosticArray
    _HAVE_DIAG = True
except Exception:
    DiagnosticArray = None
    _HAVE_DIAG = False
try:
    from space_station_interfaces.msg import BCDUStatus
    _HAVE_BCDU = True
except Exception:
    BCDUStatus = None
    _HAVE_BCDU = False
try:
    from space_station_interfaces.msg import SubsystemHeartbeat
    _HAVE_HB = True
except Exception:
    SubsystemHeartbeat = None
    _HAVE_HB = False
try:
    from space_station_interfaces.msg import DDCUStatus, MBSUStatus
    _HAVE_DIST = True
except Exception:
    DDCUStatus = MBSUStatus = None
    _HAVE_DIST = False

from space_station import theme
from space_station.freshness import Freshness, STALE_S, show_metric, to_float
from space_station.widgets import (
    MetricCard, SpecRow, TelemetryPlot, MeterBar, page_header
)

N_CHANNELS = 12
N_ORUS = 24
N_MBSU = 4
N_DDCU = 8

_DDCU_TAGS = {
    "regulating": ("REG", "green"),
    "overload": ("OVLD", "amber"),
    "off": ("OFF", "red"),
    "tripped": ("TRIP", "red"),
}
HEARTBEAT_STALE_S = STALE_S
_LIFECYCLE_WORDS = {0: "UNCONFIGURED", 1: "INACTIVE", 2: "ACTIVE", 3: "FINALIZED"}
HEALTH_COLORS = {
    "NOMINAL": "green",
    "DEGRADED": "amber",
    "FAULT": "red",
    "STALE": "txt3",
    "NO DATA": "txt3",
}
_ROSTER_STATUS = {
    "NOMINAL": "nominal",
    "DEGRADED": "degraded",
    "FAULT": "fault",
    "STALE": "stale",
    "NO DATA": "no data",
}
_CONDITION_NAMES = {
    "eps": "EPS",
    "eps/solar": "Solar",
    "eps/bcdu": "BCDU",
    "eps/battery": "Battery",
    "eps/mbsu": "MBSU",
    "eps/ddcu": "DDCU",
    "eps/loads": "Loads",
}


def level_int(level):
    """DiagnosticStatus.level arrives as bytes in rclpy."""
    if isinstance(level, (bytes, bytearray)):
        return level[0] if level else 0
    try:
        return int(level)
    except (TypeError, ValueError):
        return 0


def classify_health(healthy, level, age_s):
    """EPS health word from the heartbeat, the "eps" diagnostic level and the
    heartbeat age (None = no heartbeat yet)."""
    if healthy is None or age_s is None:
        return "NO DATA"
    if age_s > HEARTBEAT_STALE_S:
        return "STALE"
    if healthy:
        return "NOMINAL"
    return "FAULT" if level >= 2 else "DEGRADED"


def roster_status(word):
    """SubsystemRoster status for an EPS health word."""
    return _ROSTER_STATUS.get(word, "unknown")


def sunlight_footer(eps):
    """(text, color) for the array card from the "eps" diagnostic values."""
    eclipse = eps.get("in_eclipse")
    if eclipse is None:
        return "SUN STATE UNKNOWN", "muted"
    return ("ECLIPSE", "muted") if eclipse == "true" else ("SUNLIT", "green")


def balance_metric(watts):
    return (f"{watts / 1000.0:+.1f}", "SURPLUS" if watts >= 0 else "DEFICIT",
            "green" if watts >= 0 else "amber")


def soc_metric(soc):
    pct = soc * 100.0
    low = pct < LOW_SOC_PCT
    return f"{pct:.1f}", "LOW" if low else "NOMINAL", "red" if low else "green"


_LOAD_RE = re.compile(
    r"([\d.]+)/([\d.]+) W, p(\d+), ddcu (-?\d+)(, shed)?")
ARRAY_PEAK_KW = 84.0
LOW_SOC_PCT = 20.0
PLOT_MIN_HEIGHT = 280

_MODE_TAGS = {
    "charging": ("CHG", "green"),
    "discharging": ("DIS", "amber"),
    "idle": ("IDLE", "txt3"),
    "fault": ("FAULT", "red"),
}


def _section(text):
    lab = QLabel(text)
    lab.setProperty("class", "label")
    lab.setFont(theme.label_font(12, tracking=2.0))
    return lab


def _card_header(text):
    lab = QLabel(text)
    lab.setProperty("class", "label")
    lab.setFont(theme.label_font(10, tracking=2.0))
    return lab


def _stat_line(label, unit):
    row = QHBoxLayout()
    row.setContentsMargins(0, 0, 0, 0)
    lab = QLabel(label.upper())
    lab.setProperty("class", "label")
    lab.setFont(theme.label_font(10, tracking=1.5))
    row.addWidget(lab)
    row.addStretch()
    val = QLabel("—")
    val.setProperty("class", "value")
    val.setFont(theme.mono_font(15))
    row.addWidget(val)
    u = QLabel(unit)
    u.setProperty("class", "label")
    u.setFont(theme.label_font(10))
    row.addWidget(u)
    return row, val


def _tint(label, color_key):
    label.setStyleSheet(f"color: {theme.color(color_key)};")


class _Cell(QFrame):
    """A compact tile: title + mode tag on top, a mono readout below."""

    def __init__(self, title, parent=None):
        super().__init__(parent)
        self.setStyleSheet(
            f"QFrame {{ border: 1px solid {theme.color('line')};"
            f" border-radius: 4px; background: {theme.color('panel')}; }}"
            f" QLabel {{ border: none; background: transparent; }}")
        v = QVBoxLayout(self)
        v.setContentsMargins(10, 8, 10, 8)
        v.setSpacing(4)
        top = QHBoxLayout()
        top.setContentsMargins(0, 0, 0, 0)
        self.title = QLabel(title)
        self.title.setFont(theme.label_font(10, tracking=1.5, bold=True))
        self.title.setStyleSheet(f"color: {theme.color('txt')};")
        top.addWidget(self.title)
        top.addStretch()
        self.tag = QLabel("—")
        self.tag.setFont(theme.mono_font(9))
        top.addWidget(self.tag)
        v.addLayout(top)
        self.readout = QLabel("—")
        self.readout.setFont(theme.mono_font(13))
        self.readout.setStyleSheet(f"color: {theme.color('txt2')};")
        v.addWidget(self.readout)
        self.set_tag("—", "txt3")

    def set_tag(self, text, color_key):
        self.tag.setText(text)
        self.tag.setStyleSheet(
            f"color: {theme.color(color_key)}; border: 1px solid {theme.color('line')};"
            f" border-radius: 3px; padding: 1px 4px;")

    def set_readout(self, text, color_key="txt2"):
        self.readout.setText(text)
        self.readout.setStyleSheet(f"color: {theme.color(color_key)};")

    def set_stale(self, text):
        """Keep the last readout, greyed and marked as no longer live."""
        self.set_tag("STALE", "amber")
        self.readout.setStyleSheet(f"color: {theme.color('txt3')};")
        self.setToolTip(text)


class EPSWidget(QWidget):
    def __init__(self, node, parent=None):
        super().__init__(parent)
        self.node = node

        # latched telemetry (None == no data yet)
        self._eps = {}
        self._solar = {}
        self._bcdu_diag = {}
        self._battery = {}
        self._bcdu = None
        self._channels = [None] * N_CHANNELS
        self._orus = [None] * N_ORUS
        self._mbsus = [None] * N_MBSU
        self._ddcus = [None] * N_DDCU
        self._loads = {}
        self._loads_diag = {}
        self._load_rows = []
        self._hb = None
        self._hb_time = None
        self._diag_levels = {}
        self._injected = {}
        self._rx = Freshness()
        self._plot_t = 0.0
        self._plotted_count = 0
        self._plot_gap = False

        self._build_ui()
        self._init_ros()

        self._refresh_timer = QTimer(self)
        self._refresh_timer.timeout.connect(self._refresh)
        self._refresh_timer.start(1000)  # 1 Hz

    # ----------------------------- UI -----------------------------
    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(16)

        root.addWidget(page_header(
            "Electrical Power", "Solar Arrays · Batteries · Distribution", "EPS"))

        # --- Health banner ---
        banner = QFrame()
        banner.setProperty("class", "card")
        bl = QHBoxLayout(banner)
        bl.setContentsMargins(18, 14, 18, 14)
        bl.setSpacing(24)
        state_col = QVBoxLayout()
        state_col.addWidget(_card_header("EPS HEALTH"))
        self.health_value = QLabel("NO DATA")
        self.health_value.setFont(theme.mono_font(20, bold=True))
        self.health_value.setStyleSheet(f"color: {theme.color('txt3')};")
        state_col.addWidget(self.health_value)
        self.health_lifecycle = QLabel("LIFECYCLE —")
        self.health_lifecycle.setFont(theme.mono_font(10))
        self.health_lifecycle.setStyleSheet(f"color: {theme.color('txt3')};")
        state_col.addWidget(self.health_lifecycle)
        bl.addLayout(state_col)
        msg_col = QVBoxLayout()
        msg_col.addWidget(_card_header("STATUS"))
        self.health_message = QLabel("waiting for /ssos/eps/heartbeat")
        self.health_message.setFont(theme.sans_font(13))
        self.health_message.setWordWrap(True)
        msg_col.addWidget(self.health_message)
        msg_col.addStretch()
        bl.addLayout(msg_col, 2)
        cond_col = QVBoxLayout()
        cond_col.addWidget(_card_header("ACTIVE CONDITIONS"))
        self.health_conditions = QLabel("—")
        self.health_conditions.setFont(theme.mono_font(11))
        self.health_conditions.setWordWrap(True)
        cond_col.addWidget(self.health_conditions)
        cond_col.addStretch()
        bl.addLayout(cond_col, 3)
        inj_col = QVBoxLayout()
        inj_col.addWidget(_card_header("INJECTED FAULTS"))
        self.health_injected = QLabel("none")
        self.health_injected.setFont(theme.mono_font(11))
        self.health_injected.setWordWrap(True)
        inj_col.addWidget(self.health_injected)
        inj_col.addStretch()
        bl.addLayout(inj_col, 2)
        root.addWidget(banner)

        # --- Power balance ---
        root.addWidget(_section("POWER BALANCE · PRIMARY BUS"))
        self.card_gen = MetricCard("Array Generation", "—", "kW", "NO DATA", "muted")
        self.card_load = MetricCard("Station Load", "—", "kW", "NO DATA", "muted")
        self.card_balance = MetricCard("Power Balance", "—", "kW", "NO DATA", "muted")
        self.card_soc = MetricCard("Battery SOC", "—", "%", "NO DATA", "muted")
        self.card_bus = MetricCard("Bus Voltage", "—", "V", "NO DATA", "muted")
        root.addWidget(SpecRow([self.card_gen, self.card_load, self.card_balance,
                                self.card_soc, self.card_bus]))

        plots = QHBoxLayout()
        plots.setSpacing(16)
        soc_card = QFrame()
        soc_card.setProperty("class", "card")
        sl = QVBoxLayout(soc_card)
        sl.setContentsMargins(16, 14, 16, 14)
        self.hdr_soc = _card_header("BATTERY STATE OF CHARGE")
        sl.addWidget(self.hdr_soc)
        self.plot_soc = TelemetryPlot(max_points=600, y_range=(0, 100),
                                      setpoint=LOW_SOC_PCT, y_label="%")
        self.plot_soc.setMinimumHeight(PLOT_MIN_HEIGHT)
        sl.addWidget(self.plot_soc)
        plots.addWidget(soc_card, 1)

        gen_card = QFrame()
        gen_card.setProperty("class", "card")
        gl = QVBoxLayout(gen_card)
        gl.setContentsMargins(16, 14, 16, 14)
        self.hdr_gen = _card_header("ARRAY GENERATION")
        gl.addWidget(self.hdr_gen)
        self.plot_gen = TelemetryPlot(max_points=600, y_range=(0, ARRAY_PEAK_KW * 1.05),
                                      y_label="kW")
        self.plot_gen.setMinimumHeight(PLOT_MIN_HEIGHT)
        gl.addWidget(self.plot_gen)
        plots.addWidget(gen_card, 1)
        root.addLayout(plots)

        flows = QFrame()
        flows.setProperty("class", "card")
        fl = QHBoxLayout(flows)
        fl.setContentsMargins(18, 14, 18, 14)
        fl.setSpacing(24)
        self.meter_charge = MeterBar("Battery Charge", "kW", "green")
        self.meter_discharge = MeterBar("Battery Discharge", "kW", "amber")
        self.meter_shunt = MeterBar("Shunted", "kW", "accent")
        fl.addWidget(self.meter_charge, 1)
        fl.addWidget(self.meter_discharge, 1)
        fl.addWidget(self.meter_shunt, 1)
        root.addWidget(flows)

        # --- Solar arrays ---
        root.addWidget(_section("SOLAR ARRAYS · SARJ · SSU"))
        solar = QHBoxLayout()
        solar.setSpacing(16)
        arr_card = QFrame()
        arr_card.setProperty("class", "card")
        al = QVBoxLayout(arr_card)
        al.setContentsMargins(16, 14, 16, 14)
        al.setSpacing(12)
        self.hdr_array = _card_header("ARRAY / POINTING")
        al.addWidget(self.hdr_array)
        r1, self.val_sun = _stat_line("Sun State", "")
        r2, self.val_illum = _stat_line("Illumination", "%")
        r3, self.val_beta = _stat_line("Beta Angle", "°")
        r4, self.val_gimbal = _stat_line("SARJ", "")
        r5, self.val_degr = _stat_line("Array Output", "% BOL")
        for r in (r1, r2, r3, r4, r5):
            al.addLayout(r)
        al.addStretch()
        solar.addWidget(arr_card, 1)

        ssu_card = QFrame()
        ssu_card.setProperty("class", "card")
        ul = QVBoxLayout(ssu_card)
        ul.setContentsMargins(16, 14, 16, 14)
        ul.setSpacing(12)
        self.hdr_ssu = _card_header("SEQUENTIAL SHUNT UNIT")
        ul.addWidget(self.hdr_ssu)
        r6, self.val_ssu_v = _stat_line("SSU Voltage", "V")
        r7, self.val_ssu_i = _stat_line("SSU Current", "A")
        r8, self.val_avail = _stat_line("Available Power", "kW")
        r9, self.val_panel_t = _stat_line("Panel Temp", "°C")
        for r in (r6, r7, r8, r9):
            ul.addLayout(r)
        ul.addStretch()
        solar.addWidget(ssu_card, 1)
        root.addLayout(solar)

        # --- BCDU channels ---
        root.addWidget(_section("BATTERY CHARGE / DISCHARGE UNITS · 12 CHANNELS"))
        self.card_bcdu_mode = MetricCard("BCDU Mode", "—", "", "NO DATA", "muted")
        self.card_bcdu_i = MetricCard("Bus Current", "—", "A", "NO DATA", "muted")
        self.card_batt_p = MetricCard("Battery Power", "—", "kW", "NO DATA", "muted")
        self.card_bcdu_health = MetricCard("Channels", "—", "", "NO DATA", "muted")
        root.addWidget(SpecRow([self.card_bcdu_mode, self.card_bcdu_i,
                                self.card_batt_p, self.card_bcdu_health]))
        ch_frame = QFrame()
        ch_frame.setProperty("class", "card")
        cg = QGridLayout(ch_frame)
        cg.setContentsMargins(12, 12, 12, 12)
        cg.setSpacing(8)
        self.channel_cells = []
        for c in range(N_CHANNELS):
            cell = _Cell(f"CH {c}")
            cg.addWidget(cell, c // 6, c % 6)
            self.channel_cells.append(cell)
        root.addWidget(ch_frame)

        # --- Battery ORUs ---
        root.addWidget(_section("LI-ION BATTERY ORUS · 24 UNITS"))
        self.card_energy = MetricCard("Stored Energy", "—", "kWh", "NO DATA", "muted")
        self.card_min_soc = MetricCard("Lowest ORU", "—", "%", "NO DATA", "muted")
        self.card_batt_t = MetricCard("Max Temp", "—", "°C", "NO DATA", "muted")
        self.card_failed = MetricCard("Failed ORUs", "—", "", "NO DATA", "muted")
        root.addWidget(SpecRow([self.card_energy, self.card_min_soc,
                                self.card_batt_t, self.card_failed]))
        oru_frame = QFrame()
        oru_frame.setProperty("class", "card")
        og = QGridLayout(oru_frame)
        og.setContentsMargins(12, 12, 12, 12)
        og.setSpacing(8)
        self.oru_cells = []
        for i in range(N_ORUS):
            cell = _Cell(f"ORU {i}")
            og.addWidget(cell, i // 6, i % 6)
            self.oru_cells.append(cell)
        root.addWidget(oru_frame)

        # --- Distribution ---
        root.addWidget(_section("DISTRIBUTION · 4 MBSU · 8 DDCU · LOADS"))
        self.card_requested = MetricCard("Load Requested", "—", "kW", "NO DATA", "muted")
        self.card_served = MetricCard("Load Served", "—", "kW", "NO DATA", "muted")
        self.card_shed = MetricCard("Shed Loads", "—", "", "NO DATA", "muted")
        self.card_dist_loss = MetricCard("DDCU Losses", "—", "kW", "NO DATA", "muted")
        self.card_margin = MetricCard("Supply Margin", "—", "kW", "NO DATA", "muted")
        root.addWidget(SpecRow([self.card_requested, self.card_served, self.card_shed,
                                self.card_dist_loss, self.card_margin]))
        mbsu_frame = QFrame()
        mbsu_frame.setProperty("class", "card")
        mg = QGridLayout(mbsu_frame)
        mg.setContentsMargins(12, 12, 12, 12)
        mg.setSpacing(8)
        self.mbsu_cells = []
        for m in range(N_MBSU):
            cell = _Cell(f"MBSU {m}")
            mg.addWidget(cell, 0, m)
            self.mbsu_cells.append(cell)
        root.addWidget(mbsu_frame)
        ddcu_frame = QFrame()
        ddcu_frame.setProperty("class", "card")
        dg = QGridLayout(ddcu_frame)
        dg.setContentsMargins(12, 12, 12, 12)
        dg.setSpacing(8)
        self.ddcu_cells = []
        for d in range(N_DDCU):
            cell = _Cell(f"DDCU {d}")
            dg.addWidget(cell, d // 4, d % 4)
            self.ddcu_cells.append(cell)
        root.addWidget(ddcu_frame)
        loads_frame = QFrame()
        loads_frame.setProperty("class", "card")
        lv = QVBoxLayout(loads_frame)
        lv.setContentsMargins(16, 14, 16, 14)
        self.hdr_loads = _card_header("LOADS")
        lv.addWidget(self.hdr_loads)
        self.loads_grid = QGridLayout()
        self.loads_grid.setHorizontalSpacing(24)
        self.loads_grid.setVerticalSpacing(6)
        for col, title in enumerate(("LOAD", "PRIORITY", "DDCU", "SERVED / REQUESTED", "STATE")):
            lab = QLabel(title)
            lab.setProperty("class", "label")
            lab.setFont(theme.label_font(10, tracking=1.5))
            self.loads_grid.addWidget(lab, 0, col)
        lv.addLayout(self.loads_grid)
        root.addWidget(loads_frame)

        root.addStretch()

    # ----------------------------- ROS -----------------------------
    def _init_ros(self):
        try:
            if _HAVE_DIAG:
                self.node.create_subscription(
                    DiagnosticArray, "/ssos/eps/diagnostics", self._on_diag, 10)
            if _HAVE_BCDU:
                self.node.create_subscription(
                    BCDUStatus, "/ssos/eps/bcdu/status", self._on_bcdu, 10)
                for c in range(N_CHANNELS):
                    self.node.create_subscription(
                        BCDUStatus, f"/ssos/eps/bcdu/channel_{c}/status",
                        lambda msg, idx=c: self._on_channel(idx, msg), 10)
            for i in range(N_ORUS):
                self.node.create_subscription(
                    BatteryState, f"/ssos/eps/battery/oru_{i}/state",
                    lambda msg, idx=i: self._on_oru(idx, msg), 10)
            if _HAVE_HB:
                self.node.create_subscription(
                    SubsystemHeartbeat, "/ssos/eps/heartbeat", self._on_heartbeat, 10)
            if _HAVE_DIST:
                for m in range(N_MBSU):
                    self.node.create_subscription(
                        MBSUStatus, f"/ssos/eps/mbsu/mbsu_{m}/status",
                        lambda msg, idx=m: self._on_mbsu(idx, msg), 10)
                for d in range(N_DDCU):
                    self.node.create_subscription(
                        DDCUStatus, f"/ssos/eps/ddcu/ddcu_{d}/status",
                        lambda msg, idx=d: self._on_ddcu(idx, msg), 10)
        except Exception as e:
            self.node.get_logger().warn(f"[eps] subscription setup failed: {e}")

    def _on_diag(self, msg):
        for status in msg.status:
            values = {kv.key: kv.value for kv in status.values}
            values["_message"] = status.message
            values["_level"] = level_int(status.level)
            self._rx.mark(status.name)
            self._diag_levels[status.name] = (values["_level"], status.message)
            if status.name == "eps/faults":
                self._injected = {k: v for k, v in values.items() if not k.startswith("_")}
            elif status.name == "eps":
                self._eps = values
            elif status.name == "eps/solar":
                self._solar = values
            elif status.name == "eps/bcdu":
                self._bcdu_diag = values
            elif status.name == "eps/battery":
                self._battery = values
            elif status.name == "eps/loads":
                self._loads_diag = values
                loads = {}
                for key, value in values.items():
                    if not key.startswith("load:"):
                        continue
                    m = _LOAD_RE.match(value)
                    if m:
                        loads[key[5:]] = (float(m.group(1)), float(m.group(2)),
                                          int(m.group(3)), int(m.group(4)),
                                          m.group(5) is not None)
                self._loads = loads

    def _on_heartbeat(self, msg):
        self._hb = msg
        self._hb_time = time.monotonic()

    def _on_bcdu(self, msg):
        self._bcdu = msg
        self._rx.mark("bcdu")

    def _on_channel(self, idx, msg):
        self._channels[idx] = msg
        self._rx.mark(("channel", idx))

    def _on_oru(self, idx, msg):
        self._orus[idx] = msg
        self._rx.mark(("oru", idx))

    def _on_mbsu(self, idx, msg):
        self._mbsus[idx] = msg
        self._rx.mark(("mbsu", idx))

    def _on_ddcu(self, idx, msg):
        self._ddcus[idx] = msg
        self._rx.mark(("ddcu", idx))

    # ----------------------------- refresh -----------------------------
    def _refresh(self):
        self._plot_t += 1.0
        self._refresh_health()
        self._refresh_balance()
        self._refresh_solar()
        self._refresh_bcdu()
        self._refresh_batteries()
        self._refresh_distribution()

    def _show(self, card, key, value, render):
        show_metric(card, self._rx, key, value, render)

    def _set_header(self, label, title, key):
        """Card header, carrying the age of its data once that is stale."""
        stale = self._rx.is_stale(key)
        label.setText(f"{title} · {self._rx.stale_text(key)}" if stale else title)
        label.setStyleSheet(f"color: {theme.color('amber')};" if stale else "")

    def _refresh_plots(self, gen_w, soc):
        # Only a newly received diagnostic is a new sample.
        self._set_header(self.hdr_gen, "ARRAY GENERATION", "eps")
        self._set_header(self.hdr_soc, "BATTERY STATE OF CHARGE", "eps")
        if self._rx.is_stale("eps"):
            self._plot_gap = True
        if self._rx.count("eps") == self._plotted_count:
            return
        self._plotted_count = self._rx.count("eps")
        for plot, value, scale in ((self.plot_gen, gen_w, 1.0e-3), (self.plot_soc, soc, 100.0)):
            if value is None:
                continue
            if self._plot_gap:
                plot.add_gap(self._plot_t)
            plot.add_point(self._plot_t, value * scale)
        self._plot_gap = False

    def _refresh_balance(self):
        e = self._eps
        gen = to_float(e.get("generation_w"))
        load = to_float(e.get("load_demand_w"))
        unserved = to_float(e.get("unserved_load_w"))
        balance = to_float(e.get("power_balance_w"))
        soc = to_float(e.get("battery_soc"))

        def supply(v):
            text = f"{v / 1000.0:.1f}"
            if unserved is None:
                return text, "SUPPLY UNKNOWN", "muted"
            if unserved > 1.0:
                return text, f"{unserved / 1000.0:.1f} KW UNSERVED", "red"
            return text, "FULLY SUPPLIED", "green"

        def bus(v):
            if v <= 0.0:
                return f"{v:.1f}", "BUS DOWN", "red"
            if v < 155.0:
                return f"{v:.1f}", "ON BATTERY", "amber"
            return f"{v:.1f}", "ON ARRAY", "green"

        self._show(self.card_gen, "eps", gen, lambda v: (
            f"{v / 1000.0:.1f}", *sunlight_footer(e)))
        self._show(self.card_load, "eps", load, supply)
        self._show(self.card_balance, "eps", balance, balance_metric)
        self._show(self.card_soc, "eps", soc, soc_metric)
        self._show(self.card_bus, "bcdu",
                   None if self._bcdu is None else to_float(self._bcdu.bus_voltage), bus)
        self._refresh_plots(gen, soc)

        for meter, key in ((self.meter_charge, "battery_charge_w"),
                           (self.meter_discharge, "battery_discharge_w"),
                           (self.meter_shunt, "shunted_power_w")):
            value = to_float(e.get(key))
            if value is None:
                meter.set_unavailable()
            elif self._rx.is_stale("eps"):
                meter.set_unavailable("STALE")
            else:
                meter.set_value(f"{value / 1000.0:.1f}",
                                min(value / 1000.0 / ARRAY_PEAK_KW, 1.0))

    def _refresh_solar(self):
        s = self._solar
        self._set_header(self.hdr_array, "ARRAY / POINTING", "eps/solar")
        self._set_header(self.hdr_ssu, "SEQUENTIAL SHUNT UNIT", "eps/solar")
        stale = self._rx.is_stale("eps/solar")

        def line(label, text, color="txt", is_stale=stale):
            label.setText("—" if text is None else text)
            _tint(label, "txt3" if text is None or is_stale else color)

        def number(key, fmt, scale=1.0):
            value = to_float(s.get(key))
            return None if value is None else fmt.format(value * scale)

        message = s.get("_message")
        line(self.val_sun, None if message is None else
             "ECLIPSE" if message == "eclipse" else "SUN")
        line(self.val_illum, number("illumination", "{:.0f}", 100.0))
        line(self.val_beta, number("beta_deg", "{:+.1f}"))
        gimbal = s.get("gimbal_locked")
        locked = gimbal == "true"
        line(self.val_gimbal, None if gimbal is None else
             "GIMBAL LOCK" if locked else "TRACKING", "amber" if locked else "txt")
        degraded = (to_float(s.get("degradation_factor")) or 0.0) < 1.0
        line(self.val_degr, number("degradation_factor", "{:.0f}", 100.0),
             "amber" if degraded else "txt")
        line(self.val_ssu_v, number("ssu_voltage_v", "{:.1f}"))
        line(self.val_ssu_i, number("ssu_current_a", "{:.0f}"))
        line(self.val_panel_t, number("panel_temperature_c", "{:.1f}"))
        avail = to_float(self._eps.get("available_power_w"))
        line(self.val_avail, None if avail is None else f"{avail / 1000.0:.1f}",
             is_stale=self._rx.is_stale("eps"))

    def _refresh_bcdu(self):
        d = self._bcdu_diag
        faulted = int(to_float(d.get("fault")) or 0)
        degraded = int(to_float(d.get("degraded")) or 0)

        def mode(msg):
            text = (msg.mode or "idle").upper()
            if msg.fault:
                return (text, (msg.fault_message or "FAULT").upper(),
                        "red" if faulted or msg.mode == "fault" else "amber")
            return text, "NOMINAL", "green"

        def current(msg):
            return (f"{msg.current_draw:+.0f}",
                    "TO BUS" if msg.current_draw > 0 else
                    "FROM BUS" if msg.current_draw < 0 else "—", "muted")

        def battery(v):
            return (f"{v / 1000.0:+.1f}",
                    "DISCHARGING" if v > 0 else "CHARGING" if v < 0 else "IDLE",
                    "amber" if v > 0 else "green" if v < 0 else "muted")

        def channels(_):
            text = (f"{d.get('charging', '0')}C · {d.get('discharging', '0')}D · "
                    f"{d.get('idle', '0')}I")
            if faulted:
                return text, f"{faulted} FAULTED", "red"
            if degraded:
                return text, f"{degraded} DEGRADED", "amber"
            return text, "ALL NOMINAL", "green"

        self._show(self.card_bcdu_mode, "bcdu", self._bcdu, mode)
        self._show(self.card_bcdu_i, "bcdu", self._bcdu, current)
        self._show(self.card_batt_p, "eps", to_float(self._eps.get("battery_power_w")), battery)
        self._show(self.card_bcdu_health, "eps/bcdu", d.get("fault"), channels)

        for c, msg in enumerate(self._channels):
            cell = self.channel_cells[c]
            if msg is None:
                continue
            if self._rx.is_stale(("channel", c)):
                cell.set_stale(self._rx.stale_text(("channel", c)))
                continue
            mode = msg.mode or "idle"
            tag, color = _MODE_TAGS.get(mode, (mode.upper(), "txt3"))
            if msg.fault and mode != "fault":
                color = "amber"
            cell.set_tag(tag, color)
            cell.set_readout(f"{msg.current_draw:+.1f} A · {msg.bus_voltage:.0f} V",
                             "red" if mode == "fault" else "amber" if msg.fault else "txt2")
            cell.setToolTip(msg.fault_message or mode)

    def _refresh_batteries(self):
        b = self._battery
        hot_orus = int(to_float(b.get("overheated_orus")) or 0)
        self._show(self.card_energy, "eps", to_float(self._eps.get("stored_energy_kwh")),
                   lambda v: (f"{v:.1f}", "AT OPEN CIRCUIT", "muted"))
        self._show(self.card_min_soc, "eps", to_float(self._eps.get("min_oru_soc")), soc_metric)
        self._show(self.card_batt_t, "eps/battery", to_float(b.get("max_temperature_c")),
                   lambda v: (f"{v:.1f}", f"{hot_orus} OVER TEMP" if hot_orus else "NOMINAL",
                              "red" if hot_orus else "green"))
        self._show(self.card_failed, "eps/battery", b.get("failed_orus"),
                   lambda v: (v, "NONE" if v == "0" else "ISOLATED",
                              "green" if v == "0" else "amber"))

        for i, msg in enumerate(self._orus):
            cell = self.oru_cells[i]
            if msg is None:
                continue
            if self._rx.is_stale(("oru", i)):
                cell.set_stale(self._rx.stale_text(("oru", i)))
                continue
            pct = msg.percentage * 100.0
            dead = msg.power_supply_health == BatteryState.POWER_SUPPLY_HEALTH_DEAD
            hot = msg.power_supply_health == BatteryState.POWER_SUPPLY_HEALTH_OVERHEAT
            status = msg.power_supply_status
            if dead:
                cell.set_tag("FAIL", "red")
            elif status == BatteryState.POWER_SUPPLY_STATUS_CHARGING:
                cell.set_tag("CHG", "green")
            elif status == BatteryState.POWER_SUPPLY_STATUS_DISCHARGING:
                cell.set_tag("DIS", "amber")
            elif status == BatteryState.POWER_SUPPLY_STATUS_FULL:
                cell.set_tag("FULL", "accent")
            else:
                cell.set_tag("IDLE", "txt3")
            color = "red" if dead or pct < LOW_SOC_PCT else ("amber" if hot else "txt2")
            cell.set_readout(f"{pct:5.1f}% · {msg.voltage:.1f} V", color)
            cell.setToolTip(
                f"Voltage: {msg.voltage:.2f} V\n"
                f"Current: {msg.current:+.2f} A (+charge)\n"
                f"Charge: {msg.charge:.1f} / {msg.capacity:.1f} Ah\n"
                f"Temperature: {msg.temperature:.1f} °C")

    def _refresh_distribution(self):
        e = self._eps
        requested = to_float(e.get("load_demand_w"))
        served = to_float(e.get("load_served_w"))
        capability = to_float(e.get("supply_capability_w"))
        primary = to_float(e.get("primary_load_w"))
        margin = None if capability is None or primary is None else capability - primary

        def served_metric(v):
            text = f"{v / 1000.0:.1f}"
            if requested is None:
                return text, "DEMAND UNKNOWN", "muted"
            short = requested - v
            return (text, f"{short / 1000.0:.1f} KW SHORT" if short > 1.0 else "ALL SUPPLIED",
                    "red" if short > 1.0 else "green")

        self._show(self.card_requested, "eps", requested,
                   lambda v: (f"{v / 1000.0:.1f}", f"{len(self._loads)} LOADS", "muted"))
        self._show(self.card_served, "eps", served, served_metric)
        self._show(self.card_shed, "eps", e.get("shed_loads"),
                   lambda v: (v, "NONE" if v == "0" else "LOWEST PRIORITY FIRST",
                              "green" if v == "0" else "amber"))
        self._show(self.card_dist_loss, "eps", to_float(e.get("distribution_loss_w")),
                   lambda v: (f"{v / 1000.0:.2f}", "DDCU HEAT", "muted"))
        self._show(self.card_margin, "eps", margin,
                   lambda v: (f"{v / 1000.0:.1f}", "ARRAY + BATTERIES",
                              "green" if v > 5000.0 else "amber"))

        for m, msg in enumerate(self._mbsus):
            if msg is None:
                continue
            cell = self.mbsu_cells[m]
            if self._rx.is_stale(("mbsu", m)):
                cell.set_stale(self._rx.stale_text(("mbsu", m)))
                continue
            if msg.unstable:
                cell.set_tag("DOWN", "red")
            elif msg.fault:
                cell.set_tag("DEG", "amber")
            else:
                cell.set_tag("OK", "green")
            chans = "".join("●" if ok else "○" for ok in msg.source_available)
            cell.set_readout(f"{chans} {msg.bus_voltage:.0f} V · "
                             f"{msg.supplied_power / 1000.0:.1f} kW",
                             "red" if msg.unstable else "txt2")
            cell.setToolTip(
                f"Source channels: {list(msg.source_channels)}\n"
                f"Available: {msg.available_sources}\n"
                f"Demand: {msg.demand_power:.0f} W\n"
                f"Supplied: {msg.supplied_power:.0f} W\n"
                f"{msg.fault_message or 'nominal'}")

        for d, msg in enumerate(self._ddcus):
            if msg is None:
                continue
            cell = self.ddcu_cells[d]
            if self._rx.is_stale(("ddcu", d)):
                cell.set_stale(self._rx.stale_text(("ddcu", d)))
                continue
            tag, color = _DDCU_TAGS.get(msg.mode, (msg.mode.upper(), "txt3"))
            cell.set_tag(tag, color)
            load_pct = 100.0 * msg.output_power / msg.rated_power if msg.rated_power else 0.0
            cell.set_readout(f"{msg.output_power / 1000.0:.2f} kW ({load_pct:.0f}%) · "
                             f"{msg.temperature:.0f} °C",
                             "red" if color == "red" else "amber" if msg.fault else "txt2")
            cell.setToolTip(
                f"MBSU {msg.mbsu_index}\n"
                f"Input: {msg.input_voltage:.1f} V, {msg.input_power:.0f} W\n"
                f"Output: {msg.output_voltage:.2f} V, {msg.output_power:.0f} W\n"
                f"Loads: {msg.active_loads} on, {msg.shed_loads} shed\n"
                f"{msg.fault_message or 'nominal'}")

        self._refresh_load_rows()

    def _refresh_load_rows(self):
        self._set_header(self.hdr_loads, "LOADS", "eps/loads")
        stale = self._rx.is_stale("eps/loads")
        names = sorted(self._loads, key=lambda n: (self._loads[n][2], n))
        while len(self._load_rows) < len(names):
            row = len(self._load_rows) + 1
            labels = []
            for col in range(5):
                lab = QLabel("—")
                lab.setFont(theme.mono_font(12))
                self.loads_grid.addWidget(lab, row, col)
                labels.append(lab)
            self._load_rows.append(labels)
        for i, labels in enumerate(self._load_rows):
            visible = i < len(names)
            for lab in labels:
                lab.setVisible(visible)
            if not visible:
                continue
            served, requested, priority, ddcu, shed = self._loads[names[i]]
            labels[0].setText(names[i])
            labels[1].setText(str(priority))
            labels[2].setText(str(ddcu))
            labels[3].setText(f"{served:.0f} / {requested:.0f} W")
            if stale:
                state, color = "STALE", "amber"
            elif shed:
                state, color = "SHED", "red"
            elif served + 1.0 < requested:
                state, color = "LIMITED", "amber"
            else:
                state, color = "ON", "green"
            labels[4].setText(state)
            labels[4].setStyleSheet(f"color: {theme.color(color)};")
            labels[0].setStyleSheet(
                f"color: {theme.color('txt3') if shed or stale else theme.color('txt')};")
            for lab in labels[1:4]:
                lab.setStyleSheet(f"color: {theme.color('txt3')};" if stale else "")

    # ----------------------------- health -----------------------------
    def health(self):
        """(word, status message, lifecycle word) for the current EPS state."""
        age = None if self._hb_time is None else time.monotonic() - self._hb_time
        healthy = None if self._hb is None else bool(self._hb.healthy)
        level = self._diag_levels.get("eps", (0, ""))[0]
        word = classify_health(healthy, level, age)
        message = self._hb.status_message if self._hb is not None else ""
        if word == "STALE":
            message = f"no heartbeat for {age:.0f} s"
        elif word != "NO DATA" and not self._rx.is_fresh("eps"):
            # Alive, but its measurements are not being received.
            quiet = self._rx.age("eps")
            note = "no diagnostics" if quiet is None else f"diagnostics stale {quiet:.0f} s"
            message = note if word == "NOMINAL" else f"{message or word.lower()}; {note}"
        lifecycle = "—" if self._hb is None else _LIFECYCLE_WORDS.get(
            int(self._hb.lifecycle_state), "UNKNOWN")
        return word, message, lifecycle

    def roster_status(self):
        return roster_status(self.health()[0])

    def _refresh_health(self):
        word, message, lifecycle = self.health()
        color = HEALTH_COLORS.get(word, "txt3")
        self.health_value.setText(word)
        self.health_value.setStyleSheet(f"color: {theme.color(color)};")
        self.health_lifecycle.setText(f"LIFECYCLE {lifecycle}")
        if message:
            self.health_message.setText(message)
        self.health_message.setStyleSheet(
            f"color: {theme.color('txt') if word == 'NOMINAL' else theme.color(color)};")

        # Conditions and injected faults come with the diagnostics.
        if self._rx.age("eps") is None:
            for label in (self.health_conditions, self.health_injected):
                label.setText("no data")
                _tint(label, "txt3")
            return
        lines = []
        worst = 0
        for name, (level, msg) in sorted(self._diag_levels.items()):
            if name in _CONDITION_NAMES and level > 0:
                tag = "ERR" if level >= 2 else "WARN"
                lines.append(f"{tag:4} {_CONDITION_NAMES[name]}: {msg}")
                worst = max(worst, level)
        injected = [f"{k}  ({v})" for k, v in sorted(self._injected.items())]
        stale = self._rx.is_stale("eps")
        for label, entries, color in (
                (self.health_conditions, lines, "red" if worst >= 2 else "amber"),
                (self.health_injected, injected, "amber")):
            text = "\n".join(entries) if entries else "none"
            label.setText(f"{self._rx.stale_text('eps')}\n{text}" if stale else text)
            _tint(label, "txt3" if stale or not entries else color)
