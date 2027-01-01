"""EPS health and telemetry freshness across the panel, overview and sidebar."""

import os
import types

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")

import pytest

pytest.importorskip("PyQt5")
pytest.importorskip("pyqtgraph")
pytest.importorskip("space_station_interfaces.msg")

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from PyQt5.QtWidgets import QApplication
from space_station_interfaces.msg import (
    BCDUStatus, DDCUStatus, MBSUStatus, SubsystemHeartbeat, SystemState
)

from space_station import eps as eps_module
from space_station import freshness, main_window
from space_station.eps import EPSWidget
from space_station.overview import OverviewWidget

EPS_VALUES = {
    "generation_w": "50000.0", "load_demand_w": "1000.0", "load_served_w": "1000.0",
    "unserved_load_w": "0.0", "power_balance_w": "20000.0", "battery_soc": "0.95",
    "in_eclipse": "false", "shed_loads": "0", "battery_charge_w": "5000.0",
    "battery_discharge_w": "0.0", "shunted_power_w": "100.0",
}


class FakeNode:
    """Collects subscriptions so a test can deliver messages by topic."""

    def __init__(self):
        self.callbacks = {}

    def create_subscription(self, _type, topic, callback, _qos):
        self.callbacks.setdefault(topic, []).append(callback)

    def get_logger(self):
        return types.SimpleNamespace(warn=print, info=print)

    def deliver(self, topic, msg):
        for callback in self.callbacks[topic]:
            callback(msg)


class Clock:
    def __init__(self):
        self.now = 1000.0

    def monotonic(self):
        return self.now


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


@pytest.fixture
def clock(monkeypatch):
    fake = Clock()
    monkeypatch.setattr(eps_module, "time", fake)
    monkeypatch.setattr(freshness, "time", fake)
    return fake


def diagnostics(level=0, drop=(), **values):
    data = {k: v for k, v in {**EPS_VALUES, **values}.items() if k not in drop}
    eps = DiagnosticStatus(name="eps", level=bytes([level]))
    eps.values = [KeyValue(key=k, value=v) for k, v in data.items()]
    solar = DiagnosticStatus(name="eps/solar", message="sunlit")
    solar.values = [KeyValue(key="illumination", value="1.0"),
                    KeyValue(key="ssu_voltage_v", value="160.0")]
    loads = DiagnosticStatus(name="eps/loads")
    loads.values = [KeyValue(key="load:lab", value="1000.0/1000.0 W, p1, ddcu 0")]
    return DiagnosticArray(status=[eps, solar, loads])


def heartbeat(healthy=True, message="nominal"):
    return SubsystemHeartbeat(subsystem_name="eps", healthy=healthy, lifecycle_state=2,
                              status_message=message)


class Station:
    """EPS panel and overview on one fake node, refreshed once per second."""

    def __init__(self, clock):
        self.clock = clock
        self.node = FakeNode()
        self.panel = EPSWidget(self.node)
        self.overview = OverviewWidget(self.node)
        self.overview.set_eps_health_source(self.panel.health)

    def tick(self, seconds=1, diag=None, hb=None):
        for _ in range(seconds):
            self.clock.now += 1.0
            if diag is not None:
                self.node.deliver("/ssos/eps/diagnostics", diag)
            if hb is not None:
                self.node.deliver("/ssos/eps/heartbeat", hb)
            self.panel._refresh()
            self.overview._refresh()

    def samples(self):
        return len(self.panel.plot_gen._x), len(self.panel.plot_soc._x)


@pytest.fixture
def station(app, clock):
    return Station(clock)


def card(widget):
    return widget.value.text(), widget.footer.text()


def row(roster, name="EPS"):
    return roster._rows[name.upper()]._status.text()


# ---------------------------- telemetry freshness ----------------------------
def test_diagnostics_outage_is_marked_stale_while_heartbeat_continues(station):
    station.tick(3, diag=diagnostics(), hb=heartbeat())
    for view in (station.panel.card_load, station.overview.card_eps_load):
        assert card(view) == ("1.0", "FULLY SUPPLIED")
    before = station.samples()
    assert before == (3, 3)

    station.tick(7, hb=heartbeat())
    assert station.samples() == before
    assert station.panel.health()[0] == "NOMINAL"
    assert "diagnostics stale" in station.panel.health_message.text()
    assert station.overview.card_eps_health.footer.text() == "DIAGNOSTICS STALE 7 S"
    panel, overview = station.panel, station.overview
    for view in (panel.card_gen, panel.card_load, panel.card_balance, panel.card_soc,
                 panel.card_served, panel.card_shed, overview.card_eps_gen,
                 overview.card_eps_load, overview.card_eps_soc, overview.card_eps_balance):
        assert view.footer.text() == "STALE · 7 S"
    assert panel.meter_charge._value.text() == "STALE"
    assert "STALE" in panel.hdr_gen.text()
    assert "STALE" in panel.hdr_array.text()
    assert "STALE" in panel.health_conditions.text()
    assert panel._load_rows[0][4].text() == "STALE"


def test_normal_indications_return_when_diagnostics_resume(station):
    station.tick(3, diag=diagnostics(), hb=heartbeat())
    station.tick(7, hb=heartbeat())
    station.tick(2, diag=diagnostics(load_demand_w="2000.0", load_served_w="2000.0"),
                 hb=heartbeat())
    for view in (station.panel.card_load, station.overview.card_eps_load):
        assert card(view) == ("2.0", "FULLY SUPPLIED")
        assert view.value.styleSheet() == ""
    assert station.panel.hdr_gen.text() == "ARRAY GENERATION"
    assert station.panel._load_rows[0][4].text() == "ON"
    assert station.panel.health_message.text() == "nominal"
    # Two new samples, after one break in the trace for the outage.
    ys = list(station.panel.plot_gen._y)
    assert len(ys) == 6
    assert ys[3] != ys[3]
    assert ys[4:] == [50.0, 50.0]


def test_repeated_equal_values_are_still_new_samples(station):
    station.tick(5, diag=diagnostics(), hb=heartbeat())
    assert station.samples() == (5, 5)


def test_heartbeat_without_any_diagnostics(station):
    station.tick(2, hb=heartbeat())
    for view in (station.panel.card_load, station.overview.card_eps_load):
        assert card(view) == ("—", "NO DATA")
    assert "no diagnostics" in station.panel.health_message.text()
    assert station.panel.health_conditions.text() == "no data"
    assert station.samples() == (0, 0)


@pytest.mark.parametrize("bad", [None, "nan", "garbage"])
def test_missing_or_unreadable_field_is_not_kept_from_before(station, bad):
    station.tick(2, diag=diagnostics(), hb=heartbeat())
    broken = diagnostics(drop=("generation_w",)) if bad is None else \
        diagnostics(generation_w=bad)
    station.tick(1, diag=broken, hb=heartbeat())
    assert card(station.panel.card_gen) == ("—", "NO DATA")
    assert card(station.overview.card_eps_gen) == ("—", "NO DATA")
    assert station.samples() == (2, 3)


def test_supply_is_not_claimed_without_the_supply_fields(station):
    station.tick(1, diag=diagnostics(drop=("load_served_w", "unserved_load_w")),
                 hb=heartbeat())
    assert card(station.panel.card_load) == ("1.0", "SUPPLY UNKNOWN")
    assert card(station.overview.card_eps_load) == ("1.0", "SUPPLY UNKNOWN")


def test_unit_topics_go_stale_on_their_own(station):
    node, panel = station.node, station.panel
    node.deliver("/ssos/eps/bcdu/status", BCDUStatus(mode="charging", bus_voltage=160.0))
    node.deliver("/ssos/eps/mbsu/mbsu_0/status", MBSUStatus(bus_voltage=160.0))
    node.deliver("/ssos/eps/ddcu/ddcu_0/status", DDCUStatus(mode="regulating"))
    station.tick(1, diag=diagnostics(), hb=heartbeat())
    assert card(panel.card_bus) == ("160.0", "ON ARRAY")
    assert panel.mbsu_cells[0].tag.text() == "OK"
    station.tick(7, diag=diagnostics(), hb=heartbeat())
    assert panel.card_bus.footer.text().startswith("STALE")
    assert panel.mbsu_cells[0].tag.text() == "STALE"
    assert panel.ddcu_cells[0].tag.text() == "STALE"
    assert panel.mbsu_cells[1].tag.text() == "—"
    assert card(panel.card_load) == ("1.0", "FULLY SUPPLIED")


# ---------------------------- health consistency -----------------------------
@pytest.fixture
def window(app, clock, monkeypatch):
    monkeypatch.setattr(main_window.MainWindow, "_play_video", lambda self, name: None)
    win = main_window.MainWindow()
    win._ros_timer.stop()
    yield win
    win.close()


def second(window, clock, hb=None, level=0):
    """One second of station time, with every 1 Hz GUI timer firing once."""
    clock.now += 1.0
    if hb is not None:
        diag = diagnostics(level=level)
        window.eps_panel._on_diag(diag)
        window.overview_panel._on_eps_diag(diag)
        window.eps_panel._on_heartbeat(hb)
        window._apply_heartbeat("eps", "EPS", "ACTIVE", hb.healthy)
    window.eps_panel._refresh()
    window.overview_panel._refresh()
    window._eps_health_timer.timeout.emit()


def assert_eps_everywhere(window, word):
    assert window.eps_panel.health_value.text() == word
    assert window.overview_panel.card_eps_health.value.text() == word
    assert row(window.overview_panel.roster) == word
    assert row(window.roster) == word


def test_no_heartbeat_is_never_nominal(window, clock):
    second(window, clock)
    assert_eps_everywhere(window, "NO DATA")
    window._apply_system_state("NOMINAL", [])
    assert_eps_everywhere(window, "NO DATA")
    assert window.overview_panel.degraded_label.text() == "EPS NO DATA"
    assert row(window.roster, "GNC") == "NOMINAL"


def test_heartbeat_timeout_reaches_every_view_and_recovers(window, clock):
    second(window, clock, heartbeat())
    window._apply_system_state("NOMINAL", [])
    assert_eps_everywhere(window, "NOMINAL")
    for _ in range(7):
        second(window, clock)
    assert_eps_everywhere(window, "STALE")
    window._apply_system_state("NOMINAL", [])
    assert_eps_everywhere(window, "STALE")
    second(window, clock, heartbeat())
    assert_eps_everywhere(window, "NOMINAL")
    assert window.overview_panel.degraded_label.text() == "ALL SUBSYSTEMS NOMINAL"


@pytest.mark.parametrize("state, degraded", [("DEGRADED", ["eps"]), ("NOMINAL", [])])
def test_system_state_does_not_downgrade_a_fault(window, clock, state, degraded):
    second(window, clock, heartbeat(False, "2 load(s) shed"), level=2)
    assert_eps_everywhere(window, "FAULT")
    window._apply_system_state(state, degraded)
    assert_eps_everywhere(window, "FAULT")


def test_component_fault_reads_degraded(window, clock):
    second(window, clock, heartbeat(False, "MBSU channel feeder open"), level=1)
    window._apply_system_state("DEGRADED", ["eps"])
    assert_eps_everywhere(window, "DEGRADED")


def test_system_state_enum_matches_the_message():
    assert main_window._STATE_NAMES[SystemState.NOMINAL] == "NOMINAL"
    assert main_window._STATE_NAMES[SystemState.DEGRADED] == "DEGRADED"
