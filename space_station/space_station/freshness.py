"""Telemetry freshness: when each source last delivered, and how a metric is
drawn when its source is fresh, stale or has never reported."""

import math
import time

STALE_S = 5.0


def to_float(text):
    """Finite float, or None for anything missing or unreadable."""
    try:
        value = float(text)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


class Freshness:
    """Receipt time and message count per telemetry source."""

    def __init__(self, stale_s=STALE_S):
        self._stale_s = stale_s
        self._times = {}
        self._counts = {}

    def mark(self, key):
        self._times[key] = time.monotonic()
        self._counts[key] = self._counts.get(key, 0) + 1

    def count(self, key):
        return self._counts.get(key, 0)

    def age(self, key):
        """Seconds since the source last delivered (None = never)."""
        if key not in self._times:
            return None
        return time.monotonic() - self._times[key]

    def is_stale(self, key):
        """True if the source delivered once but has since gone quiet."""
        age = self.age(key)
        return age is not None and age > self._stale_s

    def is_fresh(self, key):
        return key in self._times and not self.is_stale(key)

    def stale_text(self, key):
        return f"STALE · {self.age(key) or 0.0:.0f} S"


def show_metric(card, rx, key, value, render):
    """Draw one MetricCard. render(value) -> (text, footer, footer color).

    A missing value reads NO DATA. A stale one keeps its last reading, greyed,
    but loses its verdict (e.g. FULLY SUPPLIED): that is no longer verified."""
    if value is None:
        card.set_no_data()
        return
    text, footer, color = render(value)
    card.set_value(text)
    if rx.is_stale(key):
        card.set_stale(rx.stale_text(key))
    else:
        card.set_footer(footer, color)
