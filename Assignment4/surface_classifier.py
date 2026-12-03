"""Median filtering and hysteresis for Flow Deck surface classification."""

from __future__ import annotations

from collections import deque
from statistics import median


class MedianFilter:
    def __init__(self, size: int = 5):
        if size < 1:
            raise ValueError("Filter size must be positive")
        self.values = deque(maxlen=size)

    def update(self, value: int | float) -> float | None:
        self.values.append(float(value))
        return median(self.values)


class SurfaceClassifier:
    def __init__(self, dark_higher: bool, entry_dark: float, exit_dark: float,
                 min_squal: int = 10, saturated_limit: int = 8191,
                 accept_saturated_dark: bool = False,
                 valid_limits: tuple[int, int] = (0, 65535)):
        self.dark_higher = dark_higher
        self.entry_dark = entry_dark
        self.exit_dark = exit_dark
        self.min_squal = min_squal
        self.saturated_limit = saturated_limit
        self.accept_saturated_dark = accept_saturated_dark
        self.valid_limits = valid_limits
        self.state = "UNKNOWN"
        self.last_saturated = False
        self.last_valid = False

    def update(self, shutter: int | float | None, squal: int | float | None) -> str:
        self.last_saturated = False
        self.last_valid = False
        if shutter is None or squal is None:
            return "UNKNOWN"
        if not (self.valid_limits[0] < shutter < self.valid_limits[1]):
            return "UNKNOWN"
        if squal < self.min_squal:
            return "UNKNOWN"

        self.last_valid = True
        self.last_saturated = bool(shutter >= self.saturated_limit)

        if self.last_saturated:
            if not self.accept_saturated_dark:
                return "UNKNOWN"
            if self.dark_higher:
                self.state = "DARK"
            else:
                self.state = "LIGHT"
            return self.state

        if self.dark_higher:
            if self.state != "DARK" and shutter >= self.entry_dark:
                self.state = "DARK"
            elif self.state == "DARK" and shutter < self.exit_dark:
                self.state = "LIGHT"
        else:
            if self.state != "DARK" and shutter <= self.entry_dark:
                self.state = "DARK"
            elif self.state == "DARK" and shutter > self.exit_dark:
                self.state = "LIGHT"
        if self.state == "UNKNOWN":
            if self.dark_higher:
                self.state = "DARK" if shutter >= self.entry_dark else "LIGHT"
            else:
                self.state = "DARK" if shutter <= self.entry_dark else "LIGHT"
        return self.state
