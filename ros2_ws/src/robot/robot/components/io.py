from __future__ import annotations

import threading

from bridge_interfaces.msg import (
    IOInputState,
    IOOutputState,
    IOSetLed,
    IOSetNeopixel,
)

from robot.internal.hardware import (
    BUTTON_COUNT,
    LIMIT_COUNT,
    LEDMode,
    require_enum,
    require_id,
)

from . import Component


class Buttons(Component):
    def __init__(self, robot):
        super().__init__(robot)
        self._buttons: int = 0
        self._limits: int = 0
        self._button_edges: int = 0
        self._limit_edges: int = 0
        self._have_io_input: bool = False
        self._button_events: dict[int, threading.Event] = {}
        self._limit_events: dict[int, threading.Event] = {}

    def _on_io_input(self, msg: IOInputState) -> None:
        with self._lock:
            prev_btn = self._buttons if self._have_io_input else msg.button_mask
            prev_lim = self._limits if self._have_io_input else msg.limit_mask
            self._buttons = msg.button_mask
            self._limits = msg.limit_mask
            self._button_edges |= msg.button_mask & ~prev_btn
            self._limit_edges |= msg.limit_mask & ~prev_lim
            self._have_io_input = True

        for bit in range(16):
            bid = bit + 1
            if ((msg.button_mask >> bit) & 1) and not ((prev_btn >> bit) & 1):
                ev = self._button_events.get(bid)
                if ev:
                    ev.set()
            if ((msg.limit_mask >> bit) & 1) and not ((prev_lim >> bit) & 1):
                ev = self._limit_events.get(bid)
                if ev:
                    ev.set()

    def pressed(self, button: int) -> bool:
        """Read the current level of a button numbered 1–10."""
        button = require_id("button", button, 1, BUTTON_COUNT)
        with self._lock:
            return bool((self._buttons >> (button - 1)) & 1)

    def was_pressed(self, button: int, consume: bool = True) -> bool:
        """Read a latched press and consume it by default."""
        button = require_id("button", button, 1, BUTTON_COUNT)
        mask = 1 << (button - 1)
        with self._lock:
            pressed = bool(self._button_edges & mask)
            if pressed and consume:
                self._button_edges &= ~mask
            return pressed

    def wait_for_button(self, button_id: int, timeout: float = None) -> bool:
        """Wait for a press or return immediately if the button is held."""
        button_id = require_id("button_id", button_id, 1, BUTTON_COUNT)
        with self._lock:
            if (self._buttons >> (button_id - 1)) & 1:
                return True
            ev = threading.Event()
            self._button_events[button_id] = ev

        pressed = ev.wait(timeout=timeout)
        with self._lock:
            self._button_events.pop(button_id, None)
        return pressed

    def get_limit(self, limit_id: int) -> bool:
        """Read the current level of a limit switch numbered 1–8."""
        limit_id = require_id("limit_id", limit_id, 1, LIMIT_COUNT)
        with self._lock:
            return bool((self._limits >> (limit_id - 1)) & 1)

    def was_limit_triggered(self, limit_id: int, consume: bool = True) -> bool:
        """Read a latched switch event and consume it by default."""
        limit_id = require_id("limit_id", limit_id, 1, LIMIT_COUNT)
        mask = 1 << (limit_id - 1)
        with self._lock:
            triggered = bool(self._limit_edges & mask)
            if triggered and consume:
                self._limit_edges &= ~mask
            return triggered

    def wait_for_limit(self, limit_id: int, timeout: float = None) -> bool:
        """Wait for the limit switch to trigger or return immediately if already active."""
        limit_id = require_id("limit_id", limit_id, 1, LIMIT_COUNT)
        with self._lock:
            if (self._limits >> (limit_id - 1)) & 1:
                return True
            ev = threading.Event()
            self._limit_events[limit_id] = ev

        triggered = ev.wait(timeout=timeout)
        with self._lock:
            self._limit_events.pop(limit_id, None)
        return triggered


class LEDs(Component):
    def __init__(self, robot):
        super().__init__(robot)
        self._io_output_state: IOOutputState = None

    def _on_io_output(self, msg: IOOutputState) -> None:
        with self._lock:
            self._io_output_state = msg

    def get_io_output_state(self) -> IOOutputState:
        """Return cached LED/NeoPixel output state from /io_output_state."""
        with self._lock:
            return self._io_output_state

    def set(
        self,
        led: int,
        brightness: int,
        mode: LEDMode | int | None = None,
        period_ms: int | None = None,
        duty_cycle: int = 500,
    ) -> None:
        """Set LED brightness from 0 to 255. Blink and PWM duty cycles use parts per thousand."""
        led_id = require_id("led", led, 0, 4)
        clamped_brightness = max(0, min(255, int(brightness)))
        resolved_mode = (
            int(LEDMode.OFF if clamped_brightness == 0 else LEDMode.ON)
            if mode is None
            else require_enum("mode", mode, LEDMode)
        )
        if period_ms is None:
            period_ms = 1000 if resolved_mode in (int(LEDMode.BLINK), int(LEDMode.BREATHE)) else 0
        msg = IOSetLed()
        msg.led_id = led_id
        msg.brightness = clamped_brightness
        msg.mode = resolved_mode
        msg.period_ms = max(0, int(period_ms))
        msg.duty_cycle = max(0, min(1000, int(duty_cycle)))
        self._ros.led.publish(msg)

    def set_neopixel(self, index: int, red: int, green: int, blue: int) -> None:
        """Set a NeoPixel colour by zero-based index."""
        msg = IOSetNeopixel()
        msg.index = index
        msg.red = red
        msg.green = green
        msg.blue = blue
        self._ros.neo.publish(msg)
