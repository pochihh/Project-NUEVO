from __future__ import annotations

import threading

from bridge_interfaces.msg import (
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


class _Inputs(Component):
    def __init__(self, robot):
        super().__init__(robot)
        self._levels: int | None = None
        self._edges = 0
        self._waiters: dict[threading.Event, int] = {}

    def _update(self, levels: int) -> None:
        if self._levels is not None:
            self._edges |= levels & ~self._levels
        self._levels = levels
        for event, mask in self._waiters.items():
            if levels & mask:
                event.set()

    def _active(self, mask: int) -> bool:
        with self._lock:
            return bool((self._levels or 0) & mask)

    def _triggered(self, mask: int, consume: bool) -> bool:
        with self._lock:
            triggered = bool(self._edges & mask)
            if consume:
                self._edges &= ~mask
            return triggered

    def _wait_for(self, mask: int, timeout_s: float | None) -> bool:
        event = threading.Event()
        with self._lock:
            if (self._levels or 0) & mask:
                event.set()
            self._waiters[event] = mask
        try:
            return self._robot._wait_for_event(event, timeout_s)
        finally:
            with self._lock:
                del self._waiters[event]


class Buttons(_Inputs):
    def pressed(self, button: int) -> bool:
        return self._active(self._mask(button))

    def was_pressed(self, button: int, consume: bool = True) -> bool:
        return self._triggered(self._mask(button), consume)

    def wait_for(self, button: int, timeout_s: float | None = None) -> bool:
        return self._wait_for(self._mask(button), timeout_s)

    @staticmethod
    def _mask(button: int) -> int:
        return 1 << (require_id("button", button, 1, BUTTON_COUNT) - 1)


class Limits(_Inputs):
    def triggered(self, channel: int) -> bool:
        return self._active(self._mask(channel))

    def was_triggered(self, channel: int, consume: bool = True) -> bool:
        return self._triggered(self._mask(channel), consume)

    def wait_for(self, channel: int, timeout_s: float | None = None) -> bool:
        return self._wait_for(self._mask(channel), timeout_s)

    @staticmethod
    def _mask(channel: int) -> int:
        return 1 << (require_id("channel", channel, 1, LIMIT_COUNT) - 1)


class LEDs(Component):
    def __init__(self, robot):
        super().__init__(robot)
        self._io_output_state: IOOutputState = None

    def set(self, led: int, brightness: int) -> None:
        self._set_led(led, brightness)

    def set_neopixel(self, index: int, red: int, green: int, blue: int) -> None:
        """Set a NeoPixel colour by zero-based index."""
        msg = IOSetNeopixel()
        msg.index = index
        msg.red = red
        msg.green = green
        msg.blue = blue
        self._ros.neo.publish(msg)

    def _on_io_output(self, msg: IOOutputState) -> None:
        with self._lock:
            self._io_output_state = msg

    def _get_io_output_state(self) -> IOOutputState | None:
        """Return cached LED/NeoPixel output state from /io_output_state."""
        with self._lock:
            return self._io_output_state

    def _set_led(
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
