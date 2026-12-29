from src.core import CarModelConfig


class SigmaDeltaThrottle:
    """First-order sigma-delta modulator for smooth fractional throttle bytes.

    Because the RC car's UDP protocol only accepts integer throttle bytes
    (e.g. 146 = slow hairpin, 147 = brisk cruise), plain rounding discards
    fractional control demand across most of the speed curve. Accumulating
    the fractional residual across camera frames (~24 Hz) produces a smooth
    duty cycle averaged by the motor's ~0.42s mechanical inertia.
    """

    def __init__(self, car: CarModelConfig) -> None:
        self._car = car
        self._accum = 0.0

    def reset(self) -> None:
        self._accum = 0.0

    def next_byte(self, speed_pct: float) -> int:
        s = max(0.0, min(100.0, float(speed_pct)))
        if s <= 0.0:
            self._accum = 0.0
            return self._car.stop_byte
        lo = self._car.min_throttle_byte
        hi = max(lo, self._car.max_throttle_byte)
        target = lo + (s / 100.0) * (hi - lo)
        base = int(target)
        frac = target - base
        self._accum += frac
        if self._accum >= 1.0:
            self._accum -= 1.0
            return min(hi, base + 1)
        return max(lo, min(hi, base))
