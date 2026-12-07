from dataclasses import dataclass

try:
    from simple_pid import PID
except ImportError:
    class PID:
        def __init__(self, kp=0.0, ki=0.0, kd=0.0, setpoint=0.0,
                     sample_time=None, output_limits=(None, None),
                     differential_on_measurement=False):
            self.kp, self.ki, self.kd = kp, ki, kd
            self.setpoint = setpoint
            self.output_limits = output_limits
            self._integral = 0.0
            self._last_err = None

        def _clamp(self, val):
            lo, hi = self.output_limits
            if lo is not None and val < lo:
                val = lo
            if hi is not None and val > hi:
                val = hi
            return val

        def __call__(self, measurement: float, dt: float = 1e-3) -> float:
            err = self.setpoint - measurement
            dt = max(float(dt), 1e-6)
            p = self.kp * err
            self._integral = self._clamp(self._integral + self.ki * err * dt)
            d = 0.0 if self._last_err is None else self.kd * (err - self._last_err) / dt
            self._last_err = err
            return self._clamp(p + self._integral + d)

        def reset(self) -> None:
            self._integral = 0.0
            self._last_err = None


@dataclass
class Gains:
    kp: float = 0.0
    ki: float = 0.0
    kd: float = 0.0


class ErrorPID:
    def __init__(self, gains: Gains, lo: float, hi: float):
        self._pid = PID(
            gains.kp, gains.ki, gains.kd,
            setpoint=0.0,
            sample_time=None,               
            output_limits=(lo, hi),
            differential_on_measurement=False,  
        )

    def __call__(self, error: float, dt: float) -> float:
        return float(self._pid(-error, dt=max(dt, 1e-6)))

    def reset(self) -> None:
        self._pid.reset()
