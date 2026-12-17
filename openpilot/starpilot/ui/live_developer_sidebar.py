import math
import time
from dataclasses import dataclass

from openpilot.starpilot.ui.raylib import rl

from openpilot.starpilot.ui.layout_preview_sidebar import metric_rects
from openpilot.starpilot.ui.presentation import FontRole


@dataclass(frozen=True)
class DeveloperMetric:
  label: str
  value: str


def finite(value):
  try:
    number = float(value)
    return number if math.isfinite(number) else None
  except (TypeError, ValueError, OverflowError):
    return None


LEGACY_STEER_MAX = 255.  # the limit the raised-torque test compares against (LKAS units)
EPS_SETTLE_SECONDS = .5   # EPS output lags the command; keep the two buckets apart after a raised command


def steer_command_max(cp):
  if getattr(cp, 'brand', None) != 'hyundai':
    return None
  try:
    from opendbc.car.hyundai.values import CarControllerParams
    return finite(CarControllerParams(cp).STEER_MAX)
  except Exception:
    return None


class DeveloperMetrics:
  def __init__(self):
    self.drive = None
    self.maximum = None
    self.driver_torque = None  # smoothed column torque sensor reading (raw MDPS units)
    self.command_max = None    # (fingerprint, STEER_MAX) of the current car
    self.command_peak = None   # largest torque command this drive (LKAS units)
    self.eps_legacy = None     # largest EPS output while the command stayed within the legacy limit
    self.eps_raised = None     # largest EPS output while the command was above it
    self.raised_at = None

  def observe_torque_test(self, car, cp, output, now):
    """Peaks for the raised STEER_MAX test: does the EPS deliver more above the legacy limit, or clip?"""
    fingerprint = str(getattr(cp, 'carFingerprint', '')) if cp is not None else None
    if fingerprint is not None and (self.command_max is None or self.command_max[0] != fingerprint):
      self.command_max = fingerprint, steer_command_max(cp)
    limit = self.command_max[1] if self.command_max is not None and fingerprint is not None else None
    normalized = finite(getattr(getattr(output, 'actuatorsOutput', None), 'torque', None)) if output is not None else None
    if limit is None or normalized is None:
      return None
    command = abs(normalized) * limit
    self.command_peak = command if self.command_peak is None else max(self.command_peak, command)
    raised = command > LEGACY_STEER_MAX + .5
    if raised:
      self.raised_at = now
    eps = finite(getattr(car, 'steeringTorqueEps', None)) if car is not None else None
    # Driver input adds assist torque of its own, so only hands-off samples are comparable.
    if eps is not None and not bool(getattr(car, 'steeringPressed', False)):
      if raised:
        self.eps_raised = abs(eps) if self.eps_raised is None else max(self.eps_raised, abs(eps))
      elif self.raised_at is None or now - self.raised_at > EPS_SETTLE_SECONDS:
        self.eps_legacy = abs(eps) if self.eps_legacy is None else max(self.eps_legacy, abs(eps))
    return command

  def observe(self, *, drive, car, delay, torque, parameters, metric, cp=None, applied=None, delay_selection=None, output=None):
    if drive != self.drive:
      self.drive, self.maximum, self.driver_torque = drive, None, None
      self.command_peak = self.eps_legacy = self.eps_raised = self.raised_at = None
    command = self.observe_torque_test(car, cp, output, time.monotonic()) if drive is not None else None
    # Driver torque: ~1 s running average so a constant offset is readable while driving straight
    raw_torque = finite(getattr(car, 'steeringTorque', None)) if car is not None else None
    if raw_torque is not None:
      self.driver_torque = raw_torque if self.driver_torque is None else self.driver_torque + 0.05 * (raw_torque - self.driver_torque)
    steer_angle = finite(getattr(car, 'steeringAngleDeg', None)) if car is not None else None
    acceleration = finite(getattr(car, 'aEgo', None)) if car is not None else None
    if acceleration is not None and drive is not None and not bool(getattr(car, 'gasPressed', False)):
      self.maximum = max(0., acceleration) if self.maximum is None else max(self.maximum, acceleration)
    unit, conversion = ('m/s²', 1.) if metric else ('ft/s²', 3.280839895)

    def shown(value, decimals=5, suffix=''):
      number = finite(value)
      return '—' if number is None else f'{number:.{decimals}f}{suffix}'

    actual = applied if applied is not None and getattr(applied, 'version', 0) == 1 else None
    def torque_metric(field, label):
      manual = actual is not None and bool(getattr(actual, 'manual' + field.capitalize(), False))
      source = 'LOCKED ' if manual else 'LEARNED ' if actual is not None and actual.learned else 'CURRENT '
      return DeveloperMetric(source + label, shown(getattr(actual, field, None)))

    manual_delay = delay_selection is not None and delay_selection.value is not None
    delay_value = getattr(delay, 'lateralDelay', None) if delay is not None else None
    delay_label = 'ACTUATOR DELAY'
    if delay is not None:
      if manual_delay and finite(delay_value) is not None and abs(delay_value - delay_selection.value) < 1e-5:
        delay_label = 'LOCKED DELAY'
      elif not manual_delay and str(getattr(delay, 'status', '')) == 'estimated':
        delay_label = 'LEARNED DELAY'
    elif not manual_delay:
      base_delay = finite(getattr(cp, 'steerActuatorDelay', None))
      delay_value = None if base_delay is None else base_delay + .2
      delay_label = 'BASE DELAY'
    return (
      DeveloperMetric('DRIVER TORQUE', shown(None if car is None else self.driver_torque, 1)),
      DeveloperMetric('STEER ANGLE', shown(steer_angle, 1, ' deg')),
      DeveloperMetric(delay_label, shown(delay_value, suffix=' s')),
      torque_metric('friction', 'FRICTION'),
      torque_metric('factor', 'LAT ACCEL'),
      DeveloperMetric('CMD TORQUE / PEAK', f"{shown(command, 0)} / {shown(self.command_peak, 0)}"),
      DeveloperMetric('EPS OUT <=255 / >255', f"{shown(self.eps_legacy, 1)} / {shown(self.eps_raised, 1)}"),
    )


def render_sidebar(fonts, frame, metrics):
  rl.draw_rectangle_rec(frame, rl.BLACK)
  for rect, metric in zip(metric_rects(frame, len(metrics)), metrics, strict=True):
    rl.draw_rectangle_rounded_lines_ex(rect, .3, 10, 2, rl.Color(255, 255, 255, 85))
    for line, y in ((metric.label, rect.y + 24), (metric.value, rect.y + 68)):
      size = 30
      measured = fonts.measure(line, FontRole.SEMI_BOLD, size)
      while measured.width > rect.width - 22 and size > 16:
        size -= 1
        measured = fonts.measure(line, FontRole.SEMI_BOLD, size)
      fonts.draw(line, FontRole.SEMI_BOLD, size, rect.x + (rect.width - measured.width) / 2, y, rl.WHITE)
