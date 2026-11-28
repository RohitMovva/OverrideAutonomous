"""Drive motor health lanes, from DRIVEHEALTH (one line per motor plus the battery,
every Robot::DRIVE_HEALTH_LOG_MS = 100 ms), via ``health_parser``.

One lane per quantity with every drive motor in it (``health_dashboard``'s panels
side by side): the motors of a side are mechanically coupled, so their traces should
sit on top of each other and a sick motor shows as a gap. Left motors are solid,
right dashed, and each motor gets its own tone of the run colour (``Lane.tones``);
the readout names them with their ports. See tests/README.md "Drive motor health
stream".
"""

from __future__ import annotations

from . import Lane
from .subsystem_data import prepare
from .subsystem_series import one, stream

GROUP = "Drive health"
#: V5 motors start limiting current (and set the over-temperature flag) at 55 C
OVER_TEMP_C = 55.0
#: health_parser.LOW_BATTERY_V
LOW_BATTERY_V = 11.5
_SIDE_STYLE = {"L": "solid", "R": "dash"}


def _motors(field: str, shade_ovt: bool = False):
    def series(run):
        motors = stream(run, "health")
        if not motors:
            return []
        out = []
        # L0, L1, ..., R0, R1, ...: the order the tones step through
        for i, name in enumerate(sorted(motors, key=lambda n: (n[:1] != "L", n))):
            m = motors[name]
            # temperatures are whole degrees that differ by a run-long offset: a
            # mean +- spread band across runs would only paint a block
            s = one(m["label"], m["t"], m[field], style=_SIDE_STYLE.get(name[:1], "dot"),
                    band=False, shade=m["spans_ovt"] if shade_ovt else (), tone=i)
            if s:
                out.append(s)
        return out
    return series


def _battery(field, name):
    def series(run):
        d = stream(run, "battery")
        return [s for s in (one(name, d["t"], d[field]),) if s] if d else []
    return series


_METRICS = (
    # field, title, unit, fmt, ref lines, y range, description
    ("temp", "temperature", "°C", "{:.0f}", (OVER_TEMP_C,), None,
     "Dashed line = 55 °C, where V5 motors start to derate. Shaded where the motor "
     "reports over-temperature (ovt=1)"),
    ("current", "current", "mA", "{:.0f}", (0.0,), None,
     "The load each motor actually carries; one at ~0 mA while its partner pulls is a "
     "cut-out (health_parser.partner_imbalance)"),
    ("power", "power", "W", "{:.1f}", (0.0,), None, "Electrical power in"),
    ("volts", "volts seen", "V", "{:.1f}", (0.0,), None,
     "P / I: the voltage the motor really received (NaN below 100 mA). A motor reading "
     "low here while its partner is normal is not getting its command (connector, wire)"),
    ("eff", "efficiency", "%", "{:.0f}", (0.0,), (0.0, 100.0),
     "Mechanical out over electrical in; the motor that gets its power and burns it as "
     "heat"),
)


def lanes() -> list[Lane]:
    kw = dict(group=GROUP, visible=False, prepare=prepare)
    out = []
    for field, title, unit, fmt, refs, yr, desc in _METRICS:
        out.append(Lane(
            f"health_{field}", f"Drive motor {title}", unit,
            _motors(field, shade_ovt=(field == "temp")), fmt=fmt, ref_lines=refs,
            y_range=yr, tones=True,
            description=f"{desc}. Every drive motor: left solid, right dashed, a tone of "
                        "the run colour each; the readout names each with its port", **kw))
    out += [
        Lane("health_batt_v", "Battery voltage", "V", _battery("volts", "battery"),
             fmt="{:.2f}", ref_lines=(LOW_BATTERY_V,),
             description="Dashed line = 11.5 V (health_parser.LOW_BATTERY_V). Logs from "
                         "2026-09-18 on", **kw),
        Lane("health_batt_a", "Battery current", "A", _battery("amps", "battery"),
             fmt="{:.1f}", description="Logs from 2026-09-18 on", **kw),
    ]
    return out
