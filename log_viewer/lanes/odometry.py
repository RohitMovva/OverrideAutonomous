"""Odometry and controller internals: tracking wheels vs drive encoders (TRACKWHEEL,
``metrics.tracking_wheel_agreement``), per-motor encoder divergence (Left/Right
Positions, ``metrics.encoder_disagreement``'s live channels, as ``encoders_figure``),
cumulative side travel, RAMSETE vs motion-profile outputs (``outputs_figure``), the
feedforward / feedback split (DRIVECTL), IMU vs filtered heading and raw IMU vs pose
heading (TRACKWHEEL imu=, firmware from 2026-11-11). Those come straight from
``RunData`` arrays; the rest from ``subsystem_data`` (``parse_log`` keeps them per
tick, ``RunData`` does not)."""

from __future__ import annotations

import numpy as np

from . import Lane
from .subsystem_data import prepare
from .subsystem_series import one, stream

GROUP = "Odometry internals"
_DEG = 180.0 / np.pi


def _wrap_deg(a):
    return (np.asarray(a, float) + 180.0) % 360.0 - 180.0


def _travel(run):
    d = stream(run, "odometry")
    if d is None or "tw_wheel_net" not in d:
        return []
    return [s for s in (
        one("vertical wheel", d["t"], d["tw_wheel_net"], shade=d["spans_fallback"]),
        one("drive encoders", d["t"], d["tw_drive_net"], style="dash"),
        one("lateral wheel", d["t"], d["tw_lat_net"], style="dot"),
    ) if s]


def _gap(run):
    d = stream(run, "odometry")
    if d is None or "tw_gap" not in d:
        return []
    return [s for s in (one("drive − wheel", d["t"], d["tw_gap"],
                            shade=d["spans_fallback"]),) if s]


def _wheel_speed(run):
    d = stream(run, "odometry")
    if d is None or "tw_v_wheel" not in d:
        return []
    return [s for s in (
        one("vertical wheel", d["t"], d["tw_v_wheel"]),
        one("drive encoders", d["t"], d["tw_v_drive"], style="dash"),
        one("lateral wheel", d["t"], d["tw_v_lat"], style="dot"),
    ) if s]


def _enc_div(run):
    d = stream(run, "odometry")
    if d is None:
        return []
    return [s for s in (
        one("left", d["t"], d.get("enc_div_l")),
        one("right", d["t"], d.get("enc_div_r"), style="dash"),
    ) if s]


def _enc_travel(run):
    d = stream(run, "odometry")
    if d is None or "cum_l" not in d:
        return []
    return [s for s in (
        one("left", d["t"], d["cum_l"]),
        one("right", d["t"], d["cum_r"], style="dash"),
    ) if s]


def _pair(a, b, names, scale=1.0):
    def series(run):
        out = []
        for key, name, style, band in ((a, names[0], "solid", True),
                                       (b, names[1], "dash", False)):
            if run.has(key):
                s = one(name, run.t, run[key] * scale, style=style, band=band)
                if s:
                    out.append(s)
        return out
    return series


def _heading(run):
    out = []
    if run.has("imu_heading"):
        out.append(one("IMU", run.t, _wrap_deg(run["imu_heading"])))
    if run.has("heading_f"):
        out.append(one("filtered", run.t, _wrap_deg(run["heading_f"] * _DEG), style="dash"))
    if run.has("theta"):
        out.append(one("pose", run.t, _wrap_deg(run["theta"] * _DEG), style="dot", band=False))
    return [s for s in out if s] if len(out) > 1 else []


def lanes() -> list[Lane]:
    kw = dict(group=GROUP, visible=False)
    return [
        Lane("odo_tw_travel", "Forward travel: wheel vs encoders", "in", _travel,
             prepare=prepare, fmt="{:.1f}",
             description="Cumulative over the ticks odometry used the vertical wheel (as "
                         "metrics.tracking_wheel_agreement): solid = vertical tracking "
                         "wheel, dashed = drive encoders, dotted = lateral wheel. Shaded "
                         "where the vertical wheel fell back to the encoders (vok=0)",
             streams=("trackwheel",), **kw),
        Lane("odo_tw_gap", "Drive − wheel travel", "in", _gap, prepare=prepare,
             description="Drive-encoder minus vertical-wheel travel, cumulative: drive "
                         "slip (or a diameter error). Its last value over the wheel's "
                         "travel is tracking_wheel_agreement's slip_fraction",
             streams=("trackwheel",), **kw),
        Lane("odo_tw_speed", "Tracking wheel speed", "in/s", _wheel_speed, prepare=prepare,
             fmt="{:.1f}",
             description="Per-tick deltas / dt: solid = vertical wheel, dashed = drive "
                         "encoders, dotted = lateral wheel (noisy: 10 ms deltas)",
             streams=("trackwheel",), **kw),
        Lane("odo_enc_div", "Encoder divergence", "in", _enc_div, prepare=prepare,
             description="Spread of a side's live motor encoders, each from its first "
                         "sample (metrics.encoder_disagreement's channels; INCHES_PER_TICK). "
                         "Motors on one gearbox cannot really travel apart, so growth is "
                         "mechanical. Solid = left, dashed = right", **kw),
        Lane("odo_enc_travel", "Drive encoder travel", "in", _enc_travel, prepare=prepare,
             fmt="{:.1f}", description="Cumulative average side position: solid = left, "
                                       "dashed = right (encoders_figure)", **kw),
        Lane("odo_v", "Linear velocity: RAMSETE vs profile", "in/s",
             _pair("ramsete_v", "mp_v", ("RAMSETE", "profile")), fmt="{:.1f}",
             description="Solid = RAMSETE output, dashed = motion-profile reference "
                         "(outputs_figure)", **kw),
        Lane("odo_w", "Angular velocity: RAMSETE vs profile", "rad/s",
             _pair("ramsete_w", "mp_w", ("RAMSETE", "profile")),
             description="Solid = RAMSETE output, dashed = motion-profile reference", **kw),
        Lane("odo_ff_fb_l", "Left wheel feedforward / feedback", "motor units",
             _pair("ff_l", "fb_l", ("feedforward", "feedback")), fmt="{:.1f}",
             streams=("drivectl", "ff_lines"), needs="DRIVECTL, firmware from 2026-11-11",
             description="Solid = kS/kV/kA feedforward, dashed = PID feedback (P + I + D) "
                         "of the left command, from the DRIVECTL line; the scrub term "
                         "and the demand are in the Drive controller lanes", **kw),
        Lane("odo_ff_fb_r", "Right wheel feedforward / feedback", "motor units",
             _pair("ff_r", "fb_r", ("feedforward", "feedback")), fmt="{:.1f}",
             streams=("drivectl", "ff_lines"), needs="DRIVECTL, firmware from 2026-11-11",
             description="Solid = kS/kV/kA feedforward, dashed = PID feedback (P + I + D) "
                         "of the right command, from the DRIVECTL line", **kw),
        Lane("odo_heading", "IMU vs filtered heading", "deg", _heading, fmt="{:.1f}",
             y_range=(-185.0, 185.0), ref_lines=(0.0,),
             description="Solid = raw IMU heading, dashed = filtered heading, dotted = "
                         "pose theta; all wrapped to ±180 (only logs that print them)", **kw),
        Lane("odo_imu_raw", "Raw IMU vs pose heading", "deg",
             _pair("hdg_pose", "hdg_imu", ("pose", "IMU × scale")), fmt="{:.1f}",
             streams=("imu_raw",),
             description="Heading change since the run's first tick, unwrapped, CCW +: "
                         "solid = pose theta, dashed = the raw IMU rotation (TRACKWHEEL "
                         "imu=, CW +) negated and times the Build config imuScale. "
                         "Odometry integrates only the IMU, so they lie on top of each "
                         "other (check raw_imu_matches_pose_heading)", **kw),
        Lane("odo_imu_diff", "Pose − IMU heading", "deg", _one_array("pose − IMU", "hdg_diff"),
             fmt="{:.3f}", streams=("imu_raw",),
             description="Pose heading change minus the scaled raw IMU change (the lane "
                         "above): ~0 to print rounding; a step or slope means something "
                         "other than the IMU moved the heading", **kw),
    ]


def _one_array(name, key):
    def series(run):
        if not run.has(key):
            return []
        s = one(name, run.t, run[key])
        return [s] if s else []
    return series
