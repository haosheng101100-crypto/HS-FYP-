"""Reproducible input and controlled cases for the offline comparison."""

import argparse
import json
from pathlib import Path

import numpy as np

from integration.flight_prediction import select_nominal_mode
from landing.receding_landing import FlightState, PlatformState
from landing.stage6_nominal import platform_from_vehicle
from stage6.observation import Observation
from stage6.predictor import VehiclePredictor

from .opportunities import build_planner, compare


def forecast_case(planner, geometry, *, raw=False, gap=.047, position_error=0., velocity_error=0.):
    now = 10.
    speed = .25
    predictor = VehiclePredictor(geometry.offset_xy, jerk_process_scale=.01)
    for stamp in np.linspace(8., 9.95, 40):
        stamp = float(stamp)
        x = speed * (stamp - now) + geometry.offset_xy[0]
        predictor.update(Observation(stamp, stamp + .04, (x, 0.), 0., np.diag([.002**2] * 3)))
    packet = predictor.forecast(now, step_s=.05, particles_per_mode=12, seed=20261118)
    if packet["status"] != "ready":
        raise RuntimeError("Development forecast failed to sample all modes")
    if raw:
        model = packet["models"][select_nominal_mode([m["posterior_weight"] for m in packet["models"]])]
        nominal = platform_from_vehicle(model["state"], model["name"], now, .8, geometry.offset_xy,
                                        geometry.half_extents, source_id="development_raw",
                                        trusted_until=now + 2.)
    else:
        # Controlled regression fixture. Preserve the real packet format but use
        # known constant vehicle motion, independently adjustable in each branch.
        initial = [0., 0., 0., speed, 0., 0., 0., 0.]
        for model in packet["models"]:
            for branch in model["trajectories"]:
                branch["initial_state"] = initial.copy()
                branch["states"] = [[speed * t, *initial[1:]] for t in packet["horizons_s"]]
        nominal = PlatformState(now, (*geometry.offset_xy, .8), (speed, 0., 0.), (0., 0., 0.),
                                half_extents=geometry.half_extents)
    center = planner.envelope.centered_body_xy_in_deck(nominal.deck())
    lowest_leg = min(leg.center_body_m[2] - leg.length_m / 2 for leg in planner.geometry.legs)
    x, y, z = nominal.position
    state = FlightState(now, (x + center[0] + planner.offset[0] + position_error,
                              y + center[1] + planner.offset[1],
                              z - lowest_leg + planner.offset[2] + gap),
                        (speed + velocity_error, 0., 0.), (0., 0., 0.))
    return packet, nominal, state


def temporary_speed_disagreement(packet):
    """Controlled test: one branch accelerates modestly, then matches deck speed."""
    path = packet["models"][-1]["trajectories"][-1]
    breakpoints = [.4, .63, .68, .84]
    speeds = [0., .064, .064, 0.]
    for time_s, row in zip(packet["horizons_s"], path["states"]):
        knots = np.array([0., *(t for t in breakpoints if t < time_s), time_s])
        delta = np.interp(knots, breakpoints, speeds, left=0., right=0.)
        row[0] += float(np.trapezoid(delta, knots))
        row[3] += float(delta[-1])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--refine", action="store_true", help="replan against failing sampled constraints")
    args = parser.parse_args()
    planner, design, geometry = build_planner(Path.cwd())
    output = args.output
    cases = {}
    default_descents = (.65, .75, .85)
    for name, (options, descents) in {
        "controlled_aligned": ({}, default_descents),
        "controlled_wait_window": ({}, default_descents),
        "real_stage6_sample": ({"raw": True}, default_descents),
        "short_horizon_high_gap": ({"raw": True, "gap": .25}, default_descents),
        "real_stage6_lower_gap": ({"raw": True, "gap": .015}, (.35, .45, .55, .65)),
    }.items():
        packet, nominal, state = forecast_case(planner, geometry, **options)
        if name == "controlled_wait_window":
            temporary_speed_disagreement(packet)
        result = compare(planner, design, geometry, packet, nominal, state,
                         waits=(0., .15, .25, 1.45), descents=descents, refine=args.refine)
        result["input_scope"] = "full Stage 6 predictor" if options.get("raw") else "controlled regression packet"
        result["input_gap_m"] = options.get("gap", .047)
        result["initial_state"] = list(state.position), list(state.velocity), list(state.acceleration)
        cases[name] = result
        output.parent.mkdir(exist_ok=True, parents=True)
        output.write_text(json.dumps(cases, indent=2, allow_nan=False), encoding="utf-8")
        print(name, result["recommendation"], [(r["wait_s"], r["descent_s"], r["status"],
               round(r["score"], 4) if "score" in r else None) for r in result["candidates"]], flush=True)


if __name__ == "__main__":
    main()
