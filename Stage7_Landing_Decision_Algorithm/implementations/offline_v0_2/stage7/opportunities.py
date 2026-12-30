"""Offline landing opportunity comparison using the Stage 6 release source."""

from dataclasses import asdict, dataclass, field, replace
from itertools import product
import json
import math

import numpy as np

from landing.contact_geometry import AirframeGeometry, evaluate_airframe
from landing.planar_landing import PlanarDesign, capture_window
from landing.receding_landing import BezierLandingPlanner, FlightState, LandingPlan, PlannerLimits, PlatformState
from landing.swept_envelope import SweptEnvelope
from stage6.deck import DeckGeometry, body_to_deck
from stage6.model import MODES


@dataclass(frozen=True)
class SearchConfig:
    execution_lead_s: float = .04   # Stage 6 native configuration
    measurement_age_s: float = .12
    sampler_age_s: float = .4
    particles_per_mode: int = 12
    time_weight: float = .5         # Stage 5 search coefficients
    shift_weight: float = 2.
    velocity_reserve_m_s: float = 0.  # Offline nominal tracking; supply from data before runtime integration

    def __post_init__(self):
        for name, value in asdict(self).items():
            if not math.isfinite(value) or value < 0:
                raise ValueError(f"Expected finite nonnegative {name}")
        if type(self.particles_per_mode) is not int or self.particles_per_mode == 0:
            raise ValueError("Each mode must have a positive integer path count")


def build_planner(root):
    """Use the published four-wheel geometry and original trajectory limits."""
    profile = root / "config/airframes/iris_fixed_gimbal_sim.json"
    native = json.loads((root / "config/experiments/stage6_four_wheel.json").read_text())
    geometry = AirframeGeometry.load(profile)
    offset = json.loads(profile.read_text())["nominal_com_in_body_m"]
    limits = PlannerLimits(**native["planner_limits"])
    envelope = SweptEnvelope.load(root / native["envelope_profile"])
    deck = DeckGeometry((.6786706955992161, 0.), tuple(native["deck_half_extents"]))
    return BezierLandingPlanner(geometry, offset, limits, envelope), PlanarDesign(**native["planar_landing"]), deck


@dataclass
class SamplePaths:
    times: np.ndarray
    labels: list
    position: np.ndarray
    velocity: np.ndarray
    yaw: np.ndarray
    yaw_rate: np.ndarray
    _deck_cache: dict = field(default_factory=dict, init=False, repr=False)

    def decks(self, at, nominal):
        """Interpolate between sampled knots; never extend the packet."""
        if not self.times[0] - 1e-8 <= at <= self.times[-1] + 1e-8:
            raise ValueError("Time outside sampled trajectory")
        key = (float(at), nominal.position[2], tuple(nominal.half_extents))
        if key in self._deck_cache:
            yield from self._deck_cache[key]
            return
        hi = int(np.clip(np.searchsorted(self.times, at), 1, len(self.times) - 1))
        lo = hi - 1
        weight = float(np.clip((at - self.times[lo]) / (self.times[hi] - self.times[lo]), 0., 1.))
        decks = []
        for index in range(len(self.labels)):
            def interp(data):
                return (1. - weight) * data[index, lo] + weight * data[index, hi]

            decks.append((self.labels[index], PlatformState(
                at, (*interp(self.position), nominal.position[2]), (*interp(self.velocity), 0.),
                (0., 0., 0.), interp(self.yaw), interp(self.yaw_rate), nominal.half_extents
            ).deck()))
        if len(self._deck_cache) >= 256:
            self._deck_cache.clear()
        self._deck_cache[key] = tuple(decks)
        yield from decks


def read_paths(packet, now, geometry, config):
    if packet.get("status") != "ready":
        return None, "FORECAST_NOT_READY"
    try:
        issue = float(packet["issued_at"])
        estimate = float(packet["estimate_time"])
        observed = float(packet["latest_observation_stamp"])
        grid = np.asarray(packet["horizons_s"], dtype=float)
        if not all(math.isfinite(x) for x in (issue, estimate, observed)):
            return None, "FORECAST_CLOCK_MISMATCH"
        if not math.isclose(issue, estimate, rel_tol=0., abs_tol=1e-8) or observed > issue + 1e-8 or issue > now + 1e-8:
            return None, "FORECAST_CLOCK_MISMATCH"
        if now - issue > config.sampler_age_s + 1e-8 or now - observed > config.measurement_age_s + 1e-8:
            return None, "FORECAST_STALE"
        if grid.ndim != 1 or not grid.size or not np.isfinite(grid).all() or grid[0] <= 0 or np.any(np.diff(grid) <= 0):
            return None, "FORECAST_INVALID_GRID"
        models = packet["models"]
        if sorted(m["name"] for m in models) != sorted(m.name for m in MODES):
            return None, "FORECAST_INCOMPLETE"
        labels, states = [], []
        for mode in models:
            if not math.isclose(float(mode["state_time"]), issue, rel_tol=0., abs_tol=1e-8):
                return None, "FORECAST_CLOCK_MISMATCH"
            paths = mode["trajectories"]
            if len(paths) != config.particles_per_mode or len(paths) != mode["requested"]:
                return None, "FORECAST_INCOMPLETE"
            for index, path in enumerate(paths):
                curve = np.asarray([path["initial_state"], *path["states"]], dtype=float)
                if curve.shape != (len(grid) + 1, 8) or not np.isfinite(curve).all():
                    return None, "FORECAST_INVALID_PATH"
                labels.append(f"{mode['name']}:{index}")
                states.append(curve)
        values = body_to_deck(np.asarray(states), geometry)
        return SamplePaths(issue + np.r_[0., grid], labels,
                           np.asarray(values["position_xy"]), np.asarray(values["velocity_xy"]),
                           np.unwrap(values["yaw"], axis=1), np.asarray(values["yaw_rate"])), None
    except (KeyError, TypeError, ValueError, OverflowError):
        return None, "FORECAST_INVALID_PACKET"


def coast(state, wait_s, planner):
    """Continue the measured horizontal acceleration for a short preparation."""
    if not math.isfinite(wait_s) or wait_s <= 0:
        raise ValueError("Preparation duration must be finite and positive")
    if abs(state.velocity[2]) > 1e-8 or abs(state.acceleration[2]) > 1e-8:
        return None
    limits = planner.limits
    position = np.asarray(state.position)
    velocity = np.asarray(state.velocity)
    acceleration = np.asarray(state.acceleration)
    final_velocity = velocity + wait_s * acceleration
    force = acceleration + np.array([0., 0., 9.80665])
    if (max(np.linalg.norm(velocity), np.linalg.norm(final_velocity)) > limits.speed
            or np.linalg.norm(acceleration) > limits.acceleration
            or np.linalg.norm(acceleration[:2]) > math.tan(limits.tilt_rad)*force[2]
            or np.linalg.norm(force) > limits.maximum_specific_force
            or force[2] < limits.minimum_vertical_specific_force):
        return None
    index = np.arange(8)[:, None]
    control = (position + wait_s*index/7*velocity
               + .5*wait_s**2*index*(index-1)/42*acceleration)
    return LandingPlan(state.stamp, wait_s, control[None], tuple(control[-1]),
                       tuple(final_velocity), planner.offset, 0.)


def reference_data(segment):
    return {"start_s": segment.start, "duration_s": segment.duration,
            "com_bezier_points_world_m": segment.points.tolist()}


def sample_audit(planner, preparation, plan, paths, nominal, half_window, speed_reserve):
    limits = planner.limits
    departure = preparation.start if preparation else plan.start
    end = plan.arrival
    terminal = plan.motion(plan.duration)
    early = end - half_window
    if early < departure:
        raise ValueError("Contact window begins before candidate starts")
    grid = paths.times[(paths.times >= departure) & (paths.times <= end + half_window)]
    times = np.unique(np.r_[grid, departure, plan.start, end - .16, early, end, end + half_window])
    times = times[times >= departure]
    minima = {}
    terminal_minima = {}
    thresholds = {"footprint": limits.tolerance, "plane_clearance": limits.tolerance,
                  "tangential_speed": 1e-6, "closing_speed": limits.tolerance}

    def observe(kind, margin, branch, at, terminal=False):
        detail = {"margin": float(margin), "branch": branch, "time_s": float(at)}
        for results in (minima, terminal_minima) if terminal else (minima,):
            if kind not in results or margin < results[kind]["margin"]:
                results[kind] = detail

    def check(motion, at, *, contact_hypothesis=False):
        for branch, deck in paths.decks(at, nominal):
            feet = evaluate_airframe(planner.geometry, motion, deck)
            gap = min(f.clearance_m for f in feet)
            if not contact_hypothesis:
                observe("plane_clearance", gap, branch, at)
            if gap <= .1 or contact_hypothesis:
                footprint = min(planner.envelope.clearance(motion, deck),
                                *(min(f.whole_cylinder_footprint_margins_m) for f in feet))
                observe("footprint", footprint - limits.margin - limits.position_reserve, branch, at, contact_hypothesis)
            if at >= end - .16 or contact_hypothesis:
                tangent = max(f.tangential_speed_upper_bound_m_s for f in feet)
                observe("tangential_speed", .05 - speed_reserve - tangent, branch, at, contact_hypothesis)
            if contact_hypothesis:
                for foot in feet:
                    closing = min(foot.closing_speed_m_s - .5 * limits.contact_speed,
                                  1.5 * limits.contact_speed - foot.closing_speed_upper_bound_m_s)
                    observe("closing_speed", closing, branch, at, True)

    for at in times:
        if at <= end + 1e-8:
            segment = preparation if preparation and at < plan.start else plan
            elapsed = float(np.clip(at - segment.start, 0., segment.duration))
            check(segment.motion(elapsed), float(at))
        if at >= early - 1e-8:
            # Test one terminal state across a contact timing offset. Move its XY
            # center with its own terminal velocity, independent of the deck branch.
            x, y, z = terminal.pose.position_world_m
            vx, vy, _ = terminal.velocity_at_origin_world_m_s
            offset = at - end
            pose = replace(terminal.pose, position_world_m=(x + vx * offset, y + vy * offset, z))
            check(replace(terminal, pose=pose), float(at), contact_hypothesis=True)
    failures = sorted(name for name, data in minima.items() if data["margin"] < -thresholds[name])
    return {"sample_count": len(paths.labels), "time_count": len(times), "minima": minima,
            "terminal_minima": terminal_minima, "tolerances": thresholds,
            "failures": failures, "terminal_window_s": [early, end + half_window]}


def compare(planner, design, geometry, packet, nominal, state, waits, descents, *,
            config=SearchConfig(), previous_contact_s=None, remaining_s=40., refine=False):
    """Rank screened finite candidates. The result is an offline suggestion."""
    now = state.stamp
    if not math.isclose(nominal.stamp, now, rel_tol=0., abs_tol=1e-8):
        raise ValueError("Nominal reference must be evaluated at the decision time")
    if nominal.half_extents != geometry.half_extents or geometry.mount_yaw != 0.:
        raise ValueError("Use the common declared deck geometry")
    if previous_contact_s is not None and not math.isfinite(previous_contact_s):
        raise ValueError("Finite previous contact time required")
    if not math.isfinite(remaining_s) or remaining_s < 0:
        raise ValueError("Nonnegative finite remaining task time required")
    paths, unavailable = read_paths(packet, now, geometry, config)
    candidates = []
    for wait_s, descent_s in product(sorted(set(waits)), sorted(set(descents))):
        elapsed = wait_s + descent_s
        start = now + wait_s
        end = now + elapsed
        row = {"wait_s": wait_s, "descent_s": descent_s, "descent_at_s": start, "contact_at_s": end}
        candidates.append(row)
        if not all(math.isfinite(x) for x in (wait_s, descent_s)) or wait_s < 0. or descent_s < .2:
            row["status"] = "INVALID_CANDIDATE_TIME"
            continue
        if unavailable:
            row["status"] = unavailable
            continue
        latest = end + design.capture_half_window_s + config.execution_lead_s
        if latest > paths.times[-1] + 1e-8:
            row["status"] = "FORECAST_WINDOW_EXCEEDED"
            continue
        if latest > now + remaining_s + 1e-8:
            row["status"] = "TASK_BUDGET_EXCEEDED"
            continue
        capture = capture_window(nominal, elapsed, design)
        row["nominal_capture"] = capture
        if not capture["passed"] or capture["conditional"]:
            row["status"] = "LEGACY_CAPTURE_GATE_REJECTED"
            continue
        preparation = coast(state, wait_s, planner) if wait_s else None
        if wait_s and preparation is None:
            row["status"] = "PREPARATION_ENTRY_UNSUPPORTED"
            continue
        initial = state
        if preparation:
            future = preparation.at(wait_s)
            initial = FlightState(start, tuple(future["position"]), tuple(future["velocity"]),
                                  tuple(future["acceleration"]))
        row["state_at_descent"] = asdict(initial)
        try:
            plan, report = planner.solve(initial, nominal.predict(wait_s), start, descent_s)
        except ValueError as error:
            row.update(status="NOMINAL_PLANNER_INPUT_REJECTED", detail=str(error))
            continue
        row["nominal_status"] = report["status"]
        row["nominal_audit_passed"] = plan is not None and plan.audit["passed"]
        if not row["nominal_audit_passed"]:
            row["status"] = "NOMINAL_TRAJECTORY_REJECTED"
            continue
        row["nominal_reference"] = {
            "preparation": reference_data(preparation) if preparation else None,
            "descent": reference_data(plan),
        }
        beginning = plan.at(0.)
        join = all(np.allclose(beginning[k], getattr(initial, k), atol=planner.limits.tolerance, rtol=0.)
                   for k in ("position", "velocity", "acceleration"))
        row["nominal_join_pva_matches"] = bool(join)
        if not join:
            row["status"] = "PREPARATION_JOIN_REJECTED"
            continue
        def audit_plan(candidate_plan):
            return sample_audit(planner, preparation, candidate_plan, paths, nominal,
                                design.capture_half_window_s, config.velocity_reserve_m_s)

        audit = audit_plan(plan)
        if refine and audit["failures"]:
            from .refinement import refine_contact

            def solve_with_constraints(build):
                return planner.solve(initial, nominal.predict(wait_s), start, descent_s,
                                     terminal_constraints=build)

            updated, audit, detail = refine_contact(planner, solve_with_constraints, audit_plan,
                                                    paths, nominal, plan, audit, config.velocity_reserve_m_s)
            row["refinement"] = detail
            if updated is not None:
                plan = updated
                row["refined_reference"] = reference_data(plan)
        row["audit"] = audit
        if audit["failures"]:
            row["status"] = "SAMPLED_CONTACT_REJECTED"
            continue
        shift = 0. if previous_contact_s is None else end - previous_contact_s
        time_cost = config.time_weight * elapsed
        shift_cost = config.shift_weight * shift**2
        row.update(status="SCREENED_FEASIBLE", score=plan.cost + time_cost + shift_cost,
                   trajectory_cost=plan.cost, time_penalty=time_cost, shift_penalty=shift_cost)
    selected = min((r for r in candidates if r["status"] == "SCREENED_FEASIBLE"),
                   key=lambda r: (r["score"], r["contact_at_s"], r["wait_s"]), default=None)
    recommendation = ("NO_SCREENED_CONTACT" if selected is None
                      else "PREPARE_THEN_DESCEND" if selected["wait_s"] else "DESCEND_NOW")
    return {"decision_at_s": now, "forecast_issue_s": packet.get("issued_at"),
            "forecast_valid_until_s": float(paths.times[-1]) if paths is not None else None,
            "recommendation": recommendation, "selected": selected, "candidates": candidates,
            "runtime_authorized": False, "screening_config": asdict(config)}
