"""Add sampled terminal constraints to the existing fixed-time SOCP."""

import numpy as np


def terminal_constraints(planner, deck, time_offset, position_xy, velocity_xy, speed_reserve):
    """Linear footprint and conic foot-speed constraints for a level terminal pose.

    The Stage 5 endpoint has zero acceleration and jerk and fixed world heading.
    Use the same constant terminal XY velocity for each timing hypothesis.
    """
    import cvxpy as cp

    limits = planner.limits
    body = position_xy - np.asarray(planner.offset[:2]) + time_offset * velocity_xy
    center = np.asarray(deck.motion.pose.position_world_m[:2])
    relative_position = body - center
    deck_velocity = np.asarray(deck.motion.velocity_at_origin_world_m_s[:2])
    omega = deck.motion.angular_velocity_world_rad_s[2]
    turning = np.array(((0., -omega), (omega, 0.)))
    reserve = limits.margin + limits.position_reserve
    constraints = []
    for half, local in zip(deck.half_extents_m, ((1., 0., 0.), (0., 1., 0.))):
        axis = np.asarray(deck.motion.pose.rotate(local))
        for sign in (-1., 1.):
            direction = sign * axis
            support = max(planner.envelope.support(direction),
                          *(np.dot(leg.center_body_m[:2], direction[:2]) + leg.radius_m
                            for leg in planner.geometry.legs))
            constraints.append(direction[:2] @ relative_position <= half - reserve - support)
    for leg in planner.geometry.legs:
        foot = relative_position + np.asarray(leg.center_body_m[:2])
        relative_velocity = velocity_xy - deck_velocity - turning @ foot
        cap = .05 - speed_reserve - abs(omega) * leg.radius_m
        constraints.append(cp.norm(relative_velocity) <= cap)
    return constraints


def refine_contact(planner, solve, audit_plan, paths, nominal, plan, audit, speed_reserve):
    """Add the worst failing terminal branch/time and re-audit every branch."""
    active = {}
    attempts = []
    original = audit
    for _ in range(6):
        # The actual airborne checks may also disagree. If only those fail,
        # this terminal-state refinement has no additional terminal constraint.
        for name in ("footprint", "tangential_speed"):
            worst = audit["terminal_minima"].get(name)
            if worst and worst["margin"] < -audit["tolerances"][name]:
                key = (worst["time_s"], worst["branch"])
                if key not in active:
                    decks = dict(paths.decks(key[0], nominal))
                    active[key] = decks[key[1]]
        if not active or (attempts and len(active) == attempts[-1]["active_constraints"]):
            return None, audit, {"status": "NO_NEW_TERMINAL_CONSTRAINT", "attempts": attempts}
        end = plan.arrival

        def build(position_xy, velocity_xy):
            return [constraint for (at, _), deck in active.items()
                    for constraint in terminal_constraints(planner, deck, at - end,
                                                           position_xy, velocity_xy, speed_reserve)]

        updated, report = solve(build)
        attempts.append({"active_constraints": len(active), "solver_status": report["status"],
                         "branch_times": [{"time_s": at, "branch": branch} for at, branch in active]})
        if updated is None:
            status = ("CONSTRAINED_PLAN_INFEASIBLE" if report["status"] == "infeasible"
                      else "CONSTRAINED_PLAN_UNAVAILABLE")
            return None, audit, {"status": status, "attempts": attempts}
        audit = audit_plan(updated)
        if not audit["failures"]:
            return updated, audit, {"status": "RECOVERED", "attempts": attempts,
                                    "terminal_velocity_world_m_s": list(updated.target_velocity),
                                    "terminal_position_world_m": list(updated.target_position),
                                    "original_audit": original}
    return None, audit, {"status": "REFINEMENT_BUDGET_EXHAUSTED", "attempts": attempts}
