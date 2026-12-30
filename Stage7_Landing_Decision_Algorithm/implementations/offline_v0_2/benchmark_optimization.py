"""Repeat identical offline cases and measure repeated deck mapping."""
from pathlib import Path
from time import perf_counter
import json
import sys
from stage7.opportunities import SearchConfig, build_planner, compare, read_paths
from stage7.scenarios import forecast_case, temporary_speed_disagreement

planner, design, geometry = build_planner(Path.cwd())
packet, nominal, state = forecast_case(planner, geometry)
paths, error = read_paths(packet, state.stamp, geometry, SearchConfig())
assert error is None
duration = {}
for name, clear in (("rebuild", True), ("reuse", False)):
    begin = perf_counter()
    for _ in range(300):
        if clear:
            paths._deck_cache.clear()
        values = list(paths.decks(state.stamp+.5, nominal))
        assert len(values) == 48
    duration[name] = perf_counter()-begin
result = {"mapping_300_calls_s": duration, "cases": {}}
for name, raw, gap, descents in (("controlled_wait_window", False, .047, (.85,)),
                                ("real_stage6_lower_gap", True, .015, (.35,))):
    packet, nominal, state = forecast_case(planner, geometry, raw=raw, gap=gap)
    if not raw:
        temporary_speed_disagreement(packet)
    begin = perf_counter()
    run = compare(planner, design, geometry, packet, nominal, state,
                  (0., .15), descents, refine=True)
    run["elapsed_s"] = perf_counter()-begin
    result["cases"][name] = run
Path(sys.argv[1]).write_text(json.dumps(result, indent=2, allow_nan=False))
print(json.dumps({"mapping_300_calls_s": duration, "selected": {
    name: (run["selected"]["wait_s"], run["selected"]["descent_s"]) if run["selected"] else None
    for name, run in result["cases"].items()}}, indent=2))
