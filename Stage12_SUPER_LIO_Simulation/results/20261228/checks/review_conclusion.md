# 2026-12-28 repair review and verification

Fresh reviewer inspected all pending production changes, tests, existing plan/spec and external launcher. Two Important findings, no Critical established:

1. Rest retry deadline could survive WAIT_GOAL and abort a later goal after eight seconds idle. Fixed central WAIT_GOAL transition calling tested policy lifecycle reset. Existing terminal-state latch remains. Standalone C++ policy extended (missing API RED, GREEN); actual ROS transition wiring is additionally exercised by flights, not a full unit-level FSM lifecycle proof.
2. Progress supervision could abort requested dwell longer than12s. Fixed explicit pacer.dwelling suspension with fresh active-leg window. Real TourPacer15s dwell and stationary resumed-leg regression pass; original stationary12s and terminal latch tests remain.

Own preflight found original exact-filename4ms FCU selection would mis-pair newly versioned4ms profile with2ms FCU parameters. Narrow selector now pairs original/repair2/4 explicitly and refuses unknown configs without explicit EXTRA_PARMS. Two tests, four expected feature-missing failures RED then GREEN. No original FCU parameter values modified.

No deployed timer-path retry/status race or reverse endpoint lock order was established. Mutations share mutually-exclusive execution group; command group reads atomic status. Reviewer did not execute code; parent verification independent:76unittests passed, skip1; full makecheckPASS; ROSplanner rebuilt successfully2min29s, compiler unused-variable warnings retained. Standalone C++ recovery policyPASS.

Deferred minor: configured rates below1Hz clamped to1Hz by retry policy (current configuration10Hz). Coverage limit: standalone policy tests do not instantiate full ROS FSM/endpoint helper; visible flights provide integration evidence, not exhaustive proof. Dense-map applicability of radius0.45 explicitly unresolved because offline geometry becomes disconnected; do not generalize small-map outcome.
