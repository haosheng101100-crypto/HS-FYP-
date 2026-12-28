// Standalone production-policy behavior, no ROS graph or planner dependencies.
#include "fsm/recovery_policy.hpp"
#include <iostream>

int main() {
    int failures = 0;
    const auto check = [&](bool ok, const char *name) {
        if (!ok) { std::cerr << "FAIL: " << name << '\n'; ++failures; }
    };
    check(fsm::brakeDisposition(false) == fsm::RecoveryState::UNSAFE_STOP,
          "an unverified brake must terminate normal tracking");
    check(fsm::brakeDisposition(true) == fsm::RecoveryState::HOLDING_REPLAN,
          "a verified brake preserves the goal for recovery");
    check(fsm::recoveryTransition(fsm::RecoveryState::UNSAFE_STOP, fsm::RecoveryState::TRACKING)
              == fsm::RecoveryState::UNSAFE_STOP, "new goal cannot clear a terminal unsafe state");
    check(fsm::recoveryTransition(fsm::RecoveryState::TRACKING, fsm::RecoveryState::HOLDING_REPLAN)
              == fsm::RecoveryState::HOLDING_REPLAN, "safe recovery may retain its active goal");
    fsm::RestRetryGate retry;
    check(retry.allow(10.0, 10.0), "first rest attempt is immediate");
    check(!retry.allow(10.01, 10.0), "10ms FSM tick must not trigger another solve");
    check(retry.allow(10.11, 10.0), "the next replan period may retry the retained goal");
    check(!retry.expired(17.99), "temporary failure remains recoverable");
    check(retry.expired(18.0), "fresh held samples cannot hide eight seconds without a new plan");
    retry.reset();
    check(!retry.expired(100.0), "an accepted plan clears the rest-failure deadline");
    check(retry.allow(100.0, 10.0), "a later goal may start a new recovery cycle");
    retry.onWaitForGoal();
    check(!retry.expired(120.0), "intentional goal idle is not failed replanning time");
    check(retry.allow(120.0, 10.0), "a new goal after idle gets its own planning attempt");
    check(!retry.expired(127.99), "new goal keeps the complete retry window");
    check(retry.expired(128.0), "new failed cycle still expires after eight seconds");
    if (!failures) std::cout << "PASS recovery policy\n";
    return failures ? 1 : 0;
}
