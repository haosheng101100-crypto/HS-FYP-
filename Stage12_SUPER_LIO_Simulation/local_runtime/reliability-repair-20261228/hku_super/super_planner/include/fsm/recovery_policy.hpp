#pragma once

#include <algorithm>
#include <cmath>

namespace fsm {
    enum class RecoveryState { PLANNING, TRACKING, HOLDING_REPLAN, UNSAFE_STOP, REPLAN_TIMEOUT };

    inline bool terminalRecoveryState(RecoveryState state) {
        return state == RecoveryState::UNSAFE_STOP || state == RecoveryState::REPLAN_TIMEOUT;
    }

    inline RecoveryState recoveryTransition(RecoveryState current, RecoveryState next) {
        return terminalRecoveryState(current) ? current : next;
    }

    inline const char *recoveryStateName(RecoveryState state) {
        switch (state) {
            case RecoveryState::PLANNING: return "PLANNING";
            case RecoveryState::TRACKING: return "TRACKING";
            case RecoveryState::HOLDING_REPLAN: return "HOLDING_REPLAN";
            case RecoveryState::UNSAFE_STOP: return "UNSAFE_STOP";
            case RecoveryState::REPLAN_TIMEOUT: return "REPLAN_TIMEOUT";
        }
        return "UNSAFE_STOP";
    }

    inline RecoveryState brakeDisposition(bool verified) {
        return verified ? RecoveryState::HOLDING_REPLAN : RecoveryState::UNSAFE_STOP;
    }

    class RestRetryGate {
        double started_{-1.0};
        double next_attempt_{-1.0};
    public:
        void reset() { started_ = next_attempt_ = -1.0; }
        void onWaitForGoal() { reset(); }
        bool allow(double now, double rate) {
            if (started_ < 0.0) started_ = now;
            if (now < next_attempt_) return false;
            next_attempt_ = now + 1.0 / std::max(1.0, std::isfinite(rate) ? rate : 1.0);
            return true;
        }
        bool expired(double now) const { return started_ >= 0.0 && now - started_ >= 8.0; }
    };
}
