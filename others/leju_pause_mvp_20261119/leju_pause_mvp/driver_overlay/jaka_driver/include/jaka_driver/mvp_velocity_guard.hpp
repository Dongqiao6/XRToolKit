#pragma once

#include <cmath>
#include <cstdint>

namespace leju_mvp {

class VelocityGuard {
public:
    void invalidate() { need_new_session_ = true; }
    bool rearm_required() const { return session_ != 0 && need_new_session_; }

    bool accept(std::uint64_t session, std::uint64_t sequence,
                double age_s, double x, double y, double z,
                double rx, double ry, double rz)
    {
        if (session == 0 || sequence == 0 || !std::isfinite(age_s) ||
            age_s < -0.02 || age_s > 0.10 ||
            !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
            rx != 0.0 || ry != 0.0 || rz != 0.0)
            return false;
        const bool zero = x == 0.0 && y == 0.0 && z == 0.0;
        if (session < session_)
            return false;
        if (session > session_) {
            if (!zero)
                return false;
            session_ = session;
            sequence_ = sequence;
            need_new_session_ = false;
            return true;
        }
        if (sequence <= sequence_ || (need_new_session_ && !zero))
            return false;
        sequence_ = sequence;
        return true;
    }

private:
    std::uint64_t session_{0};
    std::uint64_t sequence_{0};
    bool need_new_session_{true};
};

}  // namespace leju_mvp
