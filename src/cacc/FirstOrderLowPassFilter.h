// First-order low-pass filter for the front vehicle's cooperative
// acceleration (ADR-WP3-003, docs/architecture/decisions.md).
//
//     alpha  = exp(-dt / tau_f)
//     a_f[k] = alpha * a_f[k-1] + (1 - alpha) * a_rx[k]
//
// Scope: the equation and its state only. The caller decides on the policies
// that are not yet approved (design doc §5.3): which time difference is dt,
// how the state is initialized, when it is reset, and what happens with
// missing, stale, duplicate or out-of-order messages. For that reason the
// filter has no default tau_f, no implicit initial value, and it rejects
// dt <= 0 instead of choosing a behaviour for it.
//
// Not integrated into the simulation yet (implementation-status §1).
#pragma once

#include <cmath>
#include <stdexcept>

namespace v2v {

class FirstOrderLowPassFilter {
public:
    // tau_f: filter time constant in seconds, from configuration; > 0, finite.
    explicit FirstOrderLowPassFilter(double tau_f)
        : tau_f_(tau_f)
    {
        if (!(tau_f > 0.0) || !std::isfinite(tau_f))
            throw std::invalid_argument("FirstOrderLowPassFilter: tau_f must be a finite value > 0 s");
    }

    double tauF() const { return tau_f_; }
    bool isInitialized() const { return initialized_; }

    // Sets the filter state a_f to the given value (m/s^2).
    void initialize(double a_f0)
    {
        if (!std::isfinite(a_f0))
            throw std::invalid_argument("FirstOrderLowPassFilter: initial value must be finite");
        state_ = a_f0;
        initialized_ = true;
    }

    // Discards the state; initialize() is required before the next update().
    void reset()
    {
        initialized_ = false;
        state_ = 0.0;
    }

    // One filter step. a_rx: received acceleration (m/s^2); dt: time since the
    // previous step (s), > 0 and finite. Returns the filtered value.
    double update(double a_rx, double dt)
    {
        if (!initialized_)
            throw std::logic_error("FirstOrderLowPassFilter: update() before initialize()");
        if (!(dt > 0.0) || !std::isfinite(dt))
            throw std::invalid_argument("FirstOrderLowPassFilter: dt must be a finite value > 0 s");
        if (!std::isfinite(a_rx))
            throw std::invalid_argument("FirstOrderLowPassFilter: input must be finite");
        const double alpha = std::exp(-dt / tau_f_);
        state_ = alpha * state_ + (1.0 - alpha) * a_rx;
        return state_;
    }

    // Last filtered value; valid only if isInitialized().
    double value() const { return state_; }

private:
    double tau_f_;
    double state_ = 0.0;
    bool initialized_ = false;
};

} // namespace v2v
