// Unit tests for src/cacc/FirstOrderLowPassFilter.h (ADR-WP3-003).
//
// The tau_f and dt values below are arbitrary test inputs used to exercise
// the equation. They are NOT project parameter values; tau_f is unresolved.
//
// Build and run: tests/unit/run_unit_tests.sh   (exit 0 = all pass)
#include "../../src/cacc/FirstOrderLowPassFilter.h"

#include <cmath>
#include <cstdio>
#include <functional>
#include <stdexcept>
#include <vector>

using v2v::FirstOrderLowPassFilter;

static int failures = 0;

static void check(bool ok, const char* what)
{
    std::printf("%s: %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) ++failures;
}

static bool near(double a, double b, double tol = 1e-12) { return std::fabs(a - b) <= tol; }

template <typename E>
static bool throws(const std::function<void()>& f)
{
    try { f(); } catch (const E&) { return true; } catch (...) { return false; }
    return false;
}

int main()
{
    // 1. One step equals the approved equation, computed independently.
    {
        const double tau = 0.7, dt = 0.1, a0 = 0.3, rx = -2.0;
        FirstOrderLowPassFilter f(tau);
        f.initialize(a0);
        const double alpha = std::exp(-dt / tau);
        check(near(f.update(rx, dt), alpha * a0 + (1 - alpha) * rx), "single step matches alpha*a_f + (1-alpha)*a_rx, alpha = exp(-dt/tau_f)");
    }

    // 2. Step response with constant dt equals the closed form u + (a0-u)*exp(-k*dt/tau).
    {
        const double tau = 0.4, dt = 0.1, a0 = 0.0, u = -8.0;
        FirstOrderLowPassFilter f(tau);
        f.initialize(a0);
        double maxErr = 0;
        for (int k = 1; k <= 100; ++k)
            maxErr = std::fmax(maxErr, std::fabs(f.update(u, dt) - (u + (a0 - u) * std::exp(-k * dt / tau))));
        check(maxErr < 1e-12, "100-step step response matches closed form (|err| < 1e-12)");
    }

    // 3. tau_f is taken from the constructor argument: different tau_f, different output.
    {
        FirstOrderLowPassFilter f1(0.2), f2(1.0);
        f1.initialize(0); f2.initialize(0);
        const double y1 = f1.update(1.0, 0.1), y2 = f2.update(1.0, 0.1);
        check(f1.tauF() == 0.2 && f2.tauF() == 1.0, "tauF() returns the configured value");
        check(near(y1, 1 - std::exp(-0.5)) && near(y2, 1 - std::exp(-0.1)) && y1 > y2, "output depends on configured tau_f as specified");
    }

    // 4. Determinism: identical input sequences give bit-identical output sequences.
    {
        const std::vector<std::pair<double, double>> in = {{0.5, 0.1}, {-1.2, 0.1}, {3.0, 0.3}, {0.0, 0.1}, {-7.9, 0.2}};
        std::vector<double> o1, o2;
        FirstOrderLowPassFilter f1(0.5), f2(0.5);
        f1.initialize(0.1); f2.initialize(0.1);
        for (auto& p : in) { o1.push_back(f1.update(p.first, p.second)); o2.push_back(f2.update(p.first, p.second)); }
        check(o1 == o2, "identical input sequences give identical outputs");
    }

    // 5. Initialization and reset.
    {
        FirstOrderLowPassFilter f(0.5);
        check(!f.isInitialized(), "new filter is not initialized");
        check(throws<std::logic_error>([&] { f.update(1.0, 0.1); }), "update() before initialize() is rejected");
        f.initialize(2.5);
        check(f.isInitialized() && f.value() == 2.5, "initialize() sets the state exactly");
        f.update(0.0, 0.1);
        f.reset();
        check(!f.isInitialized(), "reset() clears the initialized flag");
        check(throws<std::logic_error>([&] { f.update(1.0, 0.1); }), "update() after reset() requires initialize()");
        f.initialize(-1.0);
        const double alpha = std::exp(-0.1 / 0.5);
        check(near(f.update(1.0, 0.1), alpha * -1.0 + (1 - alpha) * 1.0), "after reset + initialize, no state from before the reset is used");
    }

    // 6. Constant input is a fixed point (no drift).
    {
        FirstOrderLowPassFilter f(0.3);
        f.initialize(-1.5);
        double y = 0;
        for (int k = 0; k < 1000; ++k) y = f.update(-1.5, 0.1);
        check(near(y, -1.5), "constant input equal to state stays constant (|err| <= 1e-12 after 1000 steps)");
    }

    // 7. Invalid parameters and inputs are rejected, not silently corrected.
    {
        check(throws<std::invalid_argument>([] { FirstOrderLowPassFilter f(0.0); }), "tau_f = 0 rejected");
        check(throws<std::invalid_argument>([] { FirstOrderLowPassFilter f(-0.1); }), "tau_f < 0 rejected");
        check(throws<std::invalid_argument>([] { FirstOrderLowPassFilter f(NAN); }), "tau_f = NaN rejected");
        check(throws<std::invalid_argument>([] { FirstOrderLowPassFilter f(INFINITY); }), "tau_f = inf rejected");
        FirstOrderLowPassFilter f(0.5);
        f.initialize(0.0);
        check(throws<std::invalid_argument>([&] { f.update(1.0, 0.0); }), "dt = 0 rejected");
        check(throws<std::invalid_argument>([&] { f.update(1.0, -0.1); }), "dt < 0 rejected");
        check(throws<std::invalid_argument>([&] { f.update(NAN, 0.1); }), "NaN input rejected");
        check(f.value() == 0.0, "rejected updates leave the state unchanged");
    }

    std::printf("%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
