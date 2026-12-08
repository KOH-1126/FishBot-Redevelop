#include "PidController.hpp"
#include <cassert>
#include <cmath>
#include <initializer_list>
#include <limits>

int main() {
    PidController p(100, 0, 0);
    p.setTarget(0.2f);
    assert(std::fabs(p.compute(0.05f, 0.02f) - 15) < 1e-4f);
    p.setOutputMax(10);
    assert(p.compute(0, 0.02f) == 10);
    p.setTarget(-0.2f);
    assert(p.compute(0, 0.02f) == -10);
    assert(p.compute(0, 0) == 0);
    assert(p.compute(std::numeric_limits<float>::quiet_NaN(), 0.02f) == 0);

    // Saturation must not accumulate a hidden integral that drives after release.
    PidController pi(100, 50, 0);
    pi.setOutputMax(10);
    pi.setTarget(1);
    for (int n = 0; n < 500; ++n) assert(pi.compute(0, 0.02f) == 10);
    pi.setTarget(0);
    assert(pi.compute(0, 0.02f) == 0);
    pi.setTarget(0.05f);
    assert(pi.compute(0, 0.02f) > 5);
    pi.reset();
    pi.setTarget(0);
    assert(pi.compute(0, 0.02f) == 0);

    // Target steps alone must not create a derivative kick.
    PidController d(0, 0, 1);
    d.compute(0, 0.02f);
    d.setTarget(1);
    assert(d.compute(0, 0.02f) == 0);
    assert(std::fabs(d.compute(0.1f, 0.02f) + 5) < 1e-4f);

    // Illustrative first-order plant: verify PI convergence in both directions.
    PidController controller(120, 200, 0);
    controller.setOutputMax(100);
    float velocity = 0;
    for (float target : {0.2f, -0.2f}) {
        controller.reset();
        controller.setTarget(target);
        for (int n = 0; n < 1500; ++n) {
            const float duty = controller.compute(velocity, 0.02f);
            velocity += 0.02f / 0.15f * (0.0045f * duty - velocity);
        }
        assert(std::fabs(velocity - target) < 0.001f);
    }
}
