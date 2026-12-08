#include "SpeedRamp.hpp"
#include <cassert>
#include <cmath>
#include <limits>
int main() {
    SpeedRamp ramp;
    assert(std::fabs(ramp.update(.4f,.3f,.02f)-.006f)<1e-6f);
    for (int i=1;i<67;++i) {
        float previous=ramp.value();
        float next=ramp.update(.4f,.3f,.02f);
        assert(next-previous<=.00601f);
        assert(next<=.400001f);
    }
    assert(std::fabs(ramp.value()-.4f)<1e-6f);
    for (int i=0;i<134;++i) {
        float previous=ramp.value();
        float next=ramp.update(-.4f,.3f,.02f);
        assert(previous-next<=.00601f);
        assert(next>=-.400001f);
    }
    assert(std::fabs(ramp.value()+.4f)<1e-6f);
    assert(ramp.update(.2f,0,.02f)==.2f); // Explicit step-response bypass.
    float before=ramp.value();
    assert(ramp.update(.4f,.3f,0)==before);
    assert(ramp.update(std::numeric_limits<float>::quiet_NaN(),.3f,.02f)==before);
    ramp.reset(); // Emergency stop must not wait through the ramp.
    assert(ramp.value()==0);
    ramp.reset(.1f); // Re-enable during coasting starts at measured speed.
    assert(std::fabs(ramp.update(.2f,.3f,.04f)-.112f)<1e-6f);
    // Ordinary zero command decelerates across cycles instead of jumping to zero.
    assert(std::fabs(ramp.update(0,.3f,.02f)-.106f)<1e-6f);
    for (int i=0;i<20;++i) ramp.update(0,.3f,.02f);
    assert(ramp.value()==0);
}
