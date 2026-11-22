#pragma once

#include <cstdint>
#include <cmath>

// Removes ADC jitter from a 0..1 control: the output holds still until the input moves more
// than kBand away, then follows it. Rescaled so 0 and 1 stay reachable.
class ControlFilter {
public:
    static constexpr float kBand = 0.004f;   // 0.4 % of travel; tune by ear

    float Process(float in) {
        if (!init_) { held_ = in; init_ = true; }
        if (in > held_ + kBand)      held_ = in - kBand;
        else if (in < held_ - kBand) held_ = in + kBand;
        float out = (held_ - kBand) / (1.0f - 2.0f * kBand);
        if (out < 0.0f) out = 0.0f;
        else if (out > 1.0f) out = 1.0f;
        return out;
    }

private:
    float held_ = 0.0f;
    bool  init_ = false;
};

// Soft takeover for a knob shared between two jobs: the value only follows the knob once the
// knob has reached it (within 0.01) or passed it since the job became active again.
class Pickup {
public:
    // value: start value. caught: follow the knob from the start (else catch it first).
    Pickup(float value, bool caught) : value_(value), caught_(caught) {}

    void  Release() { caught_ = false; armed_ = false; }   // the knob goes to the other job
    float Value() const { return value_; }

    float Process(float knob) {
        if (!caught_) {
            const bool crossed = armed_ && ((last_ <= value_ && knob >= value_) ||
                                           (last_ >= value_ && knob <= value_));
            if (crossed || fabsf(knob - value_) < 0.01f) caught_ = true;
            last_ = knob;
            armed_ = true;
        }
        if (caught_) value_ = knob;
        return value_;
    }

private:
    float value_;
    float last_ = 0.0f;
    bool  caught_;
    bool  armed_ = false;
};
