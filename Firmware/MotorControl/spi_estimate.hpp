#pragma once

// Only SPI encoders update this window. Other encoders have no SPI holdoff.
class SpiEstimateWindow {
public:
    void reset() {
        elapsed_ = 0.0f;
        available_ = false;
    }

    void update(bool fresh, float bandwidth, float period) {
        // A step in absolute angle excites the PLL even at rest. Count only
        // fresh samples at the bandwidth used for that iteration. A single
        // miss suppresses its own estimate without losing previous progress.
        const float step = bandwidth * period;
        if (!(step > 0.0f && step < 0.5f)) { // Same upper bound as update_pll_gains().
            reset();
            return;
        }
        if (fresh && elapsed_ < settling_time) {
            elapsed_ += step;
        }
        available_ = fresh && elapsed_ >= settling_time;
    }

    bool available() const { return available_; }

private:
    // 20 PLL time constants, or 160 fresh angles at 8 kHz and 1000 rad/s.
    static constexpr float settling_time = 20.0f;
    float elapsed_ = 0.0f;
    bool available_ = true;
};
