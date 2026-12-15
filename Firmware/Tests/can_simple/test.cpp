#include "can_simple.hpp"
#include "odrive_main.h"
#include <vector>

struct Bus : CanBusBase {
    std::vector<can_Message_t> sent;
    CanSubscription subscription;
    on_can_message_cb_t receive;
    void* context;
    bool subscribe(const MsgIdFilterSpecs&, on_can_message_cb_t cb, void* ctx,
                   CanSubscription** handle) override {
        receive = cb;
        context = ctx;
        *handle = &subscription;
        return true;
    }
    bool unsubscribe(CanSubscription*) override { return true; }
    bool send_message(const can_Message_t& msg) override {
        assert(!critical_depth);
        sent.push_back(msg);
        return true;
    }
};

static void test_estimates() {
    Bus bus;
    CANSimple server(&bus);
    auto& axis = axes[0];
    axis.config_.can.encoder_rate_ms = 10;
    assert(server.init());

    // A skipped periodic sample must consume its slot, even if no frame was queued.
    auto check = [&](std::optional<float2D> expected) {
        now_ms += 10;
        assert(server.service_stack() == 10);
        assert(bus.sent.size() == (expected ? 1u : 0u));
        can_Message_t rtr;
        rtr.id = 0x029;
        rtr.rtr = true;
        bus.receive(bus.context, rtr);
        assert(bus.sent.size() == (expected ? 2u : 0u));
        for (const auto& msg : bus.sent) {
            assert(msg.id == 0x029 && !msg.isExt && !msg.rtr && msg.len == 8);
            float values[2];
            std::memcpy(values, msg.buf, 8);
            assert(values[0] == expected->first && values[1] == expected->second);
        }
        bus.sent.clear();
    };

    auto& encoder = axis.encoder_;
    check(std::nullopt); // no estimate yet
    constexpr float period = 1.0f / 8000;
    auto& spi = encoder.spi_estimate_;
    // The PLL can publish finite values before the first SPI angle arrives.
    spi.update(false, 1000, period);
    encoder.pos_estimate_ = 0;
    encoder.vel_estimate_ = 0;
    check(std::nullopt);
    // A quarter-turn initial angle produces a finite but spurious velocity.
    encoder.pos_estimate_ = 0.0625f;
    encoder.vel_estimate_ = 31.25f;
    for (int i = 1; i < 160; ++i) {
        spi.update(true, 1000, period);
        check(std::nullopt);
    }
    spi.update(false, 1000, period); // a held angle cannot complete the window
    check(std::nullopt);
    spi.update(true, 1000, period);
    encoder.pos_estimate_ = 0;
    encoder.vel_estimate_ = 0;
    check(float2D{0, 0}); // an actual angle of zero is valid
    encoder.pos_estimate_ = 2;
    encoder.vel_estimate_ = 3;
    check(float2D{2, 3}); // Idle before the first closed loop
    for (float bad : {NAN, INFINITY, 0.0f, -1000.0f, 4000.0f}) {
        spi.update(true, bad, period);
        check(std::nullopt);
    }
    // Changing the bandwidth must not credit earlier samples at the new rate.
    for (int i = 0; i < 80; ++i) spi.update(true, 100, period);
    spi.update(true, 2000, period);
    check(std::nullopt);
    for (int i = 0; i < 79; ++i) spi.update(true, 2000, period);
    check(float2D{2, 3});

    auto& load = axes[1].encoder_;
    load.pos_estimate_ = 4;
    load.vel_estimate_ = -5;
    axis.controller_.config_.load_encoder_axis = 1;
    check(std::nullopt); // axis1 sampling disabled
    odrv.encoder_axis_count_ = 2;
    check(float2D{4, -5}); // incremental feedback has no SPI warm-up
    auto& load_spi = load.spi_estimate_;
    for (int i = 1; i < 320; ++i) load_spi.update(true, 500, period);
    check(std::nullopt);
    load_spi.update(true, 500, period);
    check(float2D{4, -5});
    load_spi.update(false, 500, period);
    load.vel_estimate_ = 0; // a fresh PLL output based on a held angle
    check(std::nullopt);
    load_spi.update(true, 500, period);
    load.vel_estimate_ = -5;
    spi.update(false, 1000, period);
    check(float2D{4, -5}); // a miss on the unselected motor encoder is unrelated

    axis.current_state_ = Axis::AXIS_STATE_CLOSED_LOOP_CONTROL;
    axis.motor_.is_armed_ = true;
    axis.controller_.pos_estimate_linear_src_.connect_to(&load.pos_estimate_);
    axis.controller_.vel_estimate_src_.connect_to(&load.vel_estimate_);
    axis.controller_.config_.load_encoder_axis = 0; // pending configuration change
    check(float2D{4, -5});
    load_spi.reset(); // communication fault, then a new angle
    load_spi.update(true, 500, period);
    check(std::nullopt);
    for (int i = 1; i < 320; ++i) load_spi.update(true, 500, period);
    check(float2D{4, -5});
    axis.controller_.pos_estimate_linear_src_.connect_to(&encoder.pos_estimate_);
    check(std::nullopt); // never mix two different encoders
    axis.controller_.pos_estimate_linear_src_.connect_to(&load.pos_estimate_);
    spi.update(true, 1000, period);
    load_spi.update(false, 500, period);
    check(std::nullopt); // still wired to the missing load encoder
    load_spi.update(true, 500, period);
    check(float2D{4, -5});
    for (int i = 0; i < 320; ++i) { // 40 ms without a new estimate at 8 kHz
        load.pos_estimate_.reset();
        load.vel_estimate_.reset();
    }
    check(std::nullopt);
    axis.current_state_ = Axis::AXIS_STATE_HOMING;
    load.pos_estimate_ = 6;
    check(std::nullopt); // no velocity for this iteration
    load.vel_estimate_ = 0;
    check(float2D{6, 0}); // a measured zero is still valid
    load_spi.update(false, 500, period);
    check(std::nullopt);
    load_spi.update(true, 500, period);
    load.pos_estimate_ = NAN;
    check(std::nullopt);
    load.pos_estimate_ = 7;
    load.vel_estimate_ = INFINITY;
    check(std::nullopt);

    axis.motor_.is_armed_ = false;
    axis.current_state_ = Axis::AXIS_STATE_IDLE;
    check(float2D{2, 3});
    axis.controller_.config_.load_encoder_axis = 255;
    check(std::nullopt);
    axis.config_.enable_sensorless_mode = true;
    spi.update(false, 1000, period);
    load_spi.update(false, 500, period);
    axis.sensorless_estimator_.vel_estimate_ = 8;
    check(float2D{0, 8});
    axis.current_state_ = Axis::AXIS_STATE_CLOSED_LOOP_CONTROL;
    axis.motor_.is_armed_ = true;
    axis.controller_.pos_estimate_linear_src_.disconnect();
    axis.controller_.vel_estimate_src_.connect_to(&axis.sensorless_estimator_.vel_estimate_);
    axis.config_.enable_sensorless_mode = false; // still connected until the next hookup
    check(float2D{0, 8});
    axis.sensorless_estimator_.vel_estimate_.reset();
    check(std::nullopt);
}

static void test_limits() {
    Bus bus;
    CANSimple server(&bus);
    auto& axis = axes[0];
    assert(server.init());
    auto& velocity = axis.controller_.config_.vel_limit;
    auto& current = axis.motor_.config_.current_lim;
    velocity = 1;
    current = 64;
    auto send = [&](float v, float a, uint8_t len = 8, bool rtr = false) {
        can_Message_t msg;
        msg.id = 0x02f;
        msg.len = len;
        msg.rtr = rtr;
        std::memcpy(msg.buf, &v, 4);
        std::memcpy(msg.buf + 4, &a, 4);
        bus.receive(bus.context, msg);
        assert(!axis.watchdog_feeds && !axis.can_.has_control);
    };

    send(2.5f, 12);
    assert(velocity == 2.5f && current == 12);
    auto unchanged = [&]() { assert(velocity == 2.5f && current == 12); };
    send(1, 0, 4); // legacy velocity-only payload, zero-filled receive buffer
    unchanged();
    for (uint8_t len = 0; len <= 9; ++len) {
        if (len != 8) {
            send(3, 4, len);
            unchanged();
        }
    }
    send(3, 4, 8, true);
    unchanged();
    for (float bad : {NAN, INFINITY, -INFINITY, -1.0f}) {
        send(bad, 4);
        unchanged();
        send(3, bad);
        unchanged();
    }
    send(0, 0);
    assert(velocity == 0 && current == 0);
}

int main() {
    test_estimates();
    test_limits();
}
