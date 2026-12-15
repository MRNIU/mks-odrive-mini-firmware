#pragma once

// Host stand-in for the hardware-facing parts used by can_simple.cpp.
// Keep the real ports, including their reset/present semantics.
#include "component.hpp"
#include "spi_estimate.hpp"
#include <array>
#include <utility>

constexpr size_t POWER_AXIS_COUNT = 1;
using float2D = std::pair<float, float>;

struct Controller {
    enum ControlMode { VELOCITY = 2 };
    enum InputMode { PASSTHROUGH = 1 };
    struct {
        uint8_t load_encoder_axis;
        float vel_limit, inertia, pos_gain, vel_gain, vel_integrator_gain;
        ControlMode control_mode;
        InputMode input_mode;
    } config_;
    InputPort<float> pos_estimate_linear_src_, vel_estimate_src_;
    float input_vel_, input_torque_;
    uint32_t error_;
    bool trajectory_done_;
    void set_input_pos_and_steps(float) {}
    void input_pos_updated() {}
    void control_mode_updated() {}
    void start_anticogging_calibration() {}
};

struct Axis {
    enum AxisState { AXIS_STATE_IDLE = 1, AXIS_STATE_CLOSED_LOOP_CONTROL = 8, AXIS_STATE_HOMING = 11 };
    enum { ERROR_ESTOP_REQUESTED = 0x4000 };
    struct CANConfig_t {
        uint32_t node_id = 1;
        bool is_extended = false, strict_watchdog = true;
        uint32_t heartbeat_rate_ms, encoder_rate_ms, motor_error_rate_ms, encoder_error_rate_ms;
        uint32_t controller_error_rate_ms, sensorless_error_rate_ms, encoder_count_rate_ms;
        uint32_t iq_rate_ms, sensorless_rate_ms, bus_vi_rate_ms;
        void notify_server() const;
        void set_node_id(uint32_t id) { node_id = id; }
    };
    struct { CANConfig_t can; bool enable_sensorless_mode; } config_;
    struct {
        uint32_t last_heartbeat, last_encoder, last_motor_error, last_encoder_error;
        uint32_t last_controller_error, last_sensorless_error, last_encoder_count;
        uint32_t last_iq, last_sensorless, last_bus_vi, last_control_ms;
        bool has_control;
    } can_;
    struct {
        OutputPort<float> pos_estimate_{0}, vel_estimate_{0};
        SpiEstimateWindow spi_estimate_;
        uint32_t error_, first_valid_sample_ms_;
        int32_t shadow_count_, count_in_cpr_;
        void set_linear_count(int32_t) {}
    } encoder_;
    struct {
        uint64_t error_;
        bool is_armed_;
        struct { float current_lim; } config_;
        struct { std::optional<float2D> Idq_setpoint_; float Iq_measured_; } current_control_;
    } motor_;
    struct {
        OutputPort<float> vel_estimate_{0};
        float pll_pos_;
        uint32_t error_;
    } sensorless;
    decltype(sensorless)& sensorless_estimator_ = sensorless;
    struct { struct { float vel_limit, accel_limit, decel_limit; } config_; } trap_traj_;
    struct {
        uint32_t valid, axis_state, time_ms, axis_error, encoder_error, controller_error;
        uint32_t system_error, can_control_age_ms, sensorless_error;
        uint64_t motor_error;
        float vbus_voltage;
    } fault_snapshot_;
    Controller controller;
    Controller& controller_ = controller;
    AxisState current_state_ = AXIS_STATE_IDLE, requested_state_ = AXIS_STATE_IDLE;
    uint32_t error_, first_ready_ms_, watchdog_feeds;
    void watchdog_feed() { ++watchdog_feeds; }
};

inline std::array<Axis, 2> axes{};
