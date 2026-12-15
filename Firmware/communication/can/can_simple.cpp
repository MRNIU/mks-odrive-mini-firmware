
#include "can_simple.hpp"

#include <odrive_main.h>
#include <functional>

// Called in the same critical section as the associated controller update.
static void record_can_setpoint(Axis& axis) {
    axis.can_.last_control_ms = HAL_GetTick();
    axis.can_.has_control = true;
    axis.watchdog_feed();
}

void Axis::CANConfig_t::notify_server() const {
    for (size_t i = 0; i < POWER_AXIS_COUNT; ++i) {
        if (this == &axes[i].config_.can && NVIC_GetEnableIRQ(CAN1_SCE_IRQn)) {
            // A PWM input can write this property from TIM5 at priority 1.
            // Pend the CAN status IRQ at priority 9 to wake the RTOS task.
            __DMB();
            NVIC_SetPendingIRQ(CAN1_SCE_IRQn);
            return;
        }
    }
}

bool CANSimple::init() {
    for (size_t i = 0; i < POWER_AXIS_COUNT; ++i) {
        if (!renew_subscription(i)) {
            return false;
        }
    }

    return true;
}

bool CANSimple::renew_subscription(size_t i) {
    const uint32_t node_id = axes[i].config_.can.node_id;
    const bool is_extended = axes[i].config_.can.is_extended;

    MsgIdFilterSpecs filter = {
        .id = {},
        .mask = (uint32_t)(0xffffffff << NUM_CMD_ID_BITS)};
    if (is_extended) {
        filter.id = (uint32_t)(node_id << NUM_CMD_ID_BITS);
    } else {
        filter.id = (uint16_t)(node_id << NUM_CMD_ID_BITS);
    }

    if (subscription_handles_[i]) {
        if (!canbus_->unsubscribe(subscription_handles_[i])) {
            return false;
        }
        subscription_handles_[i] = nullptr;
    }

    if (!canbus_->subscribe(
        filter, [](void* ctx, const can_Message_t& msg) {
            ((CANSimple*)ctx)->handle_can_message(msg);
        },
        this, &subscription_handles_[i])) {
        return false;
    }
    node_ids_[i] = node_id;
    extended_node_ids_[i] = is_extended;
    return true;
}

void CANSimple::handle_can_message(const can_Message_t& msg) {
    //     Frame
    // nodeID | CMD
    // 6 bits | 5 bits
    uint32_t nodeID = get_node_id(msg.id);

    for (size_t i = 0; i < POWER_AXIS_COUNT; ++i) {
        auto& axis = axes[i];
        if ((axis.config_.can.node_id == nodeID) && (axis.config_.can.is_extended == msg.isExt)) {
            do_command(axis, msg);
            return;
        }
    }
}

void CANSimple::do_command(Axis& axis, const can_Message_t& msg) {
    const uint32_t cmd = get_cmd_id(msg.id);
    if (!axis.config_.can.strict_watchdog) {
        axis.watchdog_feed();
    }
    switch (cmd) {
        case MSG_CO_NMT_CTRL:
            break;
        case MSG_CO_HEARTBEAT_CMD:
            break;
        case MSG_ODRIVE_HEARTBEAT:
            // We don't currently do anything to respond to ODrive heartbeat messages
            break;
        case MSG_ODRIVE_ESTOP:
            estop_callback(axis, msg);
            break;
        case MSG_GET_MOTOR_ERROR:
            if (msg.rtr || msg.len == 0)
                get_motor_error_callback(axis);
            break;
        case MSG_GET_ENCODER_ERROR:
            if (msg.rtr || msg.len == 0)
                get_encoder_error_callback(axis);
            break;
        case MSG_GET_SENSORLESS_ERROR:
            if (msg.rtr || msg.len == 0)
                get_sensorless_error_callback(axis);
            break;
        case MSG_SET_AXIS_NODE_ID:
            set_axis_nodeid_callback(axis, msg);
            break;
        case MSG_SET_AXIS_REQUESTED_STATE:
            set_axis_requested_state_callback(axis, msg);
            break;
        case MSG_SET_AXIS_STARTUP_CONFIG:
            set_axis_startup_config_callback(axis, msg);
            break;
        case MSG_GET_ENCODER_ESTIMATES:
            if (msg.rtr || msg.len == 0)
                get_encoder_estimates_callback(axis);
            break;
        case MSG_GET_ENCODER_COUNT:
            if (msg.rtr || msg.len == 0)
                get_encoder_count_callback(axis);
            break;
        case MSG_SET_INPUT_POS:
            set_input_pos_callback(axis, msg);
            break;
        case MSG_SET_INPUT_VEL:
            set_input_vel_callback(axis, msg);
            break;
        case MSG_SET_INPUT_TORQUE:
            set_input_torque_callback(axis, msg);
            break;
        case MSG_SET_CONTROLLER_MODES:
            set_controller_modes_callback(axis, msg);
            break;
        case MSG_SET_LIMITS:
            set_limits_callback(axis, msg);
            break;
        case MSG_START_ANTICOGGING:
            start_anticogging_callback(axis, msg);
            break;
        case MSG_SET_TRAJ_INERTIA:
            set_traj_inertia_callback(axis, msg);
            break;
        case MSG_SET_TRAJ_ACCEL_LIMITS:
            set_traj_accel_limits_callback(axis, msg);
            break;
        case MSG_SET_TRAJ_VEL_LIMIT:
            set_traj_vel_limit_callback(axis, msg);
            break;
        case MSG_GET_IQ:
            if (msg.rtr || msg.len == 0)
                get_iq_callback(axis);
            break;
        case MSG_GET_SENSORLESS_ESTIMATES:
            if (msg.rtr || msg.len == 0)
                get_sensorless_estimates_callback(axis);
            break;
        case MSG_RESET_ODRIVE:
            ODrive::reset_with_reason(ODrive::ResetReason::can);
            break;
        case MSG_GET_BUS_VOLTAGE_CURRENT:
            if (msg.rtr || msg.len == 0)
                get_bus_voltage_current_callback(axis);
            break;
        case MSG_CLEAR_ERRORS:
            clear_errors_callback(axis, msg);
            break;
        case MSG_SET_LINEAR_COUNT:
            set_linear_count_callback(axis, msg);
            break;
        case MSG_SET_POS_GAIN:
            set_pos_gain_callback(axis, msg);
            break;
        case MSG_SET_VEL_GAINS:
            set_vel_gains_callback(axis, msg);
            break;
        case MSG_GET_ADC_VOLTAGE:
            get_adc_voltage_callback(axis, msg);
            break;
        case MSG_GET_CONTROLLER_ERROR:
            get_controller_error_callback(axis);
            break;
        case MSG_GET_FAULT_SNAPSHOT:
            // The one-byte request and eight-byte response share an arbitration ID.
            if (!msg.rtr && msg.len == 1)
                get_fault_snapshot(axis, msg.buf[0]);
            break;
        default:
            break;
    }
}

void CANSimple::get_fault_snapshot(const Axis& axis, uint8_t page) {
    can_Message_t response{};
    response.id = (axis.config_.can.node_id << NUM_CMD_ID_BITS) | MSG_GET_FAULT_SNAPSHOT;
    response.isExt = axis.config_.can.is_extended;
    response.len = 8;
    response.buf[0] = page;
    response.buf[1] = 1; // wire format version
    const auto& fault = axis.fault_snapshot_;
    CRITICAL_SECTION() {
        response.buf[2] = fault.valid;
        response.buf[3] = fault.axis_state;
        uint32_t word;
        switch (page) {
            case 0: word = odrv.system_stats_.reset_flags; break;
            case 1: word = axis.encoder_.first_valid_sample_ms_; break;
            case 2: word = axis.first_ready_ms_; break;
            case 3: word = fault.time_ms; break;
            case 4: word = fault.axis_error; break;
            case 5: word = static_cast<uint32_t>(fault.motor_error); break;
            case 6: word = static_cast<uint32_t>(fault.motor_error >> 32); break;
            case 7: word = fault.encoder_error; break;
            case 8: word = fault.controller_error; break;
            case 9: word = fault.system_error; break;
            case 10: std::memcpy(&word, &fault.vbus_voltage, sizeof(word)); break;
            case 11: word = fault.can_control_age_ms; break;
            case 12: word = fault.sensorless_error; break;
            case 13: word = odrv.system_stats_.software_reset_reason; break;
            default: return;
        }
        can_setSignal(response, word, 32, 32, true);
    }
    canbus_->send_message(response);
}

void CANSimple::nmt_callback(const Axis& axis, const can_Message_t& msg) {
    // Not implemented
}

void CANSimple::estop_callback(Axis& axis, const can_Message_t& msg) {
    axis.error_ |= Axis::ERROR_ESTOP_REQUESTED;
}

bool CANSimple::get_motor_error_callback(const Axis& axis) {
    can_Message_t txmsg;
    txmsg.id = axis.config_.can.node_id << NUM_CMD_ID_BITS;
    txmsg.id += MSG_GET_MOTOR_ERROR;  // heartbeat ID
    txmsg.isExt = axis.config_.can.is_extended;
    txmsg.len = 8;

    can_setSignal(txmsg, axis.motor_.error_, 0, 64, true);

    return canbus_->send_message(txmsg);
}

bool CANSimple::get_encoder_error_callback(const Axis& axis) {
    can_Message_t txmsg;
    txmsg.id = axis.config_.can.node_id << NUM_CMD_ID_BITS;
    txmsg.id += MSG_GET_ENCODER_ERROR;  // heartbeat ID
    txmsg.isExt = axis.config_.can.is_extended;
    txmsg.len = 8;

    can_setSignal(txmsg, axis.encoder_.error_, 0, 32, true);

    return canbus_->send_message(txmsg);
}

bool CANSimple::get_sensorless_error_callback(const Axis& axis) {
    can_Message_t txmsg;
    txmsg.id = axis.config_.can.node_id << NUM_CMD_ID_BITS;
    txmsg.id += MSG_GET_SENSORLESS_ERROR;  // heartbeat ID
    txmsg.isExt = axis.config_.can.is_extended;
    txmsg.len = 8;

    can_setSignal(txmsg, axis.sensorless_estimator_.error_, 0, 32, true);

    return canbus_->send_message(txmsg);
}

bool CANSimple::get_controller_error_callback(const Axis& axis) {
    can_Message_t txmsg;
    txmsg.id = axis.config_.can.node_id << NUM_CMD_ID_BITS;
    txmsg.id += MSG_GET_CONTROLLER_ERROR;  // heartbeat ID
    txmsg.isExt = axis.config_.can.is_extended;
    txmsg.len = 8;

    can_setSignal(txmsg, axis.controller_.error_, 0, 32, true);

    return canbus_->send_message(txmsg);
}

void CANSimple::set_axis_nodeid_callback(Axis& axis, const can_Message_t& msg) {
    axis.config_.can.set_node_id(can_getSignal<uint32_t>(msg, 0, 32, true));
}

void CANSimple::set_axis_requested_state_callback(Axis& axis, const can_Message_t& msg) {
    if (!can_has_data_payload(msg, 4)) {
        return;
    }
    auto state = static_cast<Axis::AxisState>(can_getSignal<int32_t>(msg, 0, 32, true));
    if (axis.config_.can.strict_watchdog && state == Axis::AXIS_STATE_CLOSED_LOOP_CONTROL &&
        axis.current_state_ == Axis::AXIS_STATE_CLOSED_LOOP_CONTROL) {
        return;  // Repeated state requests must not restart the motor and refresh the watchdog.
    }
    axis.requested_state_ = state;
}

void CANSimple::set_axis_startup_config_callback(Axis& axis, const can_Message_t& msg) {
    // Not Implemented
}

bool CANSimple::get_encoder_estimates_callback(const Axis& axis) {
    std::optional<float> position, velocity;
    // The control-loop IRQ resets and updates both ports. Take one snapshot
    // between iterations, then release the interrupt mask before sending.
    CRITICAL_SECTION() {
        size_t load = axis.controller_.config_.load_encoder_axis;
        bool sensorless = axis.config_.enable_sensorless_mode;
        if (axis.motor_.is_armed_ && (axis.current_state_ == Axis::AXIS_STATE_CLOSED_LOOP_CONTROL ||
                                      axis.current_state_ == Axis::AXIS_STATE_HOMING)) {
            // Configuration changes only take effect at the next hookup.
            const auto& source = axis.controller_.vel_estimate_src_;
            sensorless = source.connected_to(axis.sensorless_estimator_.vel_estimate_);
            for (load = 0; !sensorless && load < odrv.encoder_axis_count_; ++load) {
                auto& encoder = axes[load].encoder_;
                if (source.connected_to(encoder.vel_estimate_) &&
                    axis.controller_.pos_estimate_linear_src_.connected_to(encoder.pos_estimate_)) {
                    break;
                }
            }
        }
        if (sensorless) {
            position = 0.0f; // Sensorless control has no linear position.
            velocity = axis.sensorless_estimator_.vel_estimate_.present();
        } else if (load < odrv.encoder_axis_count_) {
            auto& encoder = axes[load].encoder_;
            if (encoder.spi_estimate_.available()) {
                position = encoder.pos_estimate_.present();
                velocity = encoder.vel_estimate_.present();
            }
        }
    }
    if (!position || !velocity || !std::isfinite(*position) || !std::isfinite(*velocity)) {
        // Consume this periodic slot without retrying an unavailable sample.
        // An explicit query gets no response either.
        return true;
    }

    can_Message_t txmsg;
    txmsg.id = axis.config_.can.node_id << NUM_CMD_ID_BITS;
    txmsg.id += MSG_GET_ENCODER_ESTIMATES;  // heartbeat ID
    txmsg.isExt = axis.config_.can.is_extended;
    txmsg.len = 8;

    can_setSignal<float>(txmsg, *position, 0, 32, true);
    can_setSignal<float>(txmsg, *velocity, 32, 32, true);

    return canbus_->send_message(txmsg);
}

bool CANSimple::get_sensorless_estimates_callback(const Axis& axis) {
    can_Message_t txmsg;
    txmsg.id = axis.config_.can.node_id << NUM_CMD_ID_BITS;
    txmsg.id += MSG_GET_SENSORLESS_ESTIMATES;  // heartbeat ID
    txmsg.isExt = axis.config_.can.is_extended;
    txmsg.len = 8;

    static_assert(sizeof(float) == sizeof(axis.sensorless_estimator_.pll_pos_));

    can_setSignal<float>(txmsg, axis.sensorless_estimator_.pll_pos_, 0, 32, true);
    can_setSignal<float>(txmsg, axis.sensorless_estimator_.vel_estimate_.any().value_or(0.0f), 32, 32, true);

    return canbus_->send_message(txmsg);
}

bool CANSimple::get_encoder_count_callback(const Axis& axis) {
    can_Message_t txmsg;
    txmsg.id = axis.config_.can.node_id << NUM_CMD_ID_BITS;
    txmsg.id += MSG_GET_ENCODER_COUNT;
    txmsg.isExt = axis.config_.can.is_extended;
    txmsg.len = 8;

    can_setSignal<int32_t>(txmsg, axis.encoder_.shadow_count_, 0, 32, true);
    can_setSignal<int32_t>(txmsg, axis.encoder_.count_in_cpr_, 32, 32, true);
    return canbus_->send_message(txmsg);
}

void CANSimple::set_input_pos_callback(Axis& axis, const can_Message_t& msg) {
    if (!can_has_finite_setpoint(msg, 8, 1)) {
        return;
    }
    CRITICAL_SECTION() {
        axis.controller_.set_input_pos_and_steps(can_getSignal<float>(msg, 0, 32, true));
        axis.controller_.input_vel_ = can_getSignal<int16_t>(msg, 32, 16, true, 0.001f, 0);
        axis.controller_.input_torque_ = can_getSignal<int16_t>(msg, 48, 16, true, 0.001f, 0);
        axis.controller_.input_pos_updated();
        record_can_setpoint(axis);
    }
}

void CANSimple::set_input_vel_callback(Axis& axis, const can_Message_t& msg) {
    if (!can_has_finite_setpoint(msg, 8, 2)) {
        return;
    }
    CRITICAL_SECTION() {
        axis.controller_.input_vel_ = can_getSignal<float>(msg, 0, 32, true);
        axis.controller_.input_torque_ = can_getSignal<float>(msg, 32, 32, true);
        record_can_setpoint(axis);
    }
}

void CANSimple::set_input_torque_callback(Axis& axis, const can_Message_t& msg) {
    if (!can_has_finite_setpoint(msg, 4, 1)) {
        return;
    }
    CRITICAL_SECTION() {
        axis.controller_.input_torque_ = can_getSignal<float>(msg, 0, 32, true);
        record_can_setpoint(axis);
    }
}

void CANSimple::set_controller_modes_callback(Axis& axis, const can_Message_t& msg) {
    Controller::ControlMode const mode = static_cast<Controller::ControlMode>(can_getSignal<int32_t>(msg, 0, 32, true));
    axis.controller_.config_.control_mode = static_cast<Controller::ControlMode>(mode);
    axis.controller_.config_.input_mode = static_cast<Controller::InputMode>(can_getSignal<int32_t>(msg, 32, 32, true));
    axis.controller_.control_mode_updated();
}

void CANSimple::set_limits_callback(Axis& axis, const can_Message_t& msg) {
    if (!can_has_finite_setpoint(msg, 8, 2)) {
        return;
    }
    const float velocity = can_getSignal<float>(msg, 0, 32, true);
    const float current = can_getSignal<float>(msg, 32, 32, true);
    if (velocity < 0.0f || current < 0.0f) {
        return;
    }
    // A control iteration must see either the old pair or the new pair.
    CRITICAL_SECTION() {
        axis.controller_.config_.vel_limit = velocity;
        axis.motor_.config_.current_lim = current;
    }
}

void CANSimple::start_anticogging_callback(const Axis& axis, const can_Message_t& msg) {
    axis.controller_.start_anticogging_calibration();
}

void CANSimple::set_traj_vel_limit_callback(Axis& axis, const can_Message_t& msg) {
    axis.trap_traj_.config_.vel_limit = can_getSignal<float>(msg, 0, 32, true);
}

void CANSimple::set_traj_accel_limits_callback(Axis& axis, const can_Message_t& msg) {
    axis.trap_traj_.config_.accel_limit = can_getSignal<float>(msg, 0, 32, true);
    axis.trap_traj_.config_.decel_limit = can_getSignal<float>(msg, 32, 32, true);
}

void CANSimple::set_traj_inertia_callback(Axis& axis, const can_Message_t& msg) {
    axis.controller_.config_.inertia = can_getSignal<float>(msg, 0, 32, true);
}

void CANSimple::set_linear_count_callback(Axis& axis, const can_Message_t& msg) {
    axis.encoder_.set_linear_count(can_getSignal<int32_t>(msg, 0, 32, true));
}

void CANSimple::set_pos_gain_callback(Axis& axis, const can_Message_t& msg) {
    axis.controller_.config_.pos_gain = can_getSignal<float>(msg, 0, 32, true);
}

void CANSimple::set_vel_gains_callback(Axis& axis, const can_Message_t& msg) {
    axis.controller_.config_.vel_gain = can_getSignal<float>(msg, 0, 32, true);
    axis.controller_.config_.vel_integrator_gain = can_getSignal<float>(msg, 32, 32, true);
}

bool CANSimple::get_iq_callback(const Axis& axis) {
    can_Message_t txmsg;
    txmsg.id = axis.config_.can.node_id << NUM_CMD_ID_BITS;
    txmsg.id += MSG_GET_IQ;
    txmsg.isExt = axis.config_.can.is_extended;
    txmsg.len = 8;

    std::optional<float2D> Idq_setpoint = axis.motor_.current_control_.Idq_setpoint_;
    if (!Idq_setpoint.has_value()) {
        Idq_setpoint = {0.0f, 0.0f};
    }
    
    static_assert(sizeof(float) == sizeof(Idq_setpoint->second));
    static_assert(sizeof(float) == sizeof(axis.motor_.current_control_.Iq_measured_));
    can_setSignal<float>(txmsg, Idq_setpoint->second, 0, 32, true);
    can_setSignal<float>(txmsg, axis.motor_.current_control_.Iq_measured_, 32, 32, true);

    return canbus_->send_message(txmsg);
}

bool CANSimple::get_bus_voltage_current_callback(const Axis& axis) {
    can_Message_t txmsg;

    txmsg.id = axis.config_.can.node_id << NUM_CMD_ID_BITS;
    txmsg.id += MSG_GET_BUS_VOLTAGE_CURRENT;
    txmsg.isExt = axis.config_.can.is_extended;
    txmsg.len = 8;

    static_assert(sizeof(float) == sizeof(vbus_voltage));
    static_assert(sizeof(float) == sizeof(ibus_));
    can_setSignal<float>(txmsg, vbus_voltage, 0, 32, true);
    can_setSignal<float>(txmsg, ibus_, 32, 32, true);

    return canbus_->send_message(txmsg);
}

bool CANSimple::get_adc_voltage_callback(const Axis& axis, const can_Message_t& msg) {
    can_Message_t txmsg;

    txmsg.id = axis.config_.can.node_id << NUM_CMD_ID_BITS;
    txmsg.id += MSG_GET_ADC_VOLTAGE;
    txmsg.isExt = axis.config_.can.is_extended;
    txmsg.len = 8;

    auto gpio_num = can_getSignal<uint8_t>(msg, 0, 8, true);
    if (gpio_num < GPIO_COUNT) {
        auto voltage = get_adc_voltage(get_gpio(gpio_num));
        can_setSignal<float>(txmsg, voltage, 0, 32, true);
        return canbus_->send_message(txmsg);
    } else {
        return false;
    }
}

void CANSimple::clear_errors_callback(Axis& axis, const can_Message_t& msg) {
    odrv.clear_errors();  // TODO: might want to clear axis errors only
}

uint32_t CANSimple::service_stack() {
    uint32_t nextServiceTime = UINT32_MAX;
    uint32_t now = HAL_GetTick();

    struct periodic {
        const uint32_t& rate;
        uint32_t& last_time;
        bool (CANSimple::* callback)(const Axis& axis);
    };

    for (size_t i = 0; i < POWER_AXIS_COUNT; ++i) {
        auto& axis = axes[i];
        if (!subscription_handles_[i] || axis.config_.can.node_id != node_ids_[i] ||
            axis.config_.can.is_extended != extended_node_ids_[i]) {
            if (!renew_subscription(i)) {
                nextServiceTime = std::min(nextServiceTime, uint32_t{100});
                continue;
            }
        }
        std::array<periodic, 10> periodics = {{
            {axis.config_.can.heartbeat_rate_ms, axis.can_.last_heartbeat, &CANSimple::send_heartbeat},
            {axis.config_.can.encoder_rate_ms, axis.can_.last_encoder, &CANSimple::get_encoder_estimates_callback},
            {axis.config_.can.motor_error_rate_ms, axis.can_.last_motor_error, &CANSimple::get_motor_error_callback},
            {axis.config_.can.encoder_error_rate_ms, axis.can_.last_encoder_error, &CANSimple::get_encoder_error_callback},
            {axis.config_.can.controller_error_rate_ms, axis.can_.last_controller_error, &CANSimple::get_controller_error_callback},
            {axis.config_.can.sensorless_error_rate_ms, axis.can_.last_sensorless_error, &CANSimple::get_sensorless_error_callback},
            {axis.config_.can.encoder_count_rate_ms, axis.can_.last_encoder_count, &CANSimple::get_encoder_count_callback},
            {axis.config_.can.iq_rate_ms, axis.can_.last_iq, &CANSimple::get_iq_callback},
            {axis.config_.can.sensorless_rate_ms, axis.can_.last_sensorless, &CANSimple::get_sensorless_estimates_callback},
            {axis.config_.can.bus_vi_rate_ms, axis.can_.last_bus_vi, &CANSimple::get_bus_voltage_current_callback},
        }};

        MEASURE_TIME(axis.task_times_.can_heartbeat) {
            for (auto& msg : periodics) {
                if (msg.rate > 0) {
                    if ((now - msg.last_time) >= msg.rate) {
                        if (std::invoke(msg.callback, this, axis)) {
                            msg.last_time = now;
                        }
                    }

                    int nextAxisService = msg.last_time + msg.rate - now;
                    nextServiceTime = std::min(nextServiceTime, static_cast<uint32_t>(std::max(0, nextAxisService)));
                }
            }
        }
    }

    return nextServiceTime;
}

bool CANSimple::send_heartbeat(const Axis& axis) {
    can_Message_t txmsg;
    txmsg.id = axis.config_.can.node_id << NUM_CMD_ID_BITS;
    txmsg.id += MSG_ODRIVE_HEARTBEAT;  // heartbeat ID
    txmsg.isExt = axis.config_.can.is_extended;
    txmsg.len = 8;

    can_setSignal(txmsg, axis.error_, 0, 32, true);
    can_setSignal(txmsg, uint8_t(axis.current_state_), 32, 8, true);

    // Motor flags
    uint8_t motorFlags = axis.motor_.error_ != 0;

    // Encoder flags
    uint8_t encoderFlags = axis.encoder_.error_ != 0;

    // Controller flags
    uint8_t controllerFlags =axis.controller_.error_ != 0;
    uint8_t trajDone = uint8_t(axis.controller_.trajectory_done_) << 7;
    controllerFlags |= trajDone;

    can_setSignal(txmsg, motorFlags, 40, 8, true);
    can_setSignal(txmsg, encoderFlags, 48, 8, true);
    can_setSignal(txmsg, controllerFlags, 56, 8, true);

    return canbus_->send_message(txmsg);
}
