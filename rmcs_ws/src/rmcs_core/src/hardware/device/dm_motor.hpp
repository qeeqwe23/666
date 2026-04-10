#pragma once

#include <algorithm>
#include <atomic>
#include <bit>
#include <bitset>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <numbers>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rmcs_executor/component.hpp>
#include <stdexcept>

#include "hardware/endian_promise.hpp"

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>

namespace rmcs_core::hardware::device {
using rmcs_executor::Component;

enum class DMMotorType : uint8_t { UNKNOWN = 0, DM8009 };

struct DMMotorConfig {
    DMMotorType motor_type;
    int encoder_zero_point; // 0~65536
    double gear_ratio;
    double reversed;
    bool multi_turn_angle_enabled;
    double iq;
    double p_max;
    double v_max;
    double kp_max;
    double kd_max;
    double t_max;

    explicit DMMotorConfig(DMMotorType motor_type) {
        this->encoder_zero_point       = 0;
        this->motor_type               = motor_type;
        this->reversed                 = 1.0;
        this->multi_turn_angle_enabled = false;
        this->gear_ratio               = 1.0;
        this->p_max                    = 0.0;
        this->v_max                    = 0.0;
        this->kp_max                   = 0.0;
        this->kd_max                   = 0.0;
        this->t_max                    = 0.0;
    }
    DMMotorConfig& set_encoder_zero_point(int value) { return encoder_zero_point = value, *this; }
    DMMotorConfig& set_gear_ratio(double value) { return gear_ratio = value, *this; }
    DMMotorConfig& reverse() { return reversed = -1.0, *this; }
    DMMotorConfig& enable_multi_turn_angle() { return multi_turn_angle_enabled = true, *this; }
    DMMotorConfig& set_p_max(double value) { return p_max = value, *this; }
    DMMotorConfig& set_v_max(double value) { return v_max = value, *this; }
    DMMotorConfig& set_kp_max(double value) { return kp_max = value, *this; }
    DMMotorConfig& set_kd_max(double value) { return kd_max = value, *this; }
    DMMotorConfig& set_t_max(double value) { return t_max = value, *this; }
};

class DMMotor {
public:
    DMMotor(
        Component& status_component, Component& command_component, const std::string& name_prefix)

    {
        encoder_zero_point_       = 0;
        last_raw_angle_           = 0;
        multi_turn_angle_enabled_ = false;

        raw_angle_to_angle_coefficient_ = angle_to_raw_angle_coefficient_ = 0.0;
        raw_current_to_torque_coefficient_ = torque_to_raw_current_coefficient_ = 0.0;

        status_component.register_output(name_prefix + "/angle", angle_, NAN);
        status_component.register_output(name_prefix + "/velocity", velocity_, NAN);
        status_component.register_output(name_prefix + "/torque", torque_, NAN);
        status_component.register_output(name_prefix + "/id", id, static_cast<uint8_t>(0));
        status_component.register_output(name_prefix + "/state", state, static_cast<uint8_t>(0));
        status_component.register_output(name_prefix + "/temperature_mos", T_mos, NAN);
        status_component.register_output(name_prefix + "/temperature_coil", T_coil, NAN);

        status_component.register_output(name_prefix + "/motor", motor_, this);

        command_component.register_input(name_prefix + "/control_torque", control_torque_, false);
    }
    DMMotor(const DMMotor&)            = delete;
    DMMotor& operator=(const DMMotor&) = delete;

    void configure(const DMMotorConfig& config) {

        switch (config.motor_type) {
        case DMMotorType::DM8009:
            VMAX = 25.0;
            TMAX = 40.0;
            break;

        default: throw std::runtime_error{"Unknown motor type"};
        }
        reverse     = config.reversed;
        gear_ratio_ = config.gear_ratio;

        encoder_zero_point_ = config.encoder_zero_point % (raw_angle_max_);
        if (encoder_zero_point_ < 0)
            encoder_zero_point_ += (raw_angle_max_);

        raw_angle_to_angle_coefficient_ =
            1.0 * reverse * 2 * std::numbers::pi / (raw_angle_max_ * gear_ratio_);
        angle_to_raw_angle_coefficient_ = 1.0 / raw_angle_to_angle_coefficient_;

        raw_velocity_to_velocity_coefficient_ =
            1.0 * (reverse * 60.0) / (2 * std::numbers::pi * gear_ratio_);
        velocity_to_raw_velocity_coefficient_ = 1.0 / raw_velocity_to_velocity_coefficient_;

        raw_current_to_torque_coefficient_ = 1.0 * config.gear_ratio;
        torque_to_raw_current_coefficient_ = 1.0 / raw_current_to_torque_coefficient_;

        multi_turn_angle_enabled_ = config.multi_turn_angle_enabled;
        angle_multi_turn_         = 0;

        if (config.p_max > 0.0)
            P_MAX = config.p_max;
        if (config.v_max > 0.0)
            V_MAX = config.v_max;
        if (config.kp_max > 0.0)
            KP_MAX = config.kp_max;
        if (config.kd_max > 0.0)
            KD_MAX = config.kd_max;
        if (config.t_max > 0.0)
            T_MAX = config.t_max;
    }

    void store_status(uint64_t can_result) {

        can_result_.store(can_result, std::memory_order::relaxed);
        has_feedback_.store(true, std::memory_order::relaxed);
    }
    void update() {
        if (!has_feedback_.load(std::memory_order_relaxed)) {
            *angle_    = NAN;
            *velocity_ = NAN;
            *torque_   = NAN;
            *T_mos     = NAN;
            *T_coil    = NAN;
            *id        = 0;
            *state     = 0;
            return;
        }

        uint64_t value = can_result_.load(std::memory_order_relaxed);

        uint8_t rx_buff[8];
        std::memcpy(rx_buff, &value, sizeof(value));
        *id            = rx_buff[0] & 0x0F;
        *state         = (rx_buff[0] >> 4) & 0x0F;
        uint16_t p_int = (rx_buff[1] << 8) | rx_buff[2];
        uint16_t v_int = (rx_buff[3] << 4) | (rx_buff[4] >> 4);
        uint16_t t_int = ((rx_buff[4] & 0xF) << 8) | rx_buff[5];
        // DM MIT feedback position is already encoded over [-P_MAX, P_MAX].
        // Do not treat it as a raw encoder count or apply zero-point remapping here.
        *angle_    = uint_to_double(p_int, -P_MAX, P_MAX, 16);
        *velocity_ = uint_to_double(v_int, -VMAX, VMAX, 12);
        *torque_   = uint_to_double(t_int, -TMAX, TMAX, 12);

        *T_mos  = (double)(rx_buff[6]);
        *T_coil = (double)(rx_buff[7]);
    }

    uint64_t generate_torque_command() {
        uint64_t result;
        double torque = control_torque_.ready() ? *control_torque_ : 0.0;
        if (std::isnan(torque)) {
            torque = 0.0;
        }
        torque           = std::clamp(torque, -TMAX, TMAX);
        uint16_t tor_tmp = double_to_uint(torque, -TMAX, TMAX, 12);
        uint8_t tx_buff[8] = {0, 0, 0, 0, 0, 0, 0, 0};
        tx_buff[6]         = ((0 & 0xf) << 4) | (tor_tmp >> 8);
        tx_buff[7]         = tor_tmp;
        std::copy(tx_buff, tx_buff + 8, reinterpret_cast<uint8_t*>(&result));
        return result;
    }

    uint64_t generate_mit_command(double pos, double vel, double kp, double kd, double tor) {
        if (P_MAX <= 0.0 || V_MAX <= 0.0 || T_MAX <= 0.0 || KP_MAX <= 0.0 || KD_MAX <= 0.0)
            throw std::runtime_error{"MIT control range is not configured"};
        uint16_t pos_tmp = double_to_uint(pos, -P_MAX, P_MAX, 16);
        uint16_t vel_tmp = double_to_uint(vel, -V_MAX, V_MAX, 12);
        uint16_t tor_tmp = double_to_uint(tor, -T_MAX, T_MAX, 12);
        uint16_t kp_tmp  = double_to_uint(kp, 0, KP_MAX, 12);
        uint16_t kd_tmp  = double_to_uint(kd, 0, KD_MAX, 12);

        uint8_t tx_buff[8] = {0};
        tx_buff[0]         = (pos_tmp >> 8);
        tx_buff[1]         = pos_tmp;
        tx_buff[2]         = (vel_tmp >> 4);
        tx_buff[3]         = ((vel_tmp & 0xF) << 4) | (kp_tmp >> 8);
        tx_buff[4]         = kp_tmp;
        tx_buff[5]         = (kd_tmp >> 4);
        tx_buff[6]         = ((kd_tmp & 0xF) << 4) | (tor_tmp >> 8);
        tx_buff[7]         = tor_tmp;
        return std::bit_cast<uint64_t>(tx_buff);
    }

    void set_mit_limits(double p_max, double v_max, double kp_max, double kd_max, double t_max) {
        if (p_max > 0.0)
            P_MAX = p_max;
        if (v_max > 0.0)
            V_MAX = v_max;
        if (kp_max > 0.0)
            KP_MAX = kp_max;
        if (kd_max > 0.0)
            KD_MAX = kd_max;
        if (t_max > 0.0)
            T_MAX = t_max;
    }

    static uint64_t dm_enable_command() { return std::bit_cast<uint64_t>(DM_ENABLE); }
    static uint64_t dm_close_command() { return std::bit_cast<uint64_t>(DM_CLOSE); }
    static uint64_t dm_clear_error_command() { return std::bit_cast<uint64_t>(DM_CLEAR_ERROR); }

    double get_angle() { return *angle_; }
    double get_velocity() { return *velocity_; }
    double get_torque() { return *torque_; }
    double get_state() { return *state; }
    bool has_feedback() const { return has_feedback_.load(std::memory_order::relaxed); }
    double get_T_coil() { return *T_coil; }

private:
    std::atomic<uint64_t> can_result_ = 0;
    std::atomic_bool has_feedback_{false};

    static double uint_to_double(int x_int, double x_min, double x_max, int bits) {
        double span   = x_max - x_min;
        double offset = x_min;
        return ((double)x_int) * span / ((double)((1 << bits) - 1)) + offset;
    }
    static int double_to_uint(double x_double, double x_min, double x_max, int bits) {
        double span   = x_max - x_min;
        double offset = x_min;
        return (int)((x_double - offset) * ((double)((1 << bits) - 1)) / span);
    }

    int last_raw_angle_;

    double reverse     = 1.0;
    double gear_ratio_ = 1.0;

    int encoder_zero_point_;
    bool multi_turn_angle_enabled_;
    int64_t angle_multi_turn_;

    double raw_angle_to_angle_coefficient_, angle_to_raw_angle_coefficient_;
    double raw_velocity_to_velocity_coefficient_, velocity_to_raw_velocity_coefficient_;
    double raw_current_to_torque_coefficient_, torque_to_raw_current_coefficient_;

    double VMAX, TMAX;
    double P_MAX{0.0}, V_MAX{0.0}, KP_MAX{0.0}, KD_MAX{0.0}, T_MAX{0.0};
    static constexpr uint8_t DM_ENABLE[8]      = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
    static constexpr uint8_t DM_CLOSE[8]       = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
    static constexpr uint8_t DM_CLEAR_ERROR[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};

    static constexpr uint16_t raw_angle_max_ = 65535;
    Component::OutputInterface<uint8_t> id;
    Component::OutputInterface<uint8_t> state;
    Component::OutputInterface<double> angle_;
    Component::OutputInterface<double> velocity_;
    Component::OutputInterface<double> torque_;
    Component::OutputInterface<double> T_mos;
    Component::OutputInterface<double> T_coil;

    Component::OutputInterface<DMMotor*> motor_;

    Component::InputInterface<double> control_torque_;
};

} // namespace rmcs_core::hardware::device
