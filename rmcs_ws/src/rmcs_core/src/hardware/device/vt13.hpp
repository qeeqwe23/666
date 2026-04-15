#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

#include <atomic>
#include <bit>

#include <eigen3/Eigen/Dense>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/VT13_switch.hpp>
#include <rmcs_msgs/keyboard.hpp>
#include <rmcs_msgs/mouse.hpp>
#include <rmcs_msgs/switch.hpp>

#ifndef PACKED_STRUCT
#if defined(_MSC_VER)
#define PACKED_STRUCT(...) __pragma(pack(push, 1)) struct __VA_ARGS__ __pragma(pack(pop))
#elif defined(__GNUC__)
#define PACKED_STRUCT(...) struct __attribute__((packed)) __VA_ARGS__
#else
#define PACKED_STRUCT(...) struct __VA_ARGS__
#endif
#endif

namespace rmcs_core::hardware::device {

class Vt13 {
public:
    explicit Vt13(rmcs_executor::Component& component) {
        component.register_output(
            "/remote/joystick/right", joystick_right_output_, Eigen::Vector2d::Zero());
        component.register_output(
            "/remote/joystick/left", joystick_left_output_, Eigen::Vector2d::Zero());

        component.register_output(
            "/remote/VT13switch/state", switch_output_, rmcs_msgs::VT13Switch::UNKNOWN);
        component.register_output(
            "/remote/switch/right", switch_right_output_, rmcs_msgs::Switch::UNKNOWN);
        component.register_output(
            "/remote/switch/left", switch_left_output_, rmcs_msgs::Switch::UNKNOWN);

        component.register_output(
            "/remote/mouse/velocity", mouse_velocity_output_, Eigen::Vector2d::Zero());
        component.register_output("/remote/mouse/mouse_wheel", mouse_wheel_output_, 0.0);

        component.register_output("/remote/mouse", mouse_output_, rmcs_msgs::Mouse::zero());
        component.register_output("/remote/keyboard", keyboard_output_, rmcs_msgs::Keyboard::zero());

        component.register_output("/remote/mouse/middle", mouse_middle_output_, false);
        component.register_output("/remote/button/pause", pause_button_output_, false);
        component.register_output("/remote/button/left", button_left_output_, false);
        component.register_output("/remote/button/right", button_right_output_, false);
        component.register_output("/remote/button/trigger", trigger_output_, false);

        component.register_output("/remote/rotary_knob", rotary_knob_output_, 0.0);
        component.register_output(
            "/remote/rotary_knob_switch", rotary_knob_switch_output_, rmcs_msgs::Switch::UNKNOWN);
    }

    void store_status(const std::byte* uart_data, std::size_t uart_data_length) {
        if (uart_data_length != frame_size || !verify_frame(uart_data))
            return;

        uint64_t part1_raw{};
        std::memcpy(&part1_raw, uart_data, 8);
        uart_data += 8;
        data_part1_.store(part1_raw, std::memory_order::relaxed);

        uint16_t part2_raw{};
        std::memcpy(&part2_raw, uart_data, 2);
        uart_data += 2;
        data_part2_.store(part2_raw, std::memory_order::relaxed);

        uint64_t part3_raw{};
        std::memcpy(&part3_raw, uart_data, 7);
        uart_data += 7;
        data_part3_.store(part3_raw, std::memory_order::relaxed);

        uint32_t part4_raw{};
        std::memcpy(&part4_raw, uart_data, 4);
        data_part4_.store(part4_raw, std::memory_order::relaxed);
    }

    void update() {
        const auto part1 = std::bit_cast<Vt13DataPart1>(data_part1_.load(std::memory_order::relaxed));

        auto channel_to_double = [](int32_t value) {
            value -= 1024;
            if (-660 <= value && value <= 660)
                return value / 660.0;
            return 0.0;
        };

        joystick_right_.y = -channel_to_double(static_cast<uint16_t>(part1.joystick_channel0));
        joystick_right_.x = channel_to_double(static_cast<uint16_t>(part1.joystick_channel1));
        joystick_left_.y = -channel_to_double(static_cast<uint16_t>(part1.joystick_channel2));
        joystick_left_.x = channel_to_double(static_cast<uint16_t>(part1.joystick_channel3));

        switch_state_ = static_cast<rmcs_msgs::VT13Switch>(part1.switch_state_raw);

        pause_button_ = part1.pause_button != 0;
        button_left_  = part1.button_left != 0;

        const auto part2 = std::bit_cast<Vt13DataPart2>(data_part2_.load(std::memory_order::relaxed));
        button_right_ = part2.button_right != 0;
        rotary_knob_  = channel_to_double(part2.knob);
        trigger_      = part2.trigger != 0;

        const auto part3 = std::bit_cast<Vt13DataPart3>(data_part3_.load(std::memory_order::relaxed));
        mouse_velocity_.x = -part3.mouse_velocity_y / 32768.0;
        mouse_velocity_.y = -part3.mouse_velocity_x / 32768.0;
        mouse_wheel_      = -part3.mouse_velocity_z / 32768.0;

        mouse_.left  = part3.mouse_left != 0;
        mouse_.right = part3.mouse_right != 0;
        mouse_middle_ = part3.mouse_middle != 0;

        const auto part4 = std::bit_cast<Vt13DataPart4>(data_part4_.load(std::memory_order::relaxed));
        keyboard_ = part4.keyboard;

        *joystick_right_output_ = joystick_right();
        *joystick_left_output_  = joystick_left();

        *switch_output_       = switch_();
        *switch_right_output_ = legacy_switch();
        *switch_left_output_  = legacy_switch();

        *mouse_velocity_output_ = mouse_velocity();
        *mouse_wheel_output_    = mouse_wheel();

        *mouse_output_    = mouse();
        *keyboard_output_ = keyboard();

        *rotary_knob_output_ = rotary_knob();
        update_rotary_knob_switch();
        update_buttons();
    }

    struct Vector {
        static constexpr Vector zero() { return {.x = 0.0, .y = 0.0}; }
        double x;
        double y;
    };

    struct [[gnu::packed]] Mouse {
        static constexpr Mouse zero() {
            constexpr uint8_t zero = 0;
            return std::bit_cast<Mouse>(zero);
        }

        bool left : 1;
        bool right : 1;
    };
    static_assert(sizeof(Mouse) == 1);

    struct [[gnu::packed]] Keyboard {
        static constexpr Keyboard zero() {
            constexpr uint16_t zero = 0;
            return std::bit_cast<Keyboard>(zero);
        }

        bool w : 1;
        bool s : 1;
        bool a : 1;
        bool d : 1;
        bool shift : 1;
        bool ctrl : 1;
        bool q : 1;
        bool e : 1;
        bool r : 1;
        bool f : 1;
        bool g : 1;
        bool z : 1;
        bool x : 1;
        bool c : 1;
        bool v : 1;
        bool b : 1;
    };
    static_assert(sizeof(Keyboard) == 2);

    Eigen::Vector2d joystick_right() const { return to_eigen_vector(joystick_right_); }
    Eigen::Vector2d joystick_left() const { return to_eigen_vector(joystick_left_); }

    rmcs_msgs::VT13Switch switch_() const { return switch_state_; }

    rmcs_msgs::Switch legacy_switch() const {
        return static_cast<rmcs_msgs::Switch>(static_cast<uint8_t>(switch_state_));
    }

    Eigen::Vector2d mouse_velocity() const { return to_eigen_vector(mouse_velocity_); }

    rmcs_msgs::Mouse mouse() const { return std::bit_cast<rmcs_msgs::Mouse>(mouse_); }
    rmcs_msgs::Keyboard keyboard() const { return std::bit_cast<rmcs_msgs::Keyboard>(keyboard_); }

    double rotary_knob() const { return rotary_knob_; }
    double mouse_wheel() const { return mouse_wheel_; }

private:
    static constexpr std::size_t frame_size = 8 + 2 + 7 + 4;

    static Eigen::Vector2d to_eigen_vector(Vector vector) { return {vector.x, vector.y}; }

    static bool verify_frame(const std::byte* uart_data) {
        if (std::to_integer<uint8_t>(uart_data[0]) != 0xA9
            || std::to_integer<uint8_t>(uart_data[1]) != 0x53) {
            return false;
        }

        uint16_t expected_crc{};
        std::memcpy(
            &expected_crc,
            uart_data + frame_size - sizeof(expected_crc),
            sizeof(expected_crc));

        return calculate_crc16_dji(uart_data, frame_size - sizeof(expected_crc)) == expected_crc;
    }

    static uint16_t calculate_crc16_dji(const std::byte* data, std::size_t length) {
        uint16_t crc = 0xFFFF;
        while (length--) {
            crc ^= static_cast<uint16_t>(std::to_integer<uint8_t>(*data++));
            for (int bit = 0; bit < 8; ++bit) {
                crc = (crc & 0x0001) != 0 ? static_cast<uint16_t>((crc >> 1) ^ 0x8408)
                                          : static_cast<uint16_t>(crc >> 1);
            }
        }
        return crc;
    }

    void update_rotary_knob_switch() {
        constexpr double divider = 0.7;
        constexpr double anti_shake_shift = 0.05;
        double upper_divider = divider;
        double lower_divider = -divider;

        auto& switch_value = *rotary_knob_switch_output_;
        if (switch_value == rmcs_msgs::Switch::UP) {
            upper_divider -= anti_shake_shift;
            lower_divider -= anti_shake_shift;
        } else if (switch_value == rmcs_msgs::Switch::MIDDLE) {
            upper_divider += anti_shake_shift;
            lower_divider -= anti_shake_shift;
        } else if (switch_value == rmcs_msgs::Switch::DOWN) {
            upper_divider += anti_shake_shift;
            lower_divider += anti_shake_shift;
        }

        const double knob_value = -*rotary_knob_output_;
        if (knob_value > upper_divider) {
            switch_value = rmcs_msgs::Switch::UP;
        } else if (knob_value < lower_divider) {
            switch_value = rmcs_msgs::Switch::DOWN;
        } else {
            switch_value = rmcs_msgs::Switch::MIDDLE;
        }
    }

    void update_buttons() {
        *pause_button_output_ = pause_button_;
        *button_left_output_  = button_left_;
        *button_right_output_ = button_right_;
        *trigger_output_      = trigger_;
        *mouse_middle_output_ = mouse_middle_;
    }

    PACKED_STRUCT(Vt13DataPart1 {
        uint64_t identification0 : 8;
        uint64_t identification1 : 8;

        uint64_t joystick_channel0 : 11;
        uint64_t joystick_channel1 : 11;
        uint64_t joystick_channel2 : 11;
        uint64_t joystick_channel3 : 11;

        uint64_t switch_state_raw : 2;

        uint64_t pause_button : 1;
        uint64_t button_left : 1;
    });
    static_assert(sizeof(Vt13DataPart1) == 8);

    PACKED_STRUCT(Vt13DataPart2 {
        uint16_t button_right : 1;
        uint16_t knob : 11;
        uint16_t trigger : 1;
        uint16_t padding : 3;
    });
    static_assert(sizeof(Vt13DataPart2) == 2);

    PACKED_STRUCT(Vt13DataPart3 {
        int16_t mouse_velocity_x : 16;
        int16_t mouse_velocity_y : 16;
        int16_t mouse_velocity_z : 16;

        uint64_t mouse_left : 2;
        uint64_t mouse_right : 2;
        uint64_t mouse_middle : 2;
        uint64_t padding : 10;
    });
    static_assert(sizeof(Vt13DataPart3) == 8);

    PACKED_STRUCT(Vt13DataPart4 {
        Keyboard keyboard;
        uint16_t crc_verification;
    });
    static_assert(sizeof(Vt13DataPart4) == 4);

    std::atomic<uint64_t> data_part1_{std::bit_cast<uint64_t>(Vt13DataPart1{
        .identification0   = 0xA9,
        .identification1   = 0x53,
        .joystick_channel0 = 1024,
        .joystick_channel1 = 1024,
        .joystick_channel2 = 1024,
        .joystick_channel3 = 1024,
        .switch_state_raw  = static_cast<uint64_t>(rmcs_msgs::VT13Switch::UNKNOWN),
        .pause_button      = 0,
        .button_left       = 0,
    })};
    static_assert(decltype(data_part1_)::is_always_lock_free);

    std::atomic<uint16_t> data_part2_{std::bit_cast<uint16_t>(Vt13DataPart2{
        .button_right = 0,
        .knob         = 1024,
        .trigger      = 0,
        .padding      = 0,
    })};
    static_assert(decltype(data_part2_)::is_always_lock_free);

    std::atomic<uint64_t> data_part3_{std::bit_cast<uint64_t>(Vt13DataPart3{
        .mouse_velocity_x = 0,
        .mouse_velocity_y = 0,
        .mouse_velocity_z = 0,
        .mouse_left       = 0,
        .mouse_right      = 0,
        .mouse_middle     = 0,
        .padding          = 0,
    })};
    static_assert(decltype(data_part3_)::is_always_lock_free);

    std::atomic<uint32_t> data_part4_{std::bit_cast<uint32_t>(Vt13DataPart4{
        .keyboard         = Keyboard::zero(),
        .crc_verification = 0xFFFF,
    })};
    static_assert(decltype(data_part4_)::is_always_lock_free);

    Vector joystick_right_ = Vector::zero();
    Vector joystick_left_ = Vector::zero();

    rmcs_msgs::VT13Switch switch_state_ = rmcs_msgs::VT13Switch::UNKNOWN;

    Vector mouse_velocity_ = Vector::zero();

    Mouse mouse_ = Mouse::zero();
    Keyboard keyboard_ = Keyboard::zero();

    double rotary_knob_ = 0.0;
    double mouse_wheel_ = 0.0;

    bool pause_button_ = false;
    bool button_left_ = false;
    bool button_right_ = false;
    bool trigger_ = false;
    bool mouse_middle_ = false;

    rmcs_executor::Component::OutputInterface<Eigen::Vector2d> joystick_right_output_;
    rmcs_executor::Component::OutputInterface<Eigen::Vector2d> joystick_left_output_;

    rmcs_executor::Component::OutputInterface<rmcs_msgs::VT13Switch> switch_output_;
    rmcs_executor::Component::OutputInterface<rmcs_msgs::Switch> switch_right_output_;
    rmcs_executor::Component::OutputInterface<rmcs_msgs::Switch> switch_left_output_;

    rmcs_executor::Component::OutputInterface<Eigen::Vector2d> mouse_velocity_output_;
    rmcs_executor::Component::OutputInterface<double> mouse_wheel_output_;

    rmcs_executor::Component::OutputInterface<rmcs_msgs::Mouse> mouse_output_;
    rmcs_executor::Component::OutputInterface<rmcs_msgs::Keyboard> keyboard_output_;

    rmcs_executor::Component::OutputInterface<bool> mouse_middle_output_;
    rmcs_executor::Component::OutputInterface<bool> pause_button_output_;
    rmcs_executor::Component::OutputInterface<bool> button_left_output_;
    rmcs_executor::Component::OutputInterface<bool> button_right_output_;
    rmcs_executor::Component::OutputInterface<bool> trigger_output_;

    rmcs_executor::Component::OutputInterface<double> rotary_knob_output_;
    rmcs_executor::Component::OutputInterface<rmcs_msgs::Switch> rotary_knob_switch_output_;
};

} // namespace rmcs_core::hardware::device
