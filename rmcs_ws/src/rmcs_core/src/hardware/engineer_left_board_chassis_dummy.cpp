#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include <eigen3/Eigen/Dense>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/arm_mode.hpp>
#include <rmcs_msgs/keyboard.hpp>
#include <rmcs_msgs/mouse.hpp>
#include <rmcs_msgs/switch.hpp>

namespace rmcs_core::hardware {

class EngineerLeftBoardChassisDummy final
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    EngineerLeftBoardChassisDummy()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        register_output("/remote/joystick/left", joystick_left_, Eigen::Vector2d::Zero());
        register_output("/remote/joystick/right", joystick_right_, Eigen::Vector2d::Zero());
        register_output("/remote/switch/left", switch_left_, rmcs_msgs::Switch::DOWN);
        register_output("/remote/switch/right", switch_right_, rmcs_msgs::Switch::DOWN);
        register_output("/remote/mouse/velocity", mouse_velocity_, Eigen::Vector2d::Zero());
        register_output("/remote/mouse", mouse_, rmcs_msgs::Mouse::zero());
        register_output("/remote/keyboard", keyboard_, rmcs_msgs::Keyboard::zero());

        register_output("yaw_imu_angle", yaw_imu_angle_, 0.0);
        register_output("yaw_imu_velocity", yaw_imu_velocity_, 0.0);

        register_output("/left_arm/joint_1/theta", arm_joint1_theta_, 0.0);
        register_output("/arm/mode", arm_mode_, rmcs_msgs::ArmMode::None);
        register_output("/arm/custom_big_yaw", arm_custom_big_yaw_, 0.0);
        register_output("/chassis/big_yaw/angle", chassis_big_yaw_angle_, 0.0);

        register_output("/steering/steering/rb/angle", steering_rb_angle_, 0.0);
        register_output("/steering/steering/rf/angle", steering_rf_angle_, 0.0);
        register_output("/steering/steering/rb/velocity", steering_rb_velocity_, 0.0);
        register_output("/steering/steering/rf/velocity", steering_rf_velocity_, 0.0);
        register_output("/steering/wheel/rb/velocity", wheel_rb_velocity_, 0.0);
        register_output("/steering/wheel/rf/velocity", wheel_rf_velocity_, 0.0);

        register_output("/leg/encoder/rb/angle", leg_rb_angle_, 0.0);
        register_output("/leg/encoder/rf/angle", leg_rf_angle_, 0.0);
    }

    void update() override {
        *joystick_left_   = read_vec2_param("dummy_joystick_left");
        *joystick_right_  = read_vec2_param("dummy_joystick_right");
        *mouse_velocity_  = read_vec2_param("dummy_mouse_velocity");
        *switch_left_     = read_switch_param("dummy_switch_left");
        *switch_right_    = read_switch_param("dummy_switch_right");
        *mouse_           = read_mouse_param("dummy_mouse_buttons");
        *keyboard_        = read_keyboard_param("dummy_keyboard_mask");
        *yaw_imu_angle_   = get_parameter("dummy_yaw_imu_angle").as_double();
        *yaw_imu_velocity_ = get_parameter("dummy_yaw_imu_velocity").as_double();

        *arm_joint1_theta_     = get_parameter("dummy_arm_joint1_theta").as_double();
        *arm_mode_             = read_arm_mode_param("dummy_arm_mode");
        *arm_custom_big_yaw_   = get_parameter("dummy_arm_custom_big_yaw").as_double();
        *chassis_big_yaw_angle_ = get_parameter("dummy_chassis_big_yaw_angle").as_double();

        const auto steering_angles     = read_double_pair_param("dummy_right_steering_angles");
        const auto steering_velocities = read_double_pair_param("dummy_right_steering_velocities");
        const auto wheel_velocities    = read_double_pair_param("dummy_right_wheel_velocities");
        const auto leg_angles          = read_double_pair_param("dummy_right_leg_angles");

        *steering_rb_angle_    = steering_angles[0];
        *steering_rf_angle_    = steering_angles[1];
        *steering_rb_velocity_ = steering_velocities[0];
        *steering_rf_velocity_ = steering_velocities[1];
        *wheel_rb_velocity_    = wheel_velocities[0];
        *wheel_rf_velocity_    = wheel_velocities[1];
        *leg_rb_angle_         = leg_angles[0];
        *leg_rf_angle_         = leg_angles[1];
    }

private:
    Eigen::Vector2d read_vec2_param(const std::string& name) {
        const auto values = get_parameter(name).as_double_array();
        Eigen::Vector2d result = Eigen::Vector2d::Zero();
        if (!values.empty())
            result.x() = values[0];
        if (values.size() > 1)
            result.y() = values[1];
        return result;
    }

    std::array<double, 2> read_double_pair_param(const std::string& name) {
        const auto values = get_parameter(name).as_double_array();
        std::array<double, 2> result{0.0, 0.0};
        if (!values.empty())
            result[0] = values[0];
        if (values.size() > 1)
            result[1] = values[1];
        return result;
    }

    rmcs_msgs::Switch read_switch_param(const std::string& name) {
        const auto value = static_cast<uint8_t>(get_parameter(name).as_int());
        return static_cast<rmcs_msgs::Switch>(value);
    }

    rmcs_msgs::Mouse read_mouse_param(const std::string& name) {
        const auto raw = static_cast<uint8_t>(get_parameter(name).as_int());
        rmcs_msgs::Mouse mouse = rmcs_msgs::Mouse::zero();
        mouse.left             = raw & 0x01;
        mouse.right            = raw & 0x02;
        return mouse;
    }

    rmcs_msgs::Keyboard read_keyboard_param(const std::string& name) {
        const auto mask = static_cast<uint16_t>(get_parameter(name).as_int());
        rmcs_msgs::Keyboard keyboard = rmcs_msgs::Keyboard::zero();
        auto* raw                    = reinterpret_cast<uint16_t*>(&keyboard);
        *raw                         = mask;
        return keyboard;
    }

    rmcs_msgs::ArmMode read_arm_mode_param(const std::string& name) {
        const auto value = static_cast<uint8_t>(get_parameter(name).as_int());
        return static_cast<rmcs_msgs::ArmMode>(value);
    }

    OutputInterface<Eigen::Vector2d> joystick_left_;
    OutputInterface<Eigen::Vector2d> joystick_right_;
    OutputInterface<rmcs_msgs::Switch> switch_left_;
    OutputInterface<rmcs_msgs::Switch> switch_right_;
    OutputInterface<Eigen::Vector2d> mouse_velocity_;
    OutputInterface<rmcs_msgs::Mouse> mouse_;
    OutputInterface<rmcs_msgs::Keyboard> keyboard_;

    OutputInterface<double> yaw_imu_angle_;
    OutputInterface<double> yaw_imu_velocity_;

    OutputInterface<double> arm_joint1_theta_;
    OutputInterface<rmcs_msgs::ArmMode> arm_mode_;
    OutputInterface<double> arm_custom_big_yaw_;
    OutputInterface<double> chassis_big_yaw_angle_;

    OutputInterface<double> steering_rb_angle_;
    OutputInterface<double> steering_rf_angle_;
    OutputInterface<double> steering_rb_velocity_;
    OutputInterface<double> steering_rf_velocity_;
    OutputInterface<double> wheel_rb_velocity_;
    OutputInterface<double> wheel_rf_velocity_;
    OutputInterface<double> leg_rb_angle_;
    OutputInterface<double> leg_rf_angle_;
};

} // namespace rmcs_core::hardware

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::EngineerLeftBoardChassisDummy, rmcs_executor::Component)
