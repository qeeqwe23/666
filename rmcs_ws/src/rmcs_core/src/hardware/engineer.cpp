#include "hardware/device/dji_motor.hpp"
#include "hardware/device/dm_motor.hpp"
#include "hardware/device/vt13.hpp"
#include "hardware/device/encorder.hpp"
#include "hardware/device/lk_motor.hpp"
#include "hardware/device/power_meter.hpp"
#include "hardware/forwarder/cboard.hpp"
#include "hardware/ring_buffer.hpp"
#include "librmcs/device/bmi088.hpp"
#include <bitset>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <array>
#include <librmcs/client/cboard.hpp>
#include <memory>
#include <numbers>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/keyboard.hpp>
#include <rmcs_msgs/mouse.hpp>
#include <rmcs_msgs/serial_interface.hpp>
#include <rmcs_msgs/switch.hpp>
#include <std_msgs/msg/int32.hpp>
#include <vector>
namespace rmcs_core::hardware {

class Engineer
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    Engineer()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , logger_(get_logger())
        , engineer_command_(create_partner_component<EngineerCommand>("engineer_command", *this)) {
        const int arm_pid  = static_cast<int>(get_parameter("arm_board_usb_pid").as_int());
        const int left_pid = static_cast<int>(get_parameter("left_board_usb_pid").as_int());
        const int right_pid = static_cast<int>(get_parameter("right_board_usb_pid").as_int());
        if (!has_parameter("dummy_chassis_inputs")) {
            declare_parameter("dummy_chassis_inputs", false);
        }
        const bool dummy_chassis_inputs = get_parameter("dummy_chassis_inputs").as_bool();

        bool use_arm_controller = false;
        get_parameter("use_arm_controller", use_arm_controller);
        publish_dummy_arm_targets_ = !use_arm_controller;
        publish_dummy_chassis_inputs_ = dummy_chassis_inputs && arm_pid <= 0;
        RCLCPP_INFO(
            logger_,
            "Engineer startup: use_arm_controller=%d publish_dummy_arm_targets=%d "
            "dummy_chassis_inputs=%d chassis_dummy_fill=%d",
            use_arm_controller ? 1 : 0,
            publish_dummy_arm_targets_ ? 1 : 0,
            dummy_chassis_inputs ? 1 : 0,
            publish_dummy_chassis_inputs_ ? 1 : 0);
        RCLCPP_INFO(
            logger_,
            "Engineer dummy-fill board availability: arm_pid=%d left_pid=%d right_pid=%d",
            arm_pid,
            left_pid,
            right_pid);

        if (publish_dummy_arm_targets_) {
            for (std::size_t i = 0; i < dummy_left_joint_target_theta_.size(); ++i) {
                register_output(
                    "/left_arm/joint_" + std::to_string(i + 1) + "/target_theta",
                    dummy_left_joint_target_theta_[i], 0.0);
                register_output(
                    "/right_arm/joint_" + std::to_string(i + 1) + "/target_theta",
                    dummy_right_joint_target_theta_[i], 0.0);
            }
            register_output("/left_arm/gripper/target_theta", dummy_left_gripper_target_theta_, 0.0);
            register_output("/right_arm/gripper/target_theta", dummy_right_gripper_target_theta_, 0.0);
            register_output("/left_image_pitch/target_theta", dummy_left_image_pitch_target_theta_, 0.0);
            register_output("/right_image_pitch/target_theta", dummy_right_image_pitch_target_theta_, 0.0);
            register_output("/arm/enable_flag", dummy_arm_enable_flag_, true);
        }
        if (publish_dummy_chassis_inputs_) {
            register_output("/remote/joystick/left", joystick_left_, Eigen::Vector2d::Zero());
            register_output("/remote/joystick/right", joystick_right_, Eigen::Vector2d::Zero());
            register_output("/remote/switch/left", switch_left_, rmcs_msgs::Switch::DOWN);
            register_output("/remote/switch/right", switch_right_, rmcs_msgs::Switch::DOWN);
            register_output("/remote/mouse/velocity", mouse_velocity_, Eigen::Vector2d::Zero());
            register_output("/remote/mouse", mouse_, rmcs_msgs::Mouse::zero());
            register_output("/remote/keyboard", keyboard_, rmcs_msgs::Keyboard::zero());
            register_output("yaw_imu_angle", yaw_imu_angle_dummy_, 0.0);
            register_output("yaw_imu_velocity", yaw_imu_velocity_dummy_, 0.0);
            register_output("/arm/custom_big_yaw", arm_custom_big_yaw_dummy_, 0.0);
            register_output("/chassis/big_yaw/angle", chassis_big_yaw_angle_dummy_, 0.0);
        }

        bool dummy_arm_torque = false;
        get_parameter("dummy_arm_torque", dummy_arm_torque);
        if (dummy_arm_torque) {
            dummy_arm_torque_ = create_partner_component<DummyArmTorque>("dummy_arm_torque");
        }
        bool dummy_right_board_torque = false;
        get_parameter("dummy_right_board_torque", dummy_right_board_torque);
        if (dummy_right_board_torque) {
            dummy_right_board_torque_ =
                create_partner_component<DummyRightBoardTorque>("dummy_right_board_torque");
        }
        bool dummy_image_transmission = false;
        get_parameter("dummy_image_transmission", dummy_image_transmission);
        if (dummy_image_transmission) {
            dummy_image_transmission_ =
                create_partner_component<DummyImageTransmission>("dummy_image_transmission");
        }

        if (arm_pid > 0) {
            armboard_ = std::make_unique<ArmBoard>(*this, *engineer_command_, arm_pid);
        }
        if (left_pid > 0) {
            const auto wheel_ids = get_parameter("wheel_dm_can_ids").as_integer_array();
            use_left_board_omni_dm_ = !wheel_ids.empty();
            if (use_left_board_omni_dm_) {
                leftboard_omni_dm_ =
                    std::make_unique<LeftBoardOmniDMBoard>(*this, *engineer_command_, left_pid);
            } else {
                leftboard_ = std::make_unique<LeftBoard>(*this, *engineer_command_, left_pid);
            }
        }
        if (right_pid > 0) {
            rightboard_ = std::make_unique<RightBoard>(*this, *engineer_command_, right_pid);
        }

    }
    ~Engineer() override = default;
    void update() override {
        if (armboard_) {
            armboard_->update();
        }
        if (leftboard_) {
            leftboard_->update();
        }
        if (leftboard_omni_dm_) {
            leftboard_omni_dm_->update();
        }
        if (rightboard_) {
            rightboard_->update();
        }
        if (publish_dummy_arm_targets_)
            update_dummy_arm_targets();
        if (publish_dummy_chassis_inputs_) {
            update_dummy_missing_inputs();
        }
    }
    void command() {
        if (armboard_) {
            armboard_->command();
        }
        if (leftboard_) {
            leftboard_->command();
        }
        if (leftboard_omni_dm_) {
            leftboard_omni_dm_->command();
        }
        if (rightboard_) {
            rightboard_->command();
        }
    }

private:
    void update_dummy_arm_targets() {
        *dummy_arm_enable_flag_ = get_parameter("dummy_arm_enable").as_bool();
        const auto targets      = get_parameter("dummy_arm_targets").as_double_array();
        for (std::size_t i = 0; i < dummy_left_joint_target_theta_.size(); ++i) {
            *dummy_left_joint_target_theta_[i] = i < targets.size() ? targets[i] : 0.0;
            *dummy_right_joint_target_theta_[i] = 0.0;
        }
        *dummy_left_gripper_target_theta_ = get_parameter("dummy_gripper_target").as_double();
        *dummy_right_gripper_target_theta_ = 0.0;
        *dummy_left_image_pitch_target_theta_ = get_parameter("dummy_image_pitch_target").as_double();
        *dummy_right_image_pitch_target_theta_ = 0.0;
    }

    void update_dummy_missing_inputs() {
        if (publish_dummy_chassis_inputs_) {
            *joystick_left_            = read_vec2_param("dummy_joystick_left");
            *joystick_right_           = read_vec2_param("dummy_joystick_right");
            *mouse_velocity_           = read_vec2_param("dummy_mouse_velocity");
            *switch_left_              = read_switch_param("dummy_switch_left");
            *switch_right_             = read_switch_param("dummy_switch_right");
            *mouse_                    = read_mouse_param("dummy_mouse_buttons");
            *keyboard_                 = read_keyboard_param("dummy_keyboard_mask");
            *yaw_imu_angle_dummy_      = get_parameter("dummy_yaw_imu_angle").as_double();
            *yaw_imu_velocity_dummy_   = get_parameter("dummy_yaw_imu_velocity").as_double();
            *arm_custom_big_yaw_dummy_ = get_parameter("dummy_arm_custom_big_yaw").as_double();
            *chassis_big_yaw_angle_dummy_ =
                get_parameter("dummy_chassis_big_yaw_angle").as_double();
        }
    }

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

    rclcpp::Logger logger_;
    class EngineerCommand : public rmcs_executor::Component {
    public:
        explicit EngineerCommand(Engineer& engineer)
            : engineer_(engineer) {}
        void update() override { engineer_.command(); }

        Engineer& engineer_;
    };
    std::shared_ptr<EngineerCommand> engineer_command_;
    class DummyArmTorque final : public rmcs_executor::Component {
    public:
        DummyArmTorque() {
            for (int i = 0; i < 6; ++i) {
                register_output(
                    "/left_arm/joint_" + std::to_string(i + 1) + "/motor/control_torque",
                    left_joint_control_torque_[i], 0.0);
                register_output(
                    "/right_arm/joint_" + std::to_string(i + 1) + "/motor/control_torque",
                    right_joint_control_torque_[i], 0.0);
            }
            register_output("/left_arm/gripper/motor/control_torque", left_gripper_control_torque_, 0.0);
            register_output("/right_arm/gripper/motor/control_torque", right_gripper_control_torque_, 0.0);
            register_output("/left_image_pitch/motor/control_torque", left_image_pitch_control_torque_, 0.0);
            register_output("/right_image_pitch/motor/control_torque", right_image_pitch_control_torque_, 0.0);
        }

        void update() override {
            for (auto& t : left_joint_control_torque_) {
                *t = 0.0;
            }
            for (auto& t : right_joint_control_torque_) {
                *t = 0.0;
            }
            *left_gripper_control_torque_ = 0.0;
            *right_gripper_control_torque_ = 0.0;
            *left_image_pitch_control_torque_ = 0.0;
            *right_image_pitch_control_torque_ = 0.0;
        }

    private:
        OutputInterface<double> left_joint_control_torque_[6];
        OutputInterface<double> right_joint_control_torque_[6];
        OutputInterface<double> left_gripper_control_torque_;
        OutputInterface<double> right_gripper_control_torque_;
        OutputInterface<double> left_image_pitch_control_torque_;
        OutputInterface<double> right_image_pitch_control_torque_;
    };
    std::shared_ptr<DummyArmTorque> dummy_arm_torque_;
    class DummyRightBoardTorque final : public rmcs_executor::Component {
    public:
        DummyRightBoardTorque() {
            register_output("/steering/steering/rb/control_torque", steering_rb_, 0.0);
            register_output("/steering/steering/rf/control_torque", steering_rf_, 0.0);
            register_output("/steering/wheel/rb/control_torque", wheel_rb_, 0.0);
            register_output("/steering/wheel/rf/control_torque", wheel_rf_, 0.0);
            register_output("/leg/omni/r/control_torque", omni_r_, 0.0);
            register_output("/leg/joint/rb/control_torque", leg_rb_, 0.0);
            register_output("/leg/joint/rf/control_torque", leg_rf_, 0.0);
            register_output("/chassis/big_yaw/control_torque", big_yaw_, 0.0);
            register_output("/arm/enable_flag", arm_enable_, false);
            register_output("/leg/joint/rb/target_theta", leg_rb_target_theta_, 0.0);
            register_output("/leg/joint/rf/target_theta", leg_rf_target_theta_, 0.0);
        }

        void update() override {
            *steering_rb_ = 0.0;
            *steering_rf_ = 0.0;
            *wheel_rb_ = 0.0;
            *wheel_rf_ = 0.0;
            *omni_r_ = 0.0;
            *leg_rb_ = 0.0;
            *leg_rf_ = 0.0;
            *big_yaw_ = 0.0;
            *arm_enable_ = false;
            *leg_rb_target_theta_ = 0.0;
            *leg_rf_target_theta_ = 0.0;
        }

    private:
        OutputInterface<double> steering_rb_;
        OutputInterface<double> steering_rf_;
        OutputInterface<double> wheel_rb_;
        OutputInterface<double> wheel_rf_;
        OutputInterface<double> omni_r_;
        OutputInterface<double> leg_rb_;
        OutputInterface<double> leg_rf_;
        OutputInterface<double> big_yaw_;
        OutputInterface<bool> arm_enable_;
        OutputInterface<double> leg_rb_target_theta_;
        OutputInterface<double> leg_rf_target_theta_;
    };
    std::shared_ptr<DummyRightBoardTorque> dummy_right_board_torque_;
    class DummyImageTransmission final : public rmcs_executor::Component {
    public:
        DummyImageTransmission() {
            register_output(
                "/referee/image_transmission/custom", custom_data_,
                std::array<uint8_t, 30>{});
        }

        void update() override { custom_data_->fill(0); }

    private:
        OutputInterface<std::array<uint8_t, 30>> custom_data_;
    };
    std::shared_ptr<DummyImageTransmission> dummy_image_transmission_;
    bool publish_dummy_arm_targets_{true};
    bool publish_dummy_chassis_inputs_{false};
    std::array<OutputInterface<double>, 6> dummy_left_joint_target_theta_{};
    std::array<OutputInterface<double>, 6> dummy_right_joint_target_theta_{};
    OutputInterface<double> dummy_left_gripper_target_theta_;
    OutputInterface<double> dummy_right_gripper_target_theta_;
    OutputInterface<double> dummy_left_image_pitch_target_theta_;
    OutputInterface<double> dummy_right_image_pitch_target_theta_;
    OutputInterface<bool> dummy_arm_enable_flag_;
    OutputInterface<Eigen::Vector2d> joystick_left_;
    OutputInterface<Eigen::Vector2d> joystick_right_;
    OutputInterface<rmcs_msgs::Switch> switch_left_;
    OutputInterface<rmcs_msgs::Switch> switch_right_;
    OutputInterface<Eigen::Vector2d> mouse_velocity_;
    OutputInterface<rmcs_msgs::Mouse> mouse_;
    OutputInterface<rmcs_msgs::Keyboard> keyboard_;
    OutputInterface<double> yaw_imu_angle_dummy_;
    OutputInterface<double> yaw_imu_velocity_dummy_;
    OutputInterface<double> arm_custom_big_yaw_dummy_;
    OutputInterface<double> chassis_big_yaw_angle_dummy_;
    static double normalize_angle(double angle) {
        angle = std::fmod(angle + M_PI, 2 * M_PI);
        return angle < 0 ? angle + M_PI : angle - M_PI;
    }
    class ArmBoard final
        : private librmcs::client::CBoard
        , rclcpp::Node {
    public:
        friend class Engineer;
        static constexpr std::size_t arm_joint_count = 6;
        explicit ArmBoard(Engineer& engineer, EngineerCommand& engineer_command, int usb_pid)
            : librmcs::client::CBoard(usb_pid)
            , rclcpp::Node{"arm_board"}
            , engineer_(engineer)

            , left_joint{{device::DMMotor{engineer, engineer_command, "/left_arm/joint_1/motor"},
                          device::DMMotor{engineer, engineer_command, "/left_arm/joint_2/motor"},
                          device::DMMotor{engineer, engineer_command, "/left_arm/joint_3/motor"},
                          device::DMMotor{engineer, engineer_command, "/left_arm/joint_4/motor"},
                          device::DMMotor{engineer, engineer_command, "/left_arm/joint_5/motor"},
                          device::DMMotor{engineer, engineer_command, "/left_arm/joint_6/motor"}}}
            , right_joint{{device::DMMotor{engineer, engineer_command, "/right_arm/joint_1/motor"},
                           device::DMMotor{engineer, engineer_command, "/right_arm/joint_2/motor"},
                           device::DMMotor{engineer, engineer_command, "/right_arm/joint_3/motor"},
                           device::DMMotor{engineer, engineer_command, "/right_arm/joint_4/motor"},
                           device::DMMotor{engineer, engineer_command, "/right_arm/joint_5/motor"},
                           device::DMMotor{engineer, engineer_command, "/right_arm/joint_6/motor"}}}
            , left_gripper{engineer, engineer_command, "/left_arm/gripper/motor"}
            , right_gripper{engineer, engineer_command, "/right_arm/gripper/motor"}
            , left_image_pitch{engineer, engineer_command, "/left_image_pitch/motor"}
            , right_image_pitch{engineer, engineer_command, "/right_image_pitch/motor"}
            , left_joint2_encoder(engineer, "/left_arm/joint_2/encoder")
            , vt13_(engineer)
            , transmit_buffer_(*this, 32)
            , event_thread_([this]() { handle_events(); })
            , bmi088_(1000, 0.2, 0)

        {

            engineer.register_output("yaw_imu_velocity", yaw_imu_velocity, NAN);
            engineer.register_output("yaw_imu_angle", yaw_imu_angle, NAN);
            using namespace device;
            auto declare_if_needed = [&engineer](const std::string& name, const rclcpp::ParameterValue& value) {
                if (!engineer.has_parameter(name)) {
                    engineer.declare_parameter(name, value);
                }
            };

            declare_if_needed("arm_dm_can_ids", rclcpp::ParameterValue{std::vector<int64_t>{}});
            declare_if_needed("arm_dm_tx_can_ids", rclcpp::ParameterValue{std::vector<int64_t>{}});
            declare_if_needed("arm_dm_rx_can_ids", rclcpp::ParameterValue{std::vector<int64_t>{}});
            declare_if_needed("left_arm_dm_can_ids", rclcpp::ParameterValue{std::vector<int64_t>{}});
            declare_if_needed("left_arm_dm_tx_can_ids", rclcpp::ParameterValue{std::vector<int64_t>{}});
            declare_if_needed("left_arm_dm_rx_can_ids", rclcpp::ParameterValue{std::vector<int64_t>{}});
            declare_if_needed("right_arm_dm_can_ids", rclcpp::ParameterValue{std::vector<int64_t>{}});
            declare_if_needed("right_arm_dm_tx_can_ids", rclcpp::ParameterValue{std::vector<int64_t>{}});
            declare_if_needed("right_arm_dm_rx_can_ids", rclcpp::ParameterValue{std::vector<int64_t>{}});
            declare_if_needed("arm_gripper_dm_can_id", rclcpp::ParameterValue{0});
            declare_if_needed("arm_gripper_dm_tx_can_id", rclcpp::ParameterValue{0});
            declare_if_needed("arm_gripper_dm_rx_can_id", rclcpp::ParameterValue{0});
            declare_if_needed("left_arm_gripper_dm_can_id", rclcpp::ParameterValue{0});
            declare_if_needed("left_arm_gripper_dm_tx_can_id", rclcpp::ParameterValue{0});
            declare_if_needed("left_arm_gripper_dm_rx_can_id", rclcpp::ParameterValue{0});
            declare_if_needed("right_arm_gripper_dm_can_id", rclcpp::ParameterValue{0});
            declare_if_needed("right_arm_gripper_dm_tx_can_id", rclcpp::ParameterValue{0});
            declare_if_needed("right_arm_gripper_dm_rx_can_id", rclcpp::ParameterValue{0});
            declare_if_needed("arm_image_pitch_dm_can_id", rclcpp::ParameterValue{0});
            declare_if_needed("arm_image_pitch_dm_tx_can_id", rclcpp::ParameterValue{0});
            declare_if_needed("arm_image_pitch_dm_rx_can_id", rclcpp::ParameterValue{0});
            declare_if_needed("left_image_pitch_dm_can_id", rclcpp::ParameterValue{0});
            declare_if_needed("left_image_pitch_dm_tx_can_id", rclcpp::ParameterValue{0});
            declare_if_needed("left_image_pitch_dm_rx_can_id", rclcpp::ParameterValue{0});
            declare_if_needed("right_image_pitch_dm_can_id", rclcpp::ParameterValue{0});
            declare_if_needed("right_image_pitch_dm_tx_can_id", rclcpp::ParameterValue{0});
            declare_if_needed("right_image_pitch_dm_rx_can_id", rclcpp::ParameterValue{0});
            declare_if_needed("arm_force_dm_enable", rclcpp::ParameterValue{false});
            declare_if_needed("arm_mit_p_max", rclcpp::ParameterValue{0.0});
            declare_if_needed("arm_mit_v_max", rclcpp::ParameterValue{0.0});
            declare_if_needed("arm_mit_kp_max", rclcpp::ParameterValue{0.0});
            declare_if_needed("arm_mit_kd_max", rclcpp::ParameterValue{0.0});
            declare_if_needed("arm_mit_t_max", rclcpp::ParameterValue{0.0});
            declare_if_needed("arm_mit_vel", rclcpp::ParameterValue{0.0});
            declare_if_needed("arm_mit_kp", rclcpp::ParameterValue{0.0});
            declare_if_needed("arm_mit_kd", rclcpp::ParameterValue{0.0});
            declare_if_needed("arm_mit_torque", rclcpp::ParameterValue{0.0});
            declare_if_needed("arm_joint_mit_p_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("arm_joint_mit_v_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("arm_joint_mit_kp_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("arm_joint_mit_kd_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("arm_joint_mit_t_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("arm_joint_mit_vels", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("arm_joint_mit_kps", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("arm_joint_mit_kds", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("arm_joint_mit_torques", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("left_arm_joint_mit_p_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("left_arm_joint_mit_v_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("left_arm_joint_mit_kp_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("left_arm_joint_mit_kd_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("left_arm_joint_mit_t_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("left_arm_joint_mit_vels", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("left_arm_joint_mit_kps", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("left_arm_joint_mit_kds", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("left_arm_joint_mit_torques", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("right_arm_joint_mit_p_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("right_arm_joint_mit_v_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("right_arm_joint_mit_kp_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("right_arm_joint_mit_kd_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("right_arm_joint_mit_t_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("right_arm_joint_mit_vels", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("right_arm_joint_mit_kps", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("right_arm_joint_mit_kds", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("right_arm_joint_mit_torques", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed("arm_gripper_mit_p_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("arm_gripper_mit_v_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("arm_gripper_mit_kp_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("arm_gripper_mit_kd_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("arm_gripper_mit_t_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("arm_gripper_mit_vel", rclcpp::ParameterValue{NAN});
            declare_if_needed("arm_gripper_mit_kp", rclcpp::ParameterValue{NAN});
            declare_if_needed("arm_gripper_mit_kd", rclcpp::ParameterValue{NAN});
            declare_if_needed("arm_gripper_mit_torque", rclcpp::ParameterValue{NAN});
            declare_if_needed("left_arm_gripper_mit_p_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("left_arm_gripper_mit_v_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("left_arm_gripper_mit_kp_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("left_arm_gripper_mit_kd_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("left_arm_gripper_mit_t_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("left_arm_gripper_mit_vel", rclcpp::ParameterValue{NAN});
            declare_if_needed("left_arm_gripper_mit_kp", rclcpp::ParameterValue{NAN});
            declare_if_needed("left_arm_gripper_mit_kd", rclcpp::ParameterValue{NAN});
            declare_if_needed("left_arm_gripper_mit_torque", rclcpp::ParameterValue{NAN});
            declare_if_needed("right_arm_gripper_mit_p_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("right_arm_gripper_mit_v_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("right_arm_gripper_mit_kp_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("right_arm_gripper_mit_kd_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("right_arm_gripper_mit_t_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("right_arm_gripper_mit_vel", rclcpp::ParameterValue{NAN});
            declare_if_needed("right_arm_gripper_mit_kp", rclcpp::ParameterValue{NAN});
            declare_if_needed("right_arm_gripper_mit_kd", rclcpp::ParameterValue{NAN});
            declare_if_needed("right_arm_gripper_mit_torque", rclcpp::ParameterValue{NAN});
            declare_if_needed("arm_image_pitch_mit_p_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("arm_image_pitch_mit_v_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("arm_image_pitch_mit_kp_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("arm_image_pitch_mit_kd_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("arm_image_pitch_mit_t_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("arm_image_pitch_mit_vel", rclcpp::ParameterValue{NAN});
            declare_if_needed("arm_image_pitch_mit_kp", rclcpp::ParameterValue{NAN});
            declare_if_needed("arm_image_pitch_mit_kd", rclcpp::ParameterValue{NAN});
            declare_if_needed("arm_image_pitch_mit_torque", rclcpp::ParameterValue{NAN});
            declare_if_needed("left_image_pitch_mit_p_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("left_image_pitch_mit_v_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("left_image_pitch_mit_kp_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("left_image_pitch_mit_kd_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("left_image_pitch_mit_t_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("left_image_pitch_mit_vel", rclcpp::ParameterValue{NAN});
            declare_if_needed("left_image_pitch_mit_kp", rclcpp::ParameterValue{NAN});
            declare_if_needed("left_image_pitch_mit_kd", rclcpp::ParameterValue{NAN});
            declare_if_needed("left_image_pitch_mit_torque", rclcpp::ParameterValue{NAN});
            declare_if_needed("right_image_pitch_mit_p_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("right_image_pitch_mit_v_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("right_image_pitch_mit_kp_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("right_image_pitch_mit_kd_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("right_image_pitch_mit_t_max", rclcpp::ParameterValue{NAN});
            declare_if_needed("right_image_pitch_mit_vel", rclcpp::ParameterValue{NAN});
            declare_if_needed("right_image_pitch_mit_kp", rclcpp::ParameterValue{NAN});
            declare_if_needed("right_image_pitch_mit_kd", rclcpp::ParameterValue{NAN});
            declare_if_needed("right_image_pitch_mit_torque", rclcpp::ParameterValue{NAN});
            declare_if_needed("arm_feedback_settle_cycles", rclcpp::ParameterValue{200});
            declare_if_needed("joint2_zero_point", rclcpp::ParameterValue{0});
            declare_if_needed("left_joint2_zero_point", rclcpp::ParameterValue{0});

            auto resolve_can_id_array = [&engineer](const std::string& scoped_legacy_name,
                                                    const std::string& scoped_tx_name,
                                                    const std::string& scoped_rx_name,
                                                    const std::string& global_legacy_name,
                                                    std::array<uint32_t, arm_joint_count>& tx_out,
                                                    std::array<uint32_t, arm_joint_count>& rx_out) {
                const auto global_legacy = engineer.get_parameter(global_legacy_name).as_integer_array();
                const auto scoped_legacy = engineer.get_parameter(scoped_legacy_name).as_integer_array();
                const auto scoped_tx     = engineer.get_parameter(scoped_tx_name).as_integer_array();
                const auto scoped_rx     = engineer.get_parameter(scoped_rx_name).as_integer_array();
                const auto& legacy       = scoped_legacy.empty() ? global_legacy : scoped_legacy;
                for (std::size_t i = 0; i < tx_out.size(); ++i) {
                    tx_out[i] = i < scoped_tx.size()
                                    ? static_cast<uint32_t>(scoped_tx[i])
                                    : (i < legacy.size() ? static_cast<uint32_t>(legacy[i]) : 0U);
                    rx_out[i] = i < scoped_rx.size()
                                    ? static_cast<uint32_t>(scoped_rx[i])
                                    : (i < legacy.size() ? static_cast<uint32_t>(legacy[i]) : 0U);
                }
            };
            auto resolve_can_id_scalar = [&engineer](const std::string& scoped_legacy_name,
                                                     const std::string& scoped_tx_name,
                                                     const std::string& scoped_rx_name,
                                                     const std::string& global_legacy_name,
                                                     const std::string& global_tx_name,
                                                     const std::string& global_rx_name) {
                const auto scoped_legacy = static_cast<uint32_t>(engineer.get_parameter(scoped_legacy_name).as_int());
                const auto global_legacy = static_cast<uint32_t>(engineer.get_parameter(global_legacy_name).as_int());
                const auto scoped_tx     = static_cast<uint32_t>(engineer.get_parameter(scoped_tx_name).as_int());
                const auto scoped_rx     = static_cast<uint32_t>(engineer.get_parameter(scoped_rx_name).as_int());
                const auto global_tx     = static_cast<uint32_t>(engineer.get_parameter(global_tx_name).as_int());
                const auto global_rx     = static_cast<uint32_t>(engineer.get_parameter(global_rx_name).as_int());
                const uint32_t legacy    = scoped_legacy != 0 ? scoped_legacy : global_legacy;
                const uint32_t tx        = scoped_tx != 0 ? scoped_tx : (global_tx != 0 ? global_tx : legacy);
                const uint32_t rx        = scoped_rx != 0 ? scoped_rx : (global_rx != 0 ? global_rx : legacy);
                return std::pair<uint32_t, uint32_t>{tx, rx};
            };

            resolve_can_id_array(
                "left_arm_dm_can_ids", "left_arm_dm_tx_can_ids", "left_arm_dm_rx_can_ids",
                "arm_dm_can_ids", left_arm_dm_tx_can_ids_, left_arm_dm_rx_can_ids_);
            resolve_can_id_array(
                "right_arm_dm_can_ids", "right_arm_dm_tx_can_ids", "right_arm_dm_rx_can_ids",
                "arm_dm_can_ids", right_arm_dm_tx_can_ids_, right_arm_dm_rx_can_ids_);
            {
                const auto [tx, rx] = resolve_can_id_scalar(
                    "left_arm_gripper_dm_can_id", "left_arm_gripper_dm_tx_can_id", "left_arm_gripper_dm_rx_can_id",
                    "arm_gripper_dm_can_id", "arm_gripper_dm_tx_can_id", "arm_gripper_dm_rx_can_id");
                left_gripper_dm_tx_can_id_ = tx;
                left_gripper_dm_rx_can_id_ = rx;
            }
            {
                const auto [tx, rx] = resolve_can_id_scalar(
                    "right_arm_gripper_dm_can_id", "right_arm_gripper_dm_tx_can_id", "right_arm_gripper_dm_rx_can_id",
                    "arm_gripper_dm_can_id", "arm_gripper_dm_tx_can_id", "arm_gripper_dm_rx_can_id");
                right_gripper_dm_tx_can_id_ = tx;
                right_gripper_dm_rx_can_id_ = rx;
            }
            {
                const auto [tx, rx] = resolve_can_id_scalar(
                    "left_image_pitch_dm_can_id", "left_image_pitch_dm_tx_can_id", "left_image_pitch_dm_rx_can_id",
                    "arm_image_pitch_dm_can_id", "arm_image_pitch_dm_tx_can_id", "arm_image_pitch_dm_rx_can_id");
                left_image_pitch_dm_tx_can_id_ = tx;
                left_image_pitch_dm_rx_can_id_ = rx;
            }
            {
                const auto [tx, rx] = resolve_can_id_scalar(
                    "right_image_pitch_dm_can_id", "right_image_pitch_dm_tx_can_id", "right_image_pitch_dm_rx_can_id",
                    "arm_image_pitch_dm_can_id", "arm_image_pitch_dm_tx_can_id", "arm_image_pitch_dm_rx_can_id");
                right_image_pitch_dm_tx_can_id_ = tx;
                right_image_pitch_dm_rx_can_id_ = rx;
            }
            force_dm_enable_ = engineer.get_parameter("arm_force_dm_enable").as_bool();

            mit_p_max_  = engineer.get_parameter("arm_mit_p_max").as_double();
            mit_v_max_  = engineer.get_parameter("arm_mit_v_max").as_double();
            mit_kp_max_ = engineer.get_parameter("arm_mit_kp_max").as_double();
            mit_kd_max_ = engineer.get_parameter("arm_mit_kd_max").as_double();
            mit_t_max_  = engineer.get_parameter("arm_mit_t_max").as_double();
            mit_vel_    = engineer.get_parameter("arm_mit_vel").as_double();
            mit_kp_     = engineer.get_parameter("arm_mit_kp").as_double();
            mit_kd_     = engineer.get_parameter("arm_mit_kd").as_double();
            mit_torque_ = engineer.get_parameter("arm_mit_torque").as_double();
            feedback_settle_cycles_ =
                static_cast<std::size_t>(engineer.get_parameter("arm_feedback_settle_cycles").as_int());

            auto dm_config = device::DMMotorConfig{device::DMMotorType::DM8009}
                                 .set_p_max(mit_p_max_)
                                 .set_v_max(mit_v_max_)
                                 .set_kp_max(mit_kp_max_)
                                 .set_kd_max(mit_kd_max_)
                                 .set_t_max(mit_t_max_);

            left_image_pitch.configure(dm_config);
            right_image_pitch.configure(dm_config);
            left_gripper.configure(dm_config);
            right_gripper.configure(dm_config);
            for (auto& motor : left_joint) {
                motor.configure(dm_config);
            }
            for (auto& motor : right_joint) {
                motor.configure(dm_config);
            }
            const int left_joint2_zero_point =
                static_cast<int>(engineer.get_parameter("left_joint2_zero_point").as_int());
            left_joint2_encoder.configure(
                EncoderConfig{EncoderType::KTH7823}.set_encoder_zero_point(
                    left_joint2_zero_point != 0 ? left_joint2_zero_point
                                                : static_cast<int>(engineer.get_parameter("joint2_zero_point").as_int())));
            bmi088_.set_coordinate_mapping(
                [](double x, double y, double z) { return std::make_tuple(-x, -y, -z); });

            for (std::size_t i = 0; i < left_joint_target_theta_.size(); ++i) {
                engineer_command.register_input(
                    "/left_arm/joint_" + std::to_string(i + 1) + "/target_theta",
                    left_joint_target_theta_[i], false);
                engineer_command.register_input(
                    "/right_arm/joint_" + std::to_string(i + 1) + "/target_theta",
                    right_joint_target_theta_[i], false);
            }
            engineer_command.register_input("/left_arm/gripper/target_theta", left_gripper_target_theta_, false);
            engineer_command.register_input("/right_arm/gripper/target_theta", right_gripper_target_theta_, false);
            engineer_command.register_input("/left_image_pitch/target_theta", left_image_pitch_target_theta_, false);
            engineer_command.register_input("/right_image_pitch/target_theta", right_image_pitch_target_theta_, false);
            engineer_command.register_input("/arm/enable_flag", arm_enable_);
        }
        ~ArmBoard() final {
            for (const auto can_id : left_arm_dm_tx_can_ids_) {
                if (can_id != 0) {
                    transmit_buffer_.add_can1_transmission(can_id, device::DMMotor::dm_close_command());
                }
            }
            for (const auto can_id : right_arm_dm_tx_can_ids_) {
                if (can_id != 0) {
                    transmit_buffer_.add_can2_transmission(can_id, device::DMMotor::dm_close_command());
                }
            }
            for (const auto can_id : {left_gripper_dm_tx_can_id_, left_image_pitch_dm_tx_can_id_}) {
                if (can_id != 0) {
                    transmit_buffer_.add_can1_transmission(can_id, device::DMMotor::dm_close_command());
                }
            }
            for (const auto can_id : {right_gripper_dm_tx_can_id_, right_image_pitch_dm_tx_can_id_}) {
                if (can_id != 0) {
                    transmit_buffer_.add_can2_transmission(can_id, device::DMMotor::dm_close_command());
                }
            }
            transmit_buffer_.trigger_transmission();
            stop_handling_events();
            event_thread_.join();
        }

        void update() {
            using namespace device;
            update_arm_motors();
            vt13_.update();
            update_imu();
        }
        void command() { update_arm_command(); }

    private:
        void update_arm_command() {
            update_runtime_mit_params();
            static size_t command_cycle_counter = 0;
            const bool should_log_cycle         = (++command_cycle_counter % 100) == 0;
            auto input_or_nan = [](const auto& interface) {
                return interface.ready() ? *interface : NAN;
            };
            auto queue_can1_checked =
                [this](const char* name, uint32_t can_id, uint64_t command, const char* mode) {
                    const bool ok = transmit_buffer_.add_can1_transmission(can_id, command);
                    if (!ok) {
                        RCLCPP_ERROR(
                            get_logger(),
                            "DM queue failed %s can1 id=0x%02x mode=%s. "
                            "Transmit buffer may be busy/full.",
                            name, can_id, mode);
                    }
                    return ok;
                };
            auto queue_can2_checked =
                [this](const char* name, uint32_t can_id, uint64_t command, const char* mode) {
                    const bool ok = transmit_buffer_.add_can2_transmission(can_id, command);
                    if (!ok) {
                        RCLCPP_ERROR(
                            get_logger(),
                            "DM queue failed %s can2 id=0x%02x mode=%s. "
                            "Transmit buffer may be busy/full.",
                            name, can_id, mode);
                    }
                    return ok;
                };

            auto safe_value = [](double value) { return std::isnan(value) ? 0.0 : value; };
            struct MitCommand {
                double vel;
                double kp;
                double kd;
                double torque;
            };
            auto build_dm_command =
                [this, safe_value](
                    device::DMMotor& motor, double pos, const MitCommand& mit,
                    std::size_t& feedback_settle_cycles_remaining)
                -> std::pair<uint64_t, const char*> {
                if (force_dm_enable_) {
                    feedback_settle_cycles_remaining = 0;
                    return {device::DMMotor::dm_enable_command(), "enable(force)"};
                }
                if (!motor.has_feedback()) {
                    feedback_settle_cycles_remaining = feedback_settle_cycles_;
                    return {device::DMMotor::dm_enable_command(), "enable(wait_feedback)"};
                }
                if (feedback_settle_cycles_remaining > 0) {
                    --feedback_settle_cycles_remaining;
                    return {device::DMMotor::dm_enable_command(), "enable(post_feedback_settle)"};
                }
                if (!*arm_enable_) {
                    return {device::DMMotor::dm_close_command(), "close"};
                }
                const double state = motor.get_state();
                if (state != 0.0 && state != 1.0) {
                    return {device::DMMotor::dm_clear_error_command(), "clear_error"};
                }
                if (state == 0.0) {
                    return {device::DMMotor::dm_enable_command(), "enable"};
                }
                return {
                    motor.generate_mit_command(
                        safe_value(pos), safe_value(mit.vel), safe_value(mit.kp),
                        safe_value(mit.kd), safe_value(mit.torque)),
                    "mit"};
            };

            auto log_dm_command =
                [this, should_log_cycle](
                    const char* name, uint32_t can_id, uint64_t command, const char* mode,
                    double target, const MitCommand& mit, bool has_feedback, double state,
                    double current_angle, bool arm_enable, bool queued) {
                    if (!should_log_cycle)
                        return;

                    (void)name;
                    (void)can_id;
                    (void)command;
                    (void)mode;
                    (void)target;
                    (void)mit;
                    (void)has_feedback;
                    (void)state;
                    (void)current_angle;
                    (void)arm_enable;
                    (void)queued;
                    // const auto bytes = std::bit_cast<std::array<uint8_t, 8>>(command);
                    // RCLCPP_INFO(
                    //     get_logger(),
                    //     "DM cmd %s can1 id=0x%02x mode=%s target=%.4f angle=%.4f vel=%.4f "
                    //     "kp=%.4f kd=%.4f tor=%.4f state=%.0f has_fb=%d arm_en=%d queued=%d "
                    //     "data=[%02x %02x %02x %02x %02x %02x %02x %02x]",
                    //     name, can_id, mode, target, current_angle, mit.vel, mit.kp, mit.kd,
                    //     mit.torque, state, has_feedback ? 1 : 0, arm_enable ? 1 : 0,
                    //     queued ? 1 : 0, bytes[0], bytes[1], bytes[2], bytes[3], bytes[4],
                    //     bytes[5], bytes[6], bytes[7]);
                };

            for (std::size_t i = 0; i < left_arm_dm_tx_can_ids_.size(); ++i) {
                if (left_arm_dm_tx_can_ids_[i] == 0)
                    continue;
                const MitCommand mit{
                    .vel    = left_joint_mit_vel_[i],
                    .kp     = left_joint_mit_kp_[i],
                    .kd     = left_joint_mit_kd_[i],
                    .torque = left_joint_mit_torque_[i]};
                const double target = input_or_nan(left_joint_target_theta_[i]);
                const auto [command_, mode] =
                    build_dm_command(
                        left_joint[i], target, mit,
                        left_joint_feedback_settle_cycles_remaining_[i]);
                const std::string joint_name = "left_joint_" + std::to_string(i + 1);
                const bool queued =
                    queue_can1_checked(joint_name.c_str(), left_arm_dm_tx_can_ids_[i], command_, mode);
                log_dm_command(
                    joint_name.c_str(), left_arm_dm_tx_can_ids_[i], command_, mode, target,
                    mit, left_joint[i].has_feedback(), left_joint[i].get_state(), left_joint[i].get_angle(),
                    *arm_enable_, queued);
            }
            for (std::size_t i = 0; i < right_arm_dm_tx_can_ids_.size(); ++i) {
                if (right_arm_dm_tx_can_ids_[i] == 0)
                    continue;
                const MitCommand mit{
                    .vel    = right_joint_mit_vel_[i],
                    .kp     = right_joint_mit_kp_[i],
                    .kd     = right_joint_mit_kd_[i],
                    .torque = right_joint_mit_torque_[i]};
                const double target = input_or_nan(right_joint_target_theta_[i]);
                const auto [command_, mode] =
                    build_dm_command(
                        right_joint[i], target, mit,
                        right_joint_feedback_settle_cycles_remaining_[i]);
                const std::string joint_name = "right_joint_" + std::to_string(i + 1);
                const bool queued =
                    queue_can2_checked(joint_name.c_str(), right_arm_dm_tx_can_ids_[i], command_, mode);
                log_dm_command(
                    joint_name.c_str(), right_arm_dm_tx_can_ids_[i], command_, mode, target,
                    mit, right_joint[i].has_feedback(), right_joint[i].get_state(), right_joint[i].get_angle(),
                    *arm_enable_, queued);
            }
            if (left_gripper_dm_tx_can_id_ != 0) {
                const MitCommand mit{
                    .vel    = left_gripper_mit_vel_,
                    .kp     = left_gripper_mit_kp_,
                    .kd     = left_gripper_mit_kd_,
                    .torque = left_gripper_mit_torque_};
                const double target = input_or_nan(left_gripper_target_theta_);
                const auto [command_, mode] =
                    build_dm_command(
                        left_gripper, target, mit, left_gripper_feedback_settle_cycles_remaining_);
                const bool queued = queue_can1_checked("left_gripper", left_gripper_dm_tx_can_id_, command_, mode);
                log_dm_command(
                    "left_gripper", left_gripper_dm_tx_can_id_, command_, mode, target, mit,
                    left_gripper.has_feedback(), left_gripper.get_state(), left_gripper.get_angle(),
                    *arm_enable_, queued);
            }
            if (right_gripper_dm_tx_can_id_ != 0) {
                const MitCommand mit{
                    .vel    = right_gripper_mit_vel_,
                    .kp     = right_gripper_mit_kp_,
                    .kd     = right_gripper_mit_kd_,
                    .torque = right_gripper_mit_torque_};
                const double target = input_or_nan(right_gripper_target_theta_);
                const auto [command_, mode] =
                    build_dm_command(
                        right_gripper, target, mit, right_gripper_feedback_settle_cycles_remaining_);
                const bool queued = queue_can2_checked("right_gripper", right_gripper_dm_tx_can_id_, command_, mode);
                log_dm_command(
                    "right_gripper", right_gripper_dm_tx_can_id_, command_, mode, target, mit,
                    right_gripper.has_feedback(), right_gripper.get_state(), right_gripper.get_angle(),
                    *arm_enable_, queued);
            }
            if (left_image_pitch_dm_tx_can_id_ != 0) {
                const MitCommand mit{
                    .vel    = left_image_pitch_mit_vel_,
                    .kp     = left_image_pitch_mit_kp_,
                    .kd     = left_image_pitch_mit_kd_,
                    .torque = left_image_pitch_mit_torque_};
                const double target = input_or_nan(left_image_pitch_target_theta_);
                const auto [command_, mode] =
                    build_dm_command(
                        left_image_pitch, target, mit,
                        left_image_pitch_feedback_settle_cycles_remaining_);
                const bool queued =
                    queue_can1_checked("left_image_pitch", left_image_pitch_dm_tx_can_id_, command_, mode);
                log_dm_command(
                    "left_image_pitch", left_image_pitch_dm_tx_can_id_, command_, mode,
                    target, mit, left_image_pitch.has_feedback(),
                    left_image_pitch.get_state(),
                    left_image_pitch.get_angle(), *arm_enable_, queued);
            }
            if (right_image_pitch_dm_tx_can_id_ != 0) {
                const MitCommand mit{
                    .vel    = right_image_pitch_mit_vel_,
                    .kp     = right_image_pitch_mit_kp_,
                    .kd     = right_image_pitch_mit_kd_,
                    .torque = right_image_pitch_mit_torque_};
                const double target = input_or_nan(right_image_pitch_target_theta_);
                const auto [command_, mode] =
                    build_dm_command(
                        right_image_pitch, target, mit,
                        right_image_pitch_feedback_settle_cycles_remaining_);
                const bool queued =
                    queue_can2_checked("right_image_pitch", right_image_pitch_dm_tx_can_id_, command_, mode);
                log_dm_command(
                    "right_image_pitch", right_image_pitch_dm_tx_can_id_, command_, mode,
                    target, mit, right_image_pitch.has_feedback(),
                    right_image_pitch.get_state(),
                    right_image_pitch.get_angle(), *arm_enable_, queued);
            }
            const bool trigger_ok = transmit_buffer_.trigger_transmission();
            if (!trigger_ok && should_log_cycle) {
                RCLCPP_WARN(
                    get_logger(),
                    "DM trigger skipped: no pending payload or no free usb transfer.");
            }
        }

        void update_runtime_mit_params() {
            auto maybe_override = [this](const std::string& name, double& value) {
                try {
                    auto p = engineer_.get_parameter(name).as_double();
                    if (!std::isnan(p))
                        value = p;
                } catch (const std::exception&) {
                    // Keep previous/default value when parameter is not set or type mismatched.
                }
            };
            auto load_array_override =
                [this](const std::string& name, std::array<double, 6>& out) {
                    try {
                        const auto arr = engineer_.get_parameter(name).as_double_array();
                        for (std::size_t i = 0; i < out.size() && i < arr.size(); ++i) {
                            out[i] = arr[i];
                        }
                    } catch (const std::exception&) {
                        // Keep previous/default array when parameter is not set or type mismatched.
                    }
                };

            force_dm_enable_ = engineer_.get_parameter("arm_force_dm_enable").as_bool();
            mit_p_max_       = engineer_.get_parameter("arm_mit_p_max").as_double();
            mit_v_max_       = engineer_.get_parameter("arm_mit_v_max").as_double();
            mit_kp_max_      = engineer_.get_parameter("arm_mit_kp_max").as_double();
            mit_kd_max_      = engineer_.get_parameter("arm_mit_kd_max").as_double();
            mit_t_max_       = engineer_.get_parameter("arm_mit_t_max").as_double();
            mit_vel_         = engineer_.get_parameter("arm_mit_vel").as_double();
            mit_kp_          = engineer_.get_parameter("arm_mit_kp").as_double();
            mit_kd_          = engineer_.get_parameter("arm_mit_kd").as_double();
            mit_torque_      = engineer_.get_parameter("arm_mit_torque").as_double();
            feedback_settle_cycles_ = static_cast<std::size_t>(
                engineer_.get_parameter("arm_feedback_settle_cycles").as_int());

            left_joint_mit_p_max_.fill(mit_p_max_);
            left_joint_mit_v_max_.fill(mit_v_max_);
            left_joint_mit_kp_max_.fill(mit_kp_max_);
            left_joint_mit_kd_max_.fill(mit_kd_max_);
            left_joint_mit_t_max_.fill(mit_t_max_);
            left_joint_mit_vel_.fill(mit_vel_);
            left_joint_mit_kp_.fill(mit_kp_);
            left_joint_mit_kd_.fill(mit_kd_);
            left_joint_mit_torque_.fill(mit_torque_);
            right_joint_mit_p_max_ = left_joint_mit_p_max_;
            right_joint_mit_v_max_ = left_joint_mit_v_max_;
            right_joint_mit_kp_max_ = left_joint_mit_kp_max_;
            right_joint_mit_kd_max_ = left_joint_mit_kd_max_;
            right_joint_mit_t_max_ = left_joint_mit_t_max_;
            right_joint_mit_vel_ = left_joint_mit_vel_;
            right_joint_mit_kp_ = left_joint_mit_kp_;
            right_joint_mit_kd_ = left_joint_mit_kd_;
            right_joint_mit_torque_ = left_joint_mit_torque_;

            load_array_override("arm_joint_mit_p_maxs", left_joint_mit_p_max_);
            load_array_override("arm_joint_mit_v_maxs", left_joint_mit_v_max_);
            load_array_override("arm_joint_mit_kp_maxs", left_joint_mit_kp_max_);
            load_array_override("arm_joint_mit_kd_maxs", left_joint_mit_kd_max_);
            load_array_override("arm_joint_mit_t_maxs", left_joint_mit_t_max_);
            load_array_override("arm_joint_mit_vels", left_joint_mit_vel_);
            load_array_override("arm_joint_mit_kps", left_joint_mit_kp_);
            load_array_override("arm_joint_mit_kds", left_joint_mit_kd_);
            load_array_override("arm_joint_mit_torques", left_joint_mit_torque_);
            right_joint_mit_p_max_ = left_joint_mit_p_max_;
            right_joint_mit_v_max_ = left_joint_mit_v_max_;
            right_joint_mit_kp_max_ = left_joint_mit_kp_max_;
            right_joint_mit_kd_max_ = left_joint_mit_kd_max_;
            right_joint_mit_t_max_ = left_joint_mit_t_max_;
            right_joint_mit_vel_ = left_joint_mit_vel_;
            right_joint_mit_kp_ = left_joint_mit_kp_;
            right_joint_mit_kd_ = left_joint_mit_kd_;
            right_joint_mit_torque_ = left_joint_mit_torque_;

            load_array_override("left_arm_joint_mit_p_maxs", left_joint_mit_p_max_);
            load_array_override("left_arm_joint_mit_v_maxs", left_joint_mit_v_max_);
            load_array_override("left_arm_joint_mit_kp_maxs", left_joint_mit_kp_max_);
            load_array_override("left_arm_joint_mit_kd_maxs", left_joint_mit_kd_max_);
            load_array_override("left_arm_joint_mit_t_maxs", left_joint_mit_t_max_);
            load_array_override("left_arm_joint_mit_vels", left_joint_mit_vel_);
            load_array_override("left_arm_joint_mit_kps", left_joint_mit_kp_);
            load_array_override("left_arm_joint_mit_kds", left_joint_mit_kd_);
            load_array_override("left_arm_joint_mit_torques", left_joint_mit_torque_);
            load_array_override("right_arm_joint_mit_p_maxs", right_joint_mit_p_max_);
            load_array_override("right_arm_joint_mit_v_maxs", right_joint_mit_v_max_);
            load_array_override("right_arm_joint_mit_kp_maxs", right_joint_mit_kp_max_);
            load_array_override("right_arm_joint_mit_kd_maxs", right_joint_mit_kd_max_);
            load_array_override("right_arm_joint_mit_t_maxs", right_joint_mit_t_max_);
            load_array_override("right_arm_joint_mit_vels", right_joint_mit_vel_);
            load_array_override("right_arm_joint_mit_kps", right_joint_mit_kp_);
            load_array_override("right_arm_joint_mit_kds", right_joint_mit_kd_);
            load_array_override("right_arm_joint_mit_torques", right_joint_mit_torque_);

            left_gripper_mit_p_max_  = mit_p_max_;
            left_gripper_mit_v_max_  = mit_v_max_;
            left_gripper_mit_kp_max_ = mit_kp_max_;
            left_gripper_mit_kd_max_ = mit_kd_max_;
            left_gripper_mit_t_max_  = mit_t_max_;
            left_gripper_mit_vel_    = mit_vel_;
            left_gripper_mit_kp_     = mit_kp_;
            left_gripper_mit_kd_     = mit_kd_;
            left_gripper_mit_torque_ = mit_torque_;
            right_gripper_mit_p_max_ = left_gripper_mit_p_max_;
            right_gripper_mit_v_max_ = left_gripper_mit_v_max_;
            right_gripper_mit_kp_max_ = left_gripper_mit_kp_max_;
            right_gripper_mit_kd_max_ = left_gripper_mit_kd_max_;
            right_gripper_mit_t_max_ = left_gripper_mit_t_max_;
            right_gripper_mit_vel_ = left_gripper_mit_vel_;
            right_gripper_mit_kp_ = left_gripper_mit_kp_;
            right_gripper_mit_kd_ = left_gripper_mit_kd_;
            right_gripper_mit_torque_ = left_gripper_mit_torque_;

            left_image_pitch_mit_p_max_  = mit_p_max_;
            left_image_pitch_mit_v_max_  = mit_v_max_;
            left_image_pitch_mit_kp_max_ = mit_kp_max_;
            left_image_pitch_mit_kd_max_ = mit_kd_max_;
            left_image_pitch_mit_t_max_  = mit_t_max_;
            left_image_pitch_mit_vel_    = mit_vel_;
            left_image_pitch_mit_kp_     = mit_kp_;
            left_image_pitch_mit_kd_     = mit_kd_;
            left_image_pitch_mit_torque_ = mit_torque_;
            right_image_pitch_mit_p_max_ = left_image_pitch_mit_p_max_;
            right_image_pitch_mit_v_max_ = left_image_pitch_mit_v_max_;
            right_image_pitch_mit_kp_max_ = left_image_pitch_mit_kp_max_;
            right_image_pitch_mit_kd_max_ = left_image_pitch_mit_kd_max_;
            right_image_pitch_mit_t_max_ = left_image_pitch_mit_t_max_;
            right_image_pitch_mit_vel_ = left_image_pitch_mit_vel_;
            right_image_pitch_mit_kp_ = left_image_pitch_mit_kp_;
            right_image_pitch_mit_kd_ = left_image_pitch_mit_kd_;
            right_image_pitch_mit_torque_ = left_image_pitch_mit_torque_;

            maybe_override("arm_gripper_mit_p_max", left_gripper_mit_p_max_);
            maybe_override("arm_gripper_mit_v_max", left_gripper_mit_v_max_);
            maybe_override("arm_gripper_mit_kp_max", left_gripper_mit_kp_max_);
            maybe_override("arm_gripper_mit_kd_max", left_gripper_mit_kd_max_);
            maybe_override("arm_gripper_mit_t_max", left_gripper_mit_t_max_);
            maybe_override("arm_gripper_mit_vel", left_gripper_mit_vel_);
            maybe_override("arm_gripper_mit_kp", left_gripper_mit_kp_);
            maybe_override("arm_gripper_mit_kd", left_gripper_mit_kd_);
            maybe_override("arm_gripper_mit_torque", left_gripper_mit_torque_);
            maybe_override("arm_gripper_mit_p_max", right_gripper_mit_p_max_);
            maybe_override("arm_gripper_mit_v_max", right_gripper_mit_v_max_);
            maybe_override("arm_gripper_mit_kp_max", right_gripper_mit_kp_max_);
            maybe_override("arm_gripper_mit_kd_max", right_gripper_mit_kd_max_);
            maybe_override("arm_gripper_mit_t_max", right_gripper_mit_t_max_);
            maybe_override("arm_gripper_mit_vel", right_gripper_mit_vel_);
            maybe_override("arm_gripper_mit_kp", right_gripper_mit_kp_);
            maybe_override("arm_gripper_mit_kd", right_gripper_mit_kd_);
            maybe_override("arm_gripper_mit_torque", right_gripper_mit_torque_);
            maybe_override("left_arm_gripper_mit_p_max", left_gripper_mit_p_max_);
            maybe_override("left_arm_gripper_mit_v_max", left_gripper_mit_v_max_);
            maybe_override("left_arm_gripper_mit_kp_max", left_gripper_mit_kp_max_);
            maybe_override("left_arm_gripper_mit_kd_max", left_gripper_mit_kd_max_);
            maybe_override("left_arm_gripper_mit_t_max", left_gripper_mit_t_max_);
            maybe_override("left_arm_gripper_mit_vel", left_gripper_mit_vel_);
            maybe_override("left_arm_gripper_mit_kp", left_gripper_mit_kp_);
            maybe_override("left_arm_gripper_mit_kd", left_gripper_mit_kd_);
            maybe_override("left_arm_gripper_mit_torque", left_gripper_mit_torque_);
            maybe_override("right_arm_gripper_mit_p_max", right_gripper_mit_p_max_);
            maybe_override("right_arm_gripper_mit_v_max", right_gripper_mit_v_max_);
            maybe_override("right_arm_gripper_mit_kp_max", right_gripper_mit_kp_max_);
            maybe_override("right_arm_gripper_mit_kd_max", right_gripper_mit_kd_max_);
            maybe_override("right_arm_gripper_mit_t_max", right_gripper_mit_t_max_);
            maybe_override("right_arm_gripper_mit_vel", right_gripper_mit_vel_);
            maybe_override("right_arm_gripper_mit_kp", right_gripper_mit_kp_);
            maybe_override("right_arm_gripper_mit_kd", right_gripper_mit_kd_);
            maybe_override("right_arm_gripper_mit_torque", right_gripper_mit_torque_);

            maybe_override("arm_image_pitch_mit_p_max", left_image_pitch_mit_p_max_);
            maybe_override("arm_image_pitch_mit_v_max", left_image_pitch_mit_v_max_);
            maybe_override("arm_image_pitch_mit_kp_max", left_image_pitch_mit_kp_max_);
            maybe_override("arm_image_pitch_mit_kd_max", left_image_pitch_mit_kd_max_);
            maybe_override("arm_image_pitch_mit_t_max", left_image_pitch_mit_t_max_);
            maybe_override("arm_image_pitch_mit_vel", left_image_pitch_mit_vel_);
            maybe_override("arm_image_pitch_mit_kp", left_image_pitch_mit_kp_);
            maybe_override("arm_image_pitch_mit_kd", left_image_pitch_mit_kd_);
            maybe_override("arm_image_pitch_mit_torque", left_image_pitch_mit_torque_);
            maybe_override("arm_image_pitch_mit_p_max", right_image_pitch_mit_p_max_);
            maybe_override("arm_image_pitch_mit_v_max", right_image_pitch_mit_v_max_);
            maybe_override("arm_image_pitch_mit_kp_max", right_image_pitch_mit_kp_max_);
            maybe_override("arm_image_pitch_mit_kd_max", right_image_pitch_mit_kd_max_);
            maybe_override("arm_image_pitch_mit_t_max", right_image_pitch_mit_t_max_);
            maybe_override("arm_image_pitch_mit_vel", right_image_pitch_mit_vel_);
            maybe_override("arm_image_pitch_mit_kp", right_image_pitch_mit_kp_);
            maybe_override("arm_image_pitch_mit_kd", right_image_pitch_mit_kd_);
            maybe_override("arm_image_pitch_mit_torque", right_image_pitch_mit_torque_);
            maybe_override("left_image_pitch_mit_p_max", left_image_pitch_mit_p_max_);
            maybe_override("left_image_pitch_mit_v_max", left_image_pitch_mit_v_max_);
            maybe_override("left_image_pitch_mit_kp_max", left_image_pitch_mit_kp_max_);
            maybe_override("left_image_pitch_mit_kd_max", left_image_pitch_mit_kd_max_);
            maybe_override("left_image_pitch_mit_t_max", left_image_pitch_mit_t_max_);
            maybe_override("left_image_pitch_mit_vel", left_image_pitch_mit_vel_);
            maybe_override("left_image_pitch_mit_kp", left_image_pitch_mit_kp_);
            maybe_override("left_image_pitch_mit_kd", left_image_pitch_mit_kd_);
            maybe_override("left_image_pitch_mit_torque", left_image_pitch_mit_torque_);
            maybe_override("right_image_pitch_mit_p_max", right_image_pitch_mit_p_max_);
            maybe_override("right_image_pitch_mit_v_max", right_image_pitch_mit_v_max_);
            maybe_override("right_image_pitch_mit_kp_max", right_image_pitch_mit_kp_max_);
            maybe_override("right_image_pitch_mit_kd_max", right_image_pitch_mit_kd_max_);
            maybe_override("right_image_pitch_mit_t_max", right_image_pitch_mit_t_max_);
            maybe_override("right_image_pitch_mit_vel", right_image_pitch_mit_vel_);
            maybe_override("right_image_pitch_mit_kp", right_image_pitch_mit_kp_);
            maybe_override("right_image_pitch_mit_kd", right_image_pitch_mit_kd_);
            maybe_override("right_image_pitch_mit_torque", right_image_pitch_mit_torque_);

            for (std::size_t i = 0; i < left_joint_mit_p_max_.size(); ++i) {
                left_joint[i].set_mit_limits(
                    left_joint_mit_p_max_[i], left_joint_mit_v_max_[i], left_joint_mit_kp_max_[i],
                    left_joint_mit_kd_max_[i], left_joint_mit_t_max_[i]);
                right_joint[i].set_mit_limits(
                    right_joint_mit_p_max_[i], right_joint_mit_v_max_[i], right_joint_mit_kp_max_[i],
                    right_joint_mit_kd_max_[i], right_joint_mit_t_max_[i]);
            }
            left_image_pitch.set_mit_limits(
                left_image_pitch_mit_p_max_, left_image_pitch_mit_v_max_, left_image_pitch_mit_kp_max_,
                left_image_pitch_mit_kd_max_, left_image_pitch_mit_t_max_);
            right_image_pitch.set_mit_limits(
                right_image_pitch_mit_p_max_, right_image_pitch_mit_v_max_, right_image_pitch_mit_kp_max_,
                right_image_pitch_mit_kd_max_, right_image_pitch_mit_t_max_);
            left_gripper.set_mit_limits(
                left_gripper_mit_p_max_, left_gripper_mit_v_max_, left_gripper_mit_kp_max_,
                left_gripper_mit_kd_max_, left_gripper_mit_t_max_);
            right_gripper.set_mit_limits(
                right_gripper_mit_p_max_, right_gripper_mit_v_max_, right_gripper_mit_kp_max_,
                right_gripper_mit_kd_max_, right_gripper_mit_t_max_);
        }

        void update_arm_motors() {
            left_joint2_encoder.update();
            for (auto& motor : left_joint) {
                motor.update();
            }
            for (auto& motor : right_joint) {
                motor.update();
            }
            left_gripper.update();
            right_gripper.update();
            left_image_pitch.update();
            right_image_pitch.update();
        }

        void update_imu() {
            bmi088_.update_status();

            *yaw_imu_velocity = bmi088_.gz();
            *yaw_imu_angle    = std::atan2(
                2.0 * (bmi088_.q0() * bmi088_.q3() + bmi088_.q1() * bmi088_.q2()),
                1.0 - 2.0 * (bmi088_.q2() * bmi088_.q2() + bmi088_.q3() * bmi088_.q3()));
        }

    protected:
        void can2_receive_callback(
            uint32_t can_id, uint64_t can_data, bool is_extended_can_id,
            bool is_remote_transmission, uint8_t can_data_length) override {
            if (is_extended_can_id || is_remote_transmission || can_data_length < 8) [[unlikely]]
                return;
            for (std::size_t i = 0; i < right_arm_dm_rx_can_ids_.size(); ++i) {
                if (right_arm_dm_rx_can_ids_[i] != 0 && can_id == right_arm_dm_rx_can_ids_[i]) {
                    right_joint[i].store_status(can_data);
                    return;
                }
            }
            if (right_gripper_dm_rx_can_id_ != 0 && can_id == right_gripper_dm_rx_can_id_) {
                right_gripper.store_status(can_data);
                return;
            }
            if (right_image_pitch_dm_rx_can_id_ != 0 && can_id == right_image_pitch_dm_rx_can_id_) {
                right_image_pitch.store_status(can_data);
                return;
            }
        }
        void can1_receive_callback(
            uint32_t can_id, uint64_t can_data, bool is_extended_can_id,
            bool is_remote_transmission, uint8_t can_data_length) override {
            if (is_extended_can_id || is_remote_transmission || can_data_length < 8) [[unlikely]]
                return;
            for (std::size_t i = 0; i < left_arm_dm_rx_can_ids_.size(); ++i) {
                if (left_arm_dm_rx_can_ids_[i] != 0 && can_id == left_arm_dm_rx_can_ids_[i]) {
                    left_joint[i].store_status(can_data);
                    return;
                }
            }
            if (left_gripper_dm_rx_can_id_ != 0 && can_id == left_gripper_dm_rx_can_id_) {
                left_gripper.store_status(can_data);
                return;
            }
            if (left_image_pitch_dm_rx_can_id_ != 0 && can_id == left_image_pitch_dm_rx_can_id_) {
                left_image_pitch.store_status(can_data);
                return;
            }
            if (can_id == 0x200) {
                left_joint2_encoder.store_status(can_data);
            }
        }

        void uart1_receive_callback(const std::byte* uart_data, uint8_t uart_data_length) override {
            char hex_packet[3 * 64 + 1]{};
            const uint8_t packet_length = uart_data_length < 64 ? uart_data_length : 64;
            for (uint8_t i = 0; i < packet_length; ++i) {
                std::snprintf(
                    &hex_packet[i * 3], 4, "%02X ",
                    static_cast<unsigned int>(std::to_integer<uint8_t>(uart_data[i])));
            }
            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 1000,
                "UART1 RX len=%u packet=[%s]", static_cast<unsigned int>(uart_data_length),
                hex_packet);
            vt13_.store_status(uart_data, uart_data_length);
        }

        void dbus_receive_callback(const std::byte* uart_data, uint8_t uart_data_length) override {
            vt13_.store_status(uart_data, uart_data_length);
        }

        void accelerometer_receive_callback(int16_t x, int16_t y, int16_t z) override {
            bmi088_.store_accelerometer_status(x, y, z);
        }

        void gyroscope_receive_callback(int16_t x, int16_t y, int16_t z) override {
            bmi088_.store_gyroscope_status(x, y, z);
        }

    private:
        Engineer& engineer_;
        std::array<device::DMMotor, arm_joint_count> left_joint;
        std::array<device::DMMotor, arm_joint_count> right_joint;
        device::DMMotor left_gripper;
        device::DMMotor right_gripper;
        device::DMMotor left_image_pitch;
        device::DMMotor right_image_pitch;
        device::Encoder left_joint2_encoder;
        device::Vt13 vt13_;
        librmcs::client::CBoard::TransmitBuffer transmit_buffer_;
        std::thread event_thread_;

        OutputInterface<double> yaw_imu_velocity;
        OutputInterface<double> yaw_imu_angle;
        librmcs::device::Bmi088 bmi088_;
        std::array<uint32_t, arm_joint_count> left_arm_dm_tx_can_ids_{};
        std::array<uint32_t, arm_joint_count> left_arm_dm_rx_can_ids_{};
        std::array<uint32_t, arm_joint_count> right_arm_dm_tx_can_ids_{};
        std::array<uint32_t, arm_joint_count> right_arm_dm_rx_can_ids_{};
        std::array<std::size_t, arm_joint_count> left_joint_feedback_settle_cycles_remaining_{};
        std::array<std::size_t, arm_joint_count> right_joint_feedback_settle_cycles_remaining_{};
        uint32_t left_gripper_dm_tx_can_id_{0};
        uint32_t left_gripper_dm_rx_can_id_{0};
        uint32_t right_gripper_dm_tx_can_id_{0};
        uint32_t right_gripper_dm_rx_can_id_{0};
        uint32_t left_image_pitch_dm_tx_can_id_{0};
        uint32_t left_image_pitch_dm_rx_can_id_{0};
        uint32_t right_image_pitch_dm_tx_can_id_{0};
        uint32_t right_image_pitch_dm_rx_can_id_{0};
        std::size_t left_gripper_feedback_settle_cycles_remaining_{0};
        std::size_t right_gripper_feedback_settle_cycles_remaining_{0};
        std::size_t left_image_pitch_feedback_settle_cycles_remaining_{0};
        std::size_t right_image_pitch_feedback_settle_cycles_remaining_{0};
        bool force_dm_enable_{false};
        std::size_t feedback_settle_cycles_{200};
        double mit_p_max_{0.0};
        double mit_v_max_{0.0};
        double mit_kp_max_{0.0};
        double mit_kd_max_{0.0};
        double mit_t_max_{0.0};
        double mit_vel_{0.0};
        double mit_kp_{0.0};
        double mit_kd_{0.0};
        double mit_torque_{0.0};
        std::array<double, 6> left_joint_mit_p_max_{};
        std::array<double, 6> left_joint_mit_v_max_{};
        std::array<double, 6> left_joint_mit_kp_max_{};
        std::array<double, 6> left_joint_mit_kd_max_{};
        std::array<double, 6> left_joint_mit_t_max_{};
        std::array<double, 6> left_joint_mit_vel_{};
        std::array<double, 6> left_joint_mit_kp_{};
        std::array<double, 6> left_joint_mit_kd_{};
        std::array<double, 6> left_joint_mit_torque_{};
        std::array<double, 6> right_joint_mit_p_max_{};
        std::array<double, 6> right_joint_mit_v_max_{};
        std::array<double, 6> right_joint_mit_kp_max_{};
        std::array<double, 6> right_joint_mit_kd_max_{};
        std::array<double, 6> right_joint_mit_t_max_{};
        std::array<double, 6> right_joint_mit_vel_{};
        std::array<double, 6> right_joint_mit_kp_{};
        std::array<double, 6> right_joint_mit_kd_{};
        std::array<double, 6> right_joint_mit_torque_{};
        double left_gripper_mit_p_max_{0.0};
        double left_gripper_mit_v_max_{0.0};
        double left_gripper_mit_kp_max_{0.0};
        double left_gripper_mit_kd_max_{0.0};
        double left_gripper_mit_t_max_{0.0};
        double left_gripper_mit_vel_{0.0};
        double left_gripper_mit_kp_{0.0};
        double left_gripper_mit_kd_{0.0};
        double left_gripper_mit_torque_{0.0};
        double right_gripper_mit_p_max_{0.0};
        double right_gripper_mit_v_max_{0.0};
        double right_gripper_mit_kp_max_{0.0};
        double right_gripper_mit_kd_max_{0.0};
        double right_gripper_mit_t_max_{0.0};
        double right_gripper_mit_vel_{0.0};
        double right_gripper_mit_kp_{0.0};
        double right_gripper_mit_kd_{0.0};
        double right_gripper_mit_torque_{0.0};
        double left_image_pitch_mit_p_max_{0.0};
        double left_image_pitch_mit_v_max_{0.0};
        double left_image_pitch_mit_kp_max_{0.0};
        double left_image_pitch_mit_kd_max_{0.0};
        double left_image_pitch_mit_t_max_{0.0};
        double left_image_pitch_mit_vel_{0.0};
        double left_image_pitch_mit_kp_{0.0};
        double left_image_pitch_mit_kd_{0.0};
        double left_image_pitch_mit_torque_{0.0};
        double right_image_pitch_mit_p_max_{0.0};
        double right_image_pitch_mit_v_max_{0.0};
        double right_image_pitch_mit_kp_max_{0.0};
        double right_image_pitch_mit_kd_max_{0.0};
        double right_image_pitch_mit_t_max_{0.0};
        double right_image_pitch_mit_vel_{0.0};
        double right_image_pitch_mit_kp_{0.0};
        double right_image_pitch_mit_kd_{0.0};
        double right_image_pitch_mit_torque_{0.0};
        std::array<InputInterface<double>, arm_joint_count> left_joint_target_theta_;
        std::array<InputInterface<double>, arm_joint_count> right_joint_target_theta_;
        InputInterface<double> left_gripper_target_theta_;
        InputInterface<double> right_gripper_target_theta_;
        InputInterface<double> left_image_pitch_target_theta_;
        InputInterface<double> right_image_pitch_target_theta_;
        InputInterface<bool> arm_enable_;

    };
    std::unique_ptr<ArmBoard> armboard_;
    class LeftBoardOmniDMBoard final : private librmcs::client::CBoard {
    public:
        LeftBoardOmniDMBoard(Engineer& engineer, EngineerCommand& engineer_command, int usb_pid)
            : librmcs::client::CBoard(usb_pid)
            , logger_(engineer.get_logger())
            , wheels{{{engineer, engineer_command, "/chassis/omni/wheel_1/motor"},
                      {engineer, engineer_command, "/chassis/omni/wheel_2/motor"},
                      {engineer, engineer_command, "/chassis/omni/wheel_3/motor"},
                      {engineer, engineer_command, "/chassis/omni/wheel_4/motor"}}}
            , transmit_buffer_(*this, 32)
            , event_thread_([this]() { handle_events(); }) {
            engineer_command.register_input("/chassis/enable_flag", enable_flag_input_);
            for (std::size_t i = 0; i < wheel_target_theta_.size(); ++i) {
                engineer_command.register_input(
                    "/chassis/omni/wheel_" + std::to_string(i + 1) + "/target_theta",
                    wheel_target_theta_[i]);
            }

            declare_if_needed(engineer, "wheel_dm_can_ids", rclcpp::ParameterValue{std::vector<int64_t>{}});
            declare_if_needed(engineer, "wheel_force_dm_enable", rclcpp::ParameterValue{false});
            declare_if_needed(engineer, "wheel_feedback_settle_cycles", rclcpp::ParameterValue{50});
            declare_if_needed(engineer, "wheel_mit_p_max", rclcpp::ParameterValue{12.5});
            declare_if_needed(engineer, "wheel_mit_v_max", rclcpp::ParameterValue{30.0});
            declare_if_needed(engineer, "wheel_mit_kp_max", rclcpp::ParameterValue{10.0});
            declare_if_needed(engineer, "wheel_mit_kd_max", rclcpp::ParameterValue{10.0});
            declare_if_needed(engineer, "wheel_mit_t_max", rclcpp::ParameterValue{10.0});
            declare_if_needed(engineer, "wheel_mit_vel", rclcpp::ParameterValue{0.0});
            declare_if_needed(engineer, "wheel_mit_kp", rclcpp::ParameterValue{0.6});
            declare_if_needed(engineer, "wheel_mit_kd", rclcpp::ParameterValue{0.1});
            declare_if_needed(engineer, "wheel_mit_torque", rclcpp::ParameterValue{0.0});
            declare_if_needed(engineer, "wheel_joint_mit_p_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed(engineer, "wheel_joint_mit_v_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed(engineer, "wheel_joint_mit_kp_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed(engineer, "wheel_joint_mit_kd_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed(engineer, "wheel_joint_mit_t_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed(engineer, "wheel_joint_mit_vels", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed(engineer, "wheel_joint_mit_kps", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed(engineer, "wheel_joint_mit_kds", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed(engineer, "wheel_joint_mit_torques", rclcpp::ParameterValue{std::vector<double>{}});

            const auto wheel_ids = engineer.get_parameter("wheel_dm_can_ids").as_integer_array();
            for (std::size_t i = 0; i < wheel_can_ids_.size(); ++i) {
                wheel_can_ids_[i] = i < wheel_ids.size() ? static_cast<uint32_t>(wheel_ids[i]) : 0U;
                // RCLCPP_INFO(logger_, "wheel_%zu configured with can_id=%u", i + 1, wheel_can_ids_[i]);
            }

            force_dm_enable_ = engineer.get_parameter("wheel_force_dm_enable").as_bool();
            feedback_settle_cycles_ = static_cast<std::size_t>(
                engineer.get_parameter("wheel_feedback_settle_cycles").as_int());

            joint_mit_p_max_.fill(engineer.get_parameter("wheel_mit_p_max").as_double());
            joint_mit_v_max_.fill(engineer.get_parameter("wheel_mit_v_max").as_double());
            joint_mit_kp_max_.fill(engineer.get_parameter("wheel_mit_kp_max").as_double());
            joint_mit_kd_max_.fill(engineer.get_parameter("wheel_mit_kd_max").as_double());
            joint_mit_t_max_.fill(engineer.get_parameter("wheel_mit_t_max").as_double());
            joint_mit_vel_.fill(engineer.get_parameter("wheel_mit_vel").as_double());
            joint_mit_kp_.fill(engineer.get_parameter("wheel_mit_kp").as_double());
            joint_mit_kd_.fill(engineer.get_parameter("wheel_mit_kd").as_double());
            joint_mit_torque_.fill(engineer.get_parameter("wheel_mit_torque").as_double());

            load_array_override(engineer, "wheel_joint_mit_p_maxs", joint_mit_p_max_);
            load_array_override(engineer, "wheel_joint_mit_v_maxs", joint_mit_v_max_);
            load_array_override(engineer, "wheel_joint_mit_kp_maxs", joint_mit_kp_max_);
            load_array_override(engineer, "wheel_joint_mit_kd_maxs", joint_mit_kd_max_);
            load_array_override(engineer, "wheel_joint_mit_t_maxs", joint_mit_t_max_);
            load_array_override(engineer, "wheel_joint_mit_vels", joint_mit_vel_);
            load_array_override(engineer, "wheel_joint_mit_kps", joint_mit_kp_);
            load_array_override(engineer, "wheel_joint_mit_kds", joint_mit_kd_);
            load_array_override(engineer, "wheel_joint_mit_torques", joint_mit_torque_);

            for (std::size_t i = 0; i < wheels.size(); ++i) {
                wheels[i].configure(
                    device::DMMotorConfig{device::DMMotorType::DM8009}
                        .set_p_max(joint_mit_p_max_[i])
                        .set_v_max(joint_mit_v_max_[i])
                        .set_kp_max(joint_mit_kp_max_[i])
                        .set_kd_max(joint_mit_kd_max_[i])
                        .set_t_max(joint_mit_t_max_[i]));
            }
        }

        ~LeftBoardOmniDMBoard() final {
            for (const auto can_id : wheel_can_ids_) {
                if (can_id == 0)
                    continue;
                transmit_buffer_.add_can1_transmission(can_id, device::DMMotor::dm_close_command());
            }
            transmit_buffer_.trigger_transmission();
            stop_handling_events();
            event_thread_.join();
        }

        void update() {
            for (auto& wheel : wheels) {
                wheel.update();
            }
        }

        void command() {
            auto safe_value = [](double value) { return std::isnan(value) ? 0.0 : value; };
            struct MitCommand {
                double vel;
                double kp;
                double kd;
                double torque;
            };

            auto build_command =
                [this, safe_value](
                    device::DMMotor& motor, double pos, const MitCommand& mit,
                    std::size_t& settle_left) -> uint64_t {
                if (force_dm_enable_) {
                    settle_left = 0;
                    return device::DMMotor::dm_enable_command();
                }
                if (!motor.has_feedback()) {
                    settle_left = feedback_settle_cycles_;
                    return device::DMMotor::dm_enable_command();
                }
                if (settle_left > 0) {
                    --settle_left;
                    return device::DMMotor::dm_enable_command();
                }
                if (!*enable_flag_input_) {
                    return device::DMMotor::dm_close_command();
                }
                const double state = motor.get_state();
                if (state != 0.0 && state != 1.0) {
                    return device::DMMotor::dm_clear_error_command();
                }
                if (state == 0.0) {
                    return device::DMMotor::dm_enable_command();
                }
                return motor.generate_mit_command(
                    safe_value(pos), safe_value(mit.vel), safe_value(mit.kp), safe_value(mit.kd),
                    safe_value(mit.torque));
            };

            for (std::size_t i = 0; i < wheels.size(); ++i) {
                if (wheel_can_ids_[i] == 0)
                    continue;
                const MitCommand mit{
                    .vel    = joint_mit_vel_[i],
                    .kp     = joint_mit_kp_[i],
                    .kd     = joint_mit_kd_[i],
                    .torque = joint_mit_torque_[i],
                };
                const auto command =
                    build_command(wheels[i], *wheel_target_theta_[i], mit, settle_cycles_left_[i]);
                transmit_buffer_.add_can1_transmission(wheel_can_ids_[i], command);
            }
            transmit_buffer_.trigger_transmission();
        }

    protected:
        void can1_receive_callback(
            uint32_t can_id, uint64_t can_data, bool is_extended_can_id,
            bool is_remote_transmission, uint8_t can_data_length) override {
            if (is_extended_can_id || is_remote_transmission || can_data_length < 8)
                return;
            for (std::size_t i = 0; i < wheel_can_ids_.size(); ++i) {
                if (wheel_can_ids_[i] == can_id) {
                    wheels[i].store_status(can_data);
                    return;
                }
            }
        }

        void can2_receive_callback(
            uint32_t can_id, uint64_t can_data, bool is_extended_can_id,
            bool is_remote_transmission, uint8_t can_data_length) override {
            if (is_extended_can_id || is_remote_transmission || can_data_length < 8)
                return;
            for (std::size_t i = 0; i < wheel_can_ids_.size(); ++i) {
                if (wheel_can_ids_[i] == can_id) {
                    wheels[i].store_status(can_data);
                    return;
                }
            }
        }

    private:
        static void declare_if_needed(
            Engineer& engineer, const std::string& name, const rclcpp::ParameterValue& value) {
            if (!engineer.has_parameter(name)) {
                engineer.declare_parameter(name, value);
            }
        }

        static void load_array_override(
            Engineer& engineer, const std::string& name, std::array<double, 4>& out) {
            const auto arr = engineer.get_parameter(name).as_double_array();
            for (std::size_t i = 0; i < out.size() && i < arr.size(); ++i) {
                out[i] = arr[i];
            }
        }

        rclcpp::Logger logger_;
        std::array<device::DMMotor, 4> wheels;
        librmcs::client::CBoard::TransmitBuffer transmit_buffer_;
        std::thread event_thread_;
        std::array<InputInterface<double>, 4> wheel_target_theta_{};
        InputInterface<bool> enable_flag_input_;
        std::array<uint32_t, 4> wheel_can_ids_{};
        bool force_dm_enable_{false};
        std::size_t feedback_settle_cycles_{50};
        std::array<std::size_t, 4> settle_cycles_left_{};
        std::array<double, 4> joint_mit_p_max_{};
        std::array<double, 4> joint_mit_v_max_{};
        std::array<double, 4> joint_mit_kp_max_{};
        std::array<double, 4> joint_mit_kd_max_{};
        std::array<double, 4> joint_mit_t_max_{};
        std::array<double, 4> joint_mit_vel_{};
        std::array<double, 4> joint_mit_kp_{};
        std::array<double, 4> joint_mit_kd_{};
        std::array<double, 4> joint_mit_torque_{};
    };
    class LeftBoard final
        : private librmcs::client::CBoard
        , rclcpp::Node {
    public:
        friend class Engineer;
        explicit LeftBoard(Engineer& engineer, EngineerCommand& engineer_command, int usb_pid)
            : librmcs::client::CBoard(usb_pid)
            , rclcpp::Node{"left_board"}
            , transmit_buffer_(*this, 32)
            , event_thread_([this]() { handle_events(); })
            , Steering_motors(
                  {engineer, engineer_command, "/steering/steering/lf"},
                  {engineer, engineer_command, "/steering/steering/lb"})
            , Wheel_motors(
                  {engineer, engineer_command, "/steering/wheel/lf"},
                  {engineer, engineer_command, "/steering/wheel/lb"})
            , power_meter(engineer, "/steering/power_meter")
            , Omni_Motors(engineer, engineer_command, "/leg/omni/l")
            , Leg_Motors(
                  {engineer, engineer_command, "/leg/joint/lf"},
                  {engineer, engineer_command, "/leg/joint/lb"})
            , Leg_ecd({engineer, "/leg/encoder/lf"}, {engineer, "/leg/encoder/lb"}) {
            Steering_motors[0].configure(
                device::DjiMotorConfig{device::DjiMotorType::GM6020}
                    .reverse()
                    .set_encoder_zero_point(
                        static_cast<int>(
                            engineer.get_parameter("steering_lf_zero_point").as_int())));
            Steering_motors[1].configure(
                device::DjiMotorConfig{device::DjiMotorType::GM6020}
                    .reverse()
                    .set_encoder_zero_point(
                        static_cast<int>(
                            engineer.get_parameter("steering_lb_zero_point").as_int())));

            Wheel_motors[0].configure(
                device::DjiMotorConfig{device::DjiMotorType::M3508}.set_reduction_ratio(18.2));
            Wheel_motors[1].configure(
                device::DjiMotorConfig{device::DjiMotorType::M3508}.set_reduction_ratio(18.2));
            Leg_Motors[0].configure(
                device::DjiMotorConfig{device::DjiMotorType::M3508}
                    .set_reduction_ratio(92.0)
                    .reverse());
            Leg_Motors[1].configure(
                device::DjiMotorConfig{device::DjiMotorType::M3508}.set_reduction_ratio(277.6));
            Leg_ecd[0].configure(
                device::EncoderConfig{device::EncoderType::Old_}.set_encoder_zero_point(
                    static_cast<int>(engineer.get_parameter("leg_lf_ecd_zero_point").as_int())));
            Leg_ecd[1].configure(
                device::EncoderConfig{device::EncoderType::Old_}.reverse().set_encoder_zero_point(
                    static_cast<int>(engineer.get_parameter("leg_lb_ecd_zero_point").as_int())));
            Omni_Motors.configure(
                device::DjiMotorConfig{device::DjiMotorType::M3508}.reverse().set_reduction_ratio(
                    18.2));
            engineer.register_output(
                "/leg/joint/lb/control_theta_error", leg_joint_lb_control_theta_error, NAN);
            engineer.register_output(
                "/leg/joint/lf/control_theta_error", leg_joint_lf_control_theta_error, NAN);
            engineer_command.register_input("/leg/joint/lb/target_theta", leg_lb_target_theta_);
            engineer_command.register_input("/leg/joint/lf/target_theta", leg_lf_target_theta_);
        }
        ~LeftBoard() final {
            uint16_t command_[4]{0, 0, 0, 0};
            transmit_buffer_.add_can1_transmission(0x1FE, std::bit_cast<uint64_t>(command_));
            transmit_buffer_.add_can2_transmission(0x1FE, std::bit_cast<uint64_t>(command_));
            transmit_buffer_.add_can2_transmission(0x200, std::bit_cast<uint64_t>(command_));
            transmit_buffer_.add_can1_transmission(0x200, std::bit_cast<uint64_t>(command_));
            transmit_buffer_.trigger_transmission();
            stop_handling_events();
            event_thread_.join();
        }
        void update() {

            Omni_Motors.update();
            for (auto& motor : Steering_motors) {
                motor.update();
            }
            for (auto& motor : Wheel_motors) {
                motor.update();
            }
            for (auto& motor : Leg_Motors) {
                motor.update();
            }
            for (auto& ecd : Leg_ecd) {
                ecd.update();
            }
            power_meter.update();
        }
        void command() {

            uint16_t command_[4]{0, 0, 0, 0};
            static bool turn{false};
            if (turn) {
                command_[0] = 0;
                command_[1] = 0;
                command_[2] = 0;
                command_[3] = Steering_motors[1].generate_command();
                transmit_buffer_.add_can2_transmission(0x1FE, std::bit_cast<uint64_t>(command_));
                command_[0] = 0;
                command_[1] = 0;
                command_[2] = Steering_motors[0].generate_command();
                command_[3] = 0;
                transmit_buffer_.add_can1_transmission(0x1FE, std::bit_cast<uint64_t>(command_));
            } else {
                command_[0] = Wheel_motors[1].generate_command();
                command_[1] = Leg_Motors[1].generate_command();
                *leg_joint_lb_control_theta_error =
                    normalize_angle(*leg_lb_target_theta_ - Leg_ecd[1].get_angle());
                command_[2] = 0;
                command_[3] = 0;
                transmit_buffer_.add_can2_transmission(0x200, std::bit_cast<uint64_t>(command_));
                command_[0] = Wheel_motors[0].generate_command();
                *leg_joint_lf_control_theta_error =
                    normalize_angle(*leg_lf_target_theta_ - Leg_ecd[0].get_angle());
                command_[1] = Leg_Motors[0].generate_command();
                command_[2] = Omni_Motors.generate_command();
                command_[3] = 0;
                transmit_buffer_.add_can1_transmission(0x200, std::bit_cast<uint64_t>(command_));
            }
            turn = !turn;
            transmit_buffer_.trigger_transmission();
        }

    protected:
        void can1_receive_callback(
            uint32_t can_id, uint64_t can_data, bool is_extended_can_id,
            bool is_remote_transmission, uint8_t can_data_length) override {
            if (is_extended_can_id || is_remote_transmission || can_data_length < 8) [[unlikely]]
                return;
            if (can_id == 0x207) {
                Steering_motors[0].store_status(can_data);
            } else if (can_id == 0x202) {
                Leg_Motors[0].store_status(can_data);
            } else if (can_id == 0x201) {
                Wheel_motors[0].store_status(can_data);
            } else if (can_id == 0x203) {
                Omni_Motors.store_status(can_data);
            } else if (can_id == 0x321) {
                Leg_ecd[0].store_status(can_data);
            }
        }
        void can2_receive_callback(
            uint32_t can_id, uint64_t can_data, bool is_extended_can_id,
            bool is_remote_transmission, uint8_t can_data_length) override {
            if (is_extended_can_id || is_remote_transmission || can_data_length < 8) [[unlikely]]
                return;
            if (can_id == 0x208) {
                Steering_motors[1].store_status(can_data);
            } else if (can_id == 0x201) {
                Wheel_motors[1].store_status(can_data);
            } else if (can_id == 0x202) {
                Leg_Motors[1].store_status(can_data);
            } else if (can_id == 0x100) {
                power_meter.store_status(can_data);
            } else if (can_id == 0x319) {
                Leg_ecd[1].store_status(can_data);
            }
        }

    private:
        librmcs::client::CBoard::TransmitBuffer transmit_buffer_;
        std::thread event_thread_;
        device::DjiMotor Steering_motors[2];
        device::DjiMotor Wheel_motors[2];
        device::PowerMeter power_meter;
        device::DjiMotor Omni_Motors;
        device::DjiMotor Leg_Motors[2];
        device::Encoder Leg_ecd[2];

        InputInterface<double> leg_lf_target_theta_;
        InputInterface<double> leg_lb_target_theta_;
        OutputInterface<double> leg_joint_lb_control_theta_error;
        OutputInterface<double> leg_joint_lf_control_theta_error;
    };
    std::unique_ptr<LeftBoard> leftboard_;
    std::unique_ptr<LeftBoardOmniDMBoard> leftboard_omni_dm_;
    bool use_left_board_omni_dm_{false};

    class RightBoard final
        : private librmcs::client::CBoard
        , rclcpp::Node {
    public:
        friend class Engineer;
        explicit RightBoard(Engineer& engineer, EngineerCommand& engineer_command, int usb_pid)
            : librmcs::client::CBoard(usb_pid)
            , rclcpp::Node{"right_board"}
            , transmit_buffer_(*this, 32)
            , event_thread_([this]() { handle_events(); })
            , Steering_motors(
                  {engineer, engineer_command, "/steering/steering/rb"},
                  {engineer, engineer_command, "/steering/steering/rf"})
            , Wheel_motors(
                  {engineer, engineer_command, "/steering/wheel/rb"},
                  {engineer, engineer_command, "/steering/wheel/rf"})
            , Omni_Motors(engineer, engineer_command, "/leg/omni/r")
            , Leg_Motors(
                  {engineer, engineer_command, "/leg/joint/rb"},
                  {engineer, engineer_command, "/leg/joint/rf"})
            , Leg_ecd({engineer, "/leg/encoder/rb"}, {engineer, "/leg/encoder/rf"})
            , big_yaw(engineer, engineer_command, "/chassis/big_yaw") {
            force_dm_enable_ = engineer.get_parameter("force_dm_enable").as_bool();
            dm_can_id_ = static_cast<uint32_t>(engineer.get_parameter("dm_can_id").as_int());
            Steering_motors[0].configure(
                device::DjiMotorConfig{device::DjiMotorType::GM6020}
                    .reverse()
                    .set_encoder_zero_point(
                        static_cast<int>(
                            engineer.get_parameter("steering_rb_zero_point").as_int())));
            Steering_motors[1].configure(
                device::DjiMotorConfig{device::DjiMotorType::GM6020}
                    .reverse()
                    .set_encoder_zero_point(
                        static_cast<int>(
                            engineer.get_parameter("steering_rf_zero_point").as_int())));
            Wheel_motors[0].configure(
                device::DjiMotorConfig{device::DjiMotorType::M3508}.set_reduction_ratio(18.2));
            Wheel_motors[1].configure(
                device::DjiMotorConfig{device::DjiMotorType::M3508}.set_reduction_ratio(18.2));
            Omni_Motors.configure(
                device::DjiMotorConfig{device::DjiMotorType::M3508}.set_reduction_ratio(18.2));
            Leg_Motors[0].configure(
                device::DjiMotorConfig{device::DjiMotorType::M3508}.reverse().set_reduction_ratio(
                    277.6));
            Leg_Motors[1].configure(
                device::DjiMotorConfig{device::DjiMotorType::M3508}.set_reduction_ratio(92.0));
            Leg_ecd[0].configure(
                device::EncoderConfig{device::EncoderType::Old_}.set_encoder_zero_point(
                    static_cast<int>(engineer.get_parameter("leg_rb_ecd_zero_point").as_int())));
            Leg_ecd[1].configure(
                device::EncoderConfig{device::EncoderType::Old_}.reverse().set_encoder_zero_point(
                    static_cast<int>(engineer.get_parameter("leg_rf_ecd_zero_point").as_int())));
            big_yaw.configure(
                device::DMMotorConfig{device::DMMotorType::DM8009}.set_encoder_zero_point(
                    static_cast<int>(engineer.get_parameter("big_yaw_zero_point").as_int())));
            engineer.register_output(
                "/leg/joint/rb/control_theta_error", leg_joint_rb_control_theta_error, NAN);
            engineer.register_output(
                "/leg/joint/rf/control_theta_error", leg_joint_rf_control_theta_error, NAN);
            engineer_command.register_input("/arm/enable_flag", is_arm_enable);
            engineer_command.register_input("/leg/joint/rb/target_theta", leg_rb_target_theta_);
            engineer_command.register_input("/leg/joint/rf/target_theta", leg_rf_target_theta_);
        }

        ~RightBoard() final {
            uint16_t command_[4] = {0, 0, 0, 0};
            transmit_buffer_.add_can1_transmission(0x1FE, std::bit_cast<uint64_t>(command_));
            transmit_buffer_.add_can2_transmission(0x1FE, std::bit_cast<uint64_t>(command_));
            transmit_buffer_.add_can2_transmission(0x200, std::bit_cast<uint64_t>(command_));
            transmit_buffer_.add_can1_transmission(0x200, std::bit_cast<uint64_t>(command_));
            transmit_buffer_.trigger_transmission();
            stop_handling_events();
            event_thread_.join();
        }
        void update() {
            
            Omni_Motors.update();
            for (auto& motor : Steering_motors) {
                motor.update();
            }
            for (auto& motor : Wheel_motors) {
                motor.update();
            }
            for (auto& motor : Leg_Motors) {
                motor.update();
            }
            for (auto& ecd : Leg_ecd) {
                ecd.update();
            }
            big_yaw.update();
        }

        void command() {
            auto normalize_angle = [this](double angle) {
                while (angle > M_PI)
                    angle -= 2 * M_PI;
                while (angle < -M_PI)
                    angle += 2 * M_PI;
                return angle;
            };

            uint16_t command_[4];
            static bool turn{false};
            if (turn) {
                command_[0] = Steering_motors[0].generate_command();
                command_[1] = 0;
                command_[2] = 0;
                command_[3] = 0;
                transmit_buffer_.add_can2_transmission(0x1FE, std::bit_cast<uint64_t>(command_));
                command_[0] = 0;
                command_[1] = Steering_motors[1].generate_command();
                command_[2] = 0;
                command_[3] = 0;
                transmit_buffer_.add_can1_transmission(0x1FE, std::bit_cast<uint64_t>(command_));

                uint64_t yaw_command;
                if (force_dm_enable_) {
                    yaw_command = big_yaw.dm_enable_command();
                } else if (*is_arm_enable && big_yaw.get_state() != 0 && big_yaw.get_state() != 1) {
                    yaw_command = big_yaw.dm_clear_error_command();
                } else if (!*is_arm_enable) {
                    yaw_command = big_yaw.dm_close_command();
                } else if (*is_arm_enable && big_yaw.get_state() == 0) {
                    yaw_command = big_yaw.dm_enable_command();

                } else {
                    yaw_command = big_yaw.generate_torque_command();
                }
                transmit_buffer_.add_can1_transmission(dm_can_id_, yaw_command);
            } else {
                command_[0] = Wheel_motors[0].generate_command();
                *leg_joint_rb_control_theta_error =
                    normalize_angle(*leg_rb_target_theta_ - Leg_ecd[0].get_angle());
                command_[1] = Leg_Motors[0].generate_command();
                command_[2] = 0;
                command_[3] = 0;
                transmit_buffer_.add_can2_transmission(0x200, std::bit_cast<uint64_t>(command_));
                command_[0] = Wheel_motors[1].generate_command();
                *leg_joint_rf_control_theta_error =
                    normalize_angle(*leg_rf_target_theta_ - Leg_ecd[1].get_angle());
                command_[1] = Leg_Motors[1].generate_command();
                command_[2] = Omni_Motors.generate_command();
                command_[3] = 0;
                transmit_buffer_.add_can1_transmission(0x200, std::bit_cast<uint64_t>(command_));
            }
            turn = !turn;

            transmit_buffer_.trigger_transmission();
        }

    protected:
        void can1_receive_callback(
            uint32_t can_id, uint64_t can_data, bool is_extended_can_id,
            bool is_remote_transmission, uint8_t can_data_length) override {
            if (is_extended_can_id || is_remote_transmission || can_data_length < 8) [[unlikely]]
                return;

            if (can_id == 0x201) {
                Wheel_motors[1].store_status(can_data);
            }
            if (can_id == 0x202) {
                Leg_Motors[1].store_status(can_data);
            }
            if (can_id == 0x203) {
                Omni_Motors.store_status(can_data);
            }
            if (can_id == 0x206) {
                Steering_motors[1].store_status(can_data);
            }
            if (can_id == 0x320) {
                Leg_ecd[1].store_status(can_data);
            }
            if (can_id == dm_can_id_) {
                big_yaw.store_status(can_data);
            }
        }
        void can2_receive_callback(
            uint32_t can_id, uint64_t can_data, bool is_extended_can_id,
            bool is_remote_transmission, uint8_t can_data_length) override {
            if (is_extended_can_id || is_remote_transmission || can_data_length < 8) [[unlikely]] {
                return;
            }
            if (can_id == 0x201) {
                Wheel_motors[0].store_status(can_data);
            }
            if (can_id == 0x202) {
                Leg_Motors[0].store_status(can_data);
            }
            if (can_id == 0x205) {
                Steering_motors[0].store_status(can_data);
            }
            if (can_id == 0x322) {
                Leg_ecd[0].store_status(can_data);
            }
        }

    private:
        librmcs::client::CBoard::TransmitBuffer transmit_buffer_;
        std::thread event_thread_;
        device::DjiMotor Steering_motors[2];
        device::DjiMotor Wheel_motors[2];
        device::DjiMotor Omni_Motors;
        device::DjiMotor Leg_Motors[2];
        device::Encoder Leg_ecd[2];
        device::DMMotor big_yaw;
        uint32_t dm_can_id_{0};
        bool force_dm_enable_{false};

        InputInterface<double> leg_rf_target_theta_;
        InputInterface<double> leg_rb_target_theta_;
        InputInterface<bool> is_arm_enable;

        OutputInterface<double> leg_joint_rb_control_theta_error;
        OutputInterface<double> leg_joint_rf_control_theta_error;

    };
    std::unique_ptr<RightBoard> rightboard_;
};

} // namespace rmcs_core::hardware
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::Engineer, rmcs_executor::Component)
