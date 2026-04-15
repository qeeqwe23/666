#include <array>
#include <bit>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include <librmcs/client/cboard.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

#include "hardware/device/dm_motor.hpp"

namespace rmcs_core::hardware {

class LeftBoardOmniDM final
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    LeftBoardOmniDM()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , command_component_(
              create_partner_component<CommandComponent>(get_component_name() + "_command", *this))
        , board_(
              *this,
              *command_component_,
              static_cast<int>(resolve_usb_pid())) {}

    void update() override { board_.update(); }
    void command() { board_.command(); }

private:
    int64_t resolve_usb_pid() {
        if (has_parameter("left_board_usb_pid")) {
            return get_parameter("left_board_usb_pid").as_int();
        }
        return get_parameter("usb_pid").as_int();
    }

    class CommandComponent : public rmcs_executor::Component {
    public:
        explicit CommandComponent(LeftBoardOmniDM& parent)
            : parent_(parent) {}

        void update() override { parent_.command(); }

    private:
        LeftBoardOmniDM& parent_;
    };

    class Board final : private librmcs::client::CBoard {
    public:
        Board(
            LeftBoardOmniDM& parent, CommandComponent& command_component, int usb_pid)
            : librmcs::client::CBoard(usb_pid)
            , logger_(parent.get_logger())
            , wheels{{{parent, command_component, "/chassis/omni/wheel_1/motor"},
                      {parent, command_component, "/chassis/omni/wheel_2/motor"},
                      {parent, command_component, "/chassis/omni/wheel_3/motor"},
                      {parent, command_component, "/chassis/omni/wheel_4/motor"}}}
            , transmit_buffer_(*this, 32)
            , event_thread_([this]() { handle_events(); }) {
            command_component.register_input("/chassis/enable_flag", enable_flag_input_);
            for (std::size_t i = 0; i < wheel_target_theta_.size(); ++i) {
                command_component.register_input(
                    "/chassis/omni/wheel_" + std::to_string(i + 1) + "/target_theta",
                    wheel_target_theta_[i]);
            }

            declare_if_needed(parent, "wheel_dm_can_ids", rclcpp::ParameterValue{std::vector<int64_t>{}});
            declare_if_needed(parent, "wheel_force_dm_enable", rclcpp::ParameterValue{false});
            declare_if_needed(parent, "wheel_feedback_settle_cycles", rclcpp::ParameterValue{50});
            declare_if_needed(parent, "wheel_mit_p_max", rclcpp::ParameterValue{12.5});
            declare_if_needed(parent, "wheel_mit_v_max", rclcpp::ParameterValue{30.0});
            declare_if_needed(parent, "wheel_mit_kp_max", rclcpp::ParameterValue{10.0});
            declare_if_needed(parent, "wheel_mit_kd_max", rclcpp::ParameterValue{10.0});
            declare_if_needed(parent, "wheel_mit_t_max", rclcpp::ParameterValue{10.0});
            declare_if_needed(parent, "wheel_mit_vel", rclcpp::ParameterValue{0.0});
            declare_if_needed(parent, "wheel_mit_kp", rclcpp::ParameterValue{0.6});
            declare_if_needed(parent, "wheel_mit_kd", rclcpp::ParameterValue{0.1});
            declare_if_needed(parent, "wheel_mit_torque", rclcpp::ParameterValue{0.0});
            declare_if_needed(parent, "wheel_joint_mit_p_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed(parent, "wheel_joint_mit_v_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed(parent, "wheel_joint_mit_kp_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed(parent, "wheel_joint_mit_kd_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed(parent, "wheel_joint_mit_t_maxs", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed(parent, "wheel_joint_mit_vels", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed(parent, "wheel_joint_mit_kps", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed(parent, "wheel_joint_mit_kds", rclcpp::ParameterValue{std::vector<double>{}});
            declare_if_needed(parent, "wheel_joint_mit_torques", rclcpp::ParameterValue{std::vector<double>{}});

            const auto wheel_ids = parent.get_parameter("wheel_dm_can_ids").as_integer_array();
            for (std::size_t i = 0; i < wheel_can_ids_.size(); ++i) {
                wheel_can_ids_[i] = i < wheel_ids.size() ? static_cast<uint32_t>(wheel_ids[i]) : 0U;
                // RCLCPP_INFO(
                //     logger_,
                //     "wheel_%zu configured with can_id=%u",
                //     i + 1,
                //     wheel_can_ids_[i]);
            }

            force_dm_enable_ = parent.get_parameter("wheel_force_dm_enable").as_bool();
            feedback_settle_cycles_ = static_cast<std::size_t>(
                parent.get_parameter("wheel_feedback_settle_cycles").as_int());

            mit_p_max_  = parent.get_parameter("wheel_mit_p_max").as_double();
            mit_v_max_  = parent.get_parameter("wheel_mit_v_max").as_double();
            mit_kp_max_ = parent.get_parameter("wheel_mit_kp_max").as_double();
            mit_kd_max_ = parent.get_parameter("wheel_mit_kd_max").as_double();
            mit_t_max_  = parent.get_parameter("wheel_mit_t_max").as_double();
            mit_vel_    = parent.get_parameter("wheel_mit_vel").as_double();
            mit_kp_     = parent.get_parameter("wheel_mit_kp").as_double();
            mit_kd_     = parent.get_parameter("wheel_mit_kd").as_double();
            mit_torque_ = parent.get_parameter("wheel_mit_torque").as_double();

            joint_mit_p_max_.fill(mit_p_max_);
            joint_mit_v_max_.fill(mit_v_max_);
            joint_mit_kp_max_.fill(mit_kp_max_);
            joint_mit_kd_max_.fill(mit_kd_max_);
            joint_mit_t_max_.fill(mit_t_max_);
            joint_mit_vel_.fill(mit_vel_);
            joint_mit_kp_.fill(mit_kp_);
            joint_mit_kd_.fill(mit_kd_);
            joint_mit_torque_.fill(mit_torque_);

            load_array_override(parent, "wheel_joint_mit_p_maxs", joint_mit_p_max_);
            load_array_override(parent, "wheel_joint_mit_v_maxs", joint_mit_v_max_);
            load_array_override(parent, "wheel_joint_mit_kp_maxs", joint_mit_kp_max_);
            load_array_override(parent, "wheel_joint_mit_kd_maxs", joint_mit_kd_max_);
            load_array_override(parent, "wheel_joint_mit_t_maxs", joint_mit_t_max_);
            load_array_override(parent, "wheel_joint_mit_vels", joint_mit_vel_);
            load_array_override(parent, "wheel_joint_mit_kps", joint_mit_kp_);
            load_array_override(parent, "wheel_joint_mit_kds", joint_mit_kd_);
            load_array_override(parent, "wheel_joint_mit_torques", joint_mit_torque_);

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

        ~Board() final {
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
                if (!wheels[i].has_feedback()) {
                    ++no_feedback_cycles_[i];
                    if (no_feedback_cycles_[i] % 1000 == 0) {
                        RCLCPP_WARN(
                            logger_,
                            "wheel_%zu still has no feedback after %zu command cycles (can_id=%u)",
                            i + 1,
                            no_feedback_cycles_[i],
                            wheel_can_ids_[i]);
                    }
                } else {
                    no_feedback_cycles_[i] = 0;
                }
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
                    if (!feedback_seen_[i]) {
                        feedback_seen_[i] = true;
                        // RCLCPP_INFO(
                        //     logger_,
                        //     "wheel_%zu received first CAN feedback on can1 (can_id=%u)",
                        //     i + 1,
                        //     can_id);
                    }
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
                    if (!feedback_seen_[i]) {
                        feedback_seen_[i] = true;
                        // RCLCPP_INFO(
                        //     logger_,
                        //     "wheel_%zu received first CAN feedback on can2 (can_id=%u)",
                        //     i + 1,
                        //     can_id);
                    }
                    return;
                }
            }
        }

    private:
        static void declare_if_needed(
            LeftBoardOmniDM& parent, const std::string& name, const rclcpp::ParameterValue& value) {
            if (!parent.has_parameter(name)) {
                parent.declare_parameter(name, value);
            }
        }

        static void load_array_override(
            LeftBoardOmniDM& parent, const std::string& name, std::array<double, 4>& out) {
            const auto arr = parent.get_parameter(name).as_double_array();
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
        std::array<bool, 4> feedback_seen_{};
        std::array<std::size_t, 4> no_feedback_cycles_{};
        bool force_dm_enable_{false};
        std::size_t feedback_settle_cycles_{50};
        std::array<std::size_t, 4> settle_cycles_left_{};

        double mit_p_max_{12.5};
        double mit_v_max_{30.0};
        double mit_kp_max_{10.0};
        double mit_kd_max_{10.0};
        double mit_t_max_{10.0};
        double mit_vel_{0.0};
        double mit_kp_{0.6};
        double mit_kd_{0.1};
        double mit_torque_{0.0};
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

    std::shared_ptr<CommandComponent> command_component_;
    Board board_;
};

} // namespace rmcs_core::hardware

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::LeftBoardOmniDM, rmcs_executor::Component)
