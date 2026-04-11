#include <array>
#include <cmath>

#include <eigen3/Eigen/Dense>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>

namespace rmcs_core::controller::chassis {

class OmniLeftBoardDMController final
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    OmniLeftBoardDMController()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        register_input("/remote/joystick/left", joystick_left_);
        register_input("/remote/joystick/right", joystick_right_);
        register_input("/remote/switch/left", switch_left_);
        register_input("/remote/switch/right", switch_right_);

        for (std::size_t i = 0; i < wheel_angle_.size(); ++i) {
            register_input(
                "/chassis/omni/wheel_" + std::to_string(i + 1) + "/motor/angle", wheel_angle_[i]);
            register_output(
                "/chassis/omni/wheel_" + std::to_string(i + 1) + "/target_theta",
                wheel_target_theta_[i], 0.0);
            register_output(
                "/chassis/omni/wheel_" + std::to_string(i + 1) + "/target_delta",
                wheel_target_delta_[i], 0.0);
        }
        register_output("/chassis/enable_flag", enable_flag_, false);
        register_output("/chassis/omni/x", x_output_, 0.0);
        register_output("/chassis/omni/y", y_output_, 0.0);
        register_output("/chassis/omni/w", w_output_, 0.0);
    }

    void update() override {
        const bool enabled =
            !(*switch_left_ == rmcs_msgs::Switch::DOWN && *switch_right_ == rmcs_msgs::Switch::DOWN);

        if (!initialized_) {
            if (feedback_ready()) {
                latch_targets_to_feedback();
                initialized_ = true;
            } else {
                reset_outputs();
                return;
            }
        }

        if (!enabled) {
            latch_targets_to_feedback();
            *enable_flag_ = false;
            reset_outputs();
            return;
        }

        if (!feedback_ready()) {
            *enable_flag_ = false;
            reset_outputs();
            return;
        }

        const double scale = get_parameter("integration_scale").as_double();
        const double x      = joystick_left_->x() * scale;
        const double y      = joystick_left_->y() * scale;
        const double w      = joystick_right_->y() * scale;

        const std::array<double, 4> delta{
            y - x - w,
            y + x - w,
            -y - x - w,
            -y + x - w,
        };

        *enable_flag_ = true;
        *x_output_    = x;
        *y_output_    = y;
        *w_output_    = w;

        for (std::size_t i = 0; i < delta.size(); ++i) {
            *wheel_target_delta_[i] = delta[i];
            *wheel_target_theta_[i] += delta[i];
        }
    }

private:
    void latch_targets_to_feedback() {
        for (std::size_t i = 0; i < wheel_angle_.size(); ++i) {
            if (std::isfinite(*wheel_angle_[i])) {
                *wheel_target_theta_[i] = *wheel_angle_[i];
            }
        }
    }

    bool feedback_ready() const {
        std::vector<int64_t> indices;
        get_parameter("required_feedback_indices", indices);
        for (const auto index : indices) {
            if (index < 0 || static_cast<std::size_t>(index) >= wheel_angle_.size())
                continue;
            if (!std::isfinite(*wheel_angle_[static_cast<std::size_t>(index)])) {
                return false;
            }
        }
        return true;
    }

    void reset_outputs() {
        *x_output_ = 0.0;
        *y_output_ = 0.0;
        *w_output_ = 0.0;
        for (auto& delta : wheel_target_delta_) {
            *delta = 0.0;
        }
    }

    InputInterface<Eigen::Vector2d> joystick_left_;
    InputInterface<Eigen::Vector2d> joystick_right_;
    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<rmcs_msgs::Switch> switch_right_;
    std::array<InputInterface<double>, 4> wheel_angle_{};

    std::array<OutputInterface<double>, 4> wheel_target_theta_{};
    std::array<OutputInterface<double>, 4> wheel_target_delta_{};
    OutputInterface<bool> enable_flag_;
    OutputInterface<double> x_output_;
    OutputInterface<double> y_output_;
    OutputInterface<double> w_output_;

    bool initialized_{false};
};

} // namespace rmcs_core::controller::chassis

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::chassis::OmniLeftBoardDMController, rmcs_executor::Component)
