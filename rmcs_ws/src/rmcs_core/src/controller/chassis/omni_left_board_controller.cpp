#include <array>
#include <cmath>

#include <eigen3/Eigen/Dense>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>

#include "controller/pid/pid_calculator.hpp"

namespace rmcs_core::controller::chassis {

class OmniLeftBoardController final
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    OmniLeftBoardController()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , wheel_pid_{
              pid::PidCalculator(
                  get_parameter("wheel_1_kp").as_double(), get_parameter("wheel_1_ki").as_double(),
                  get_parameter("wheel_1_kd").as_double()),
              pid::PidCalculator(
                  get_parameter("wheel_2_kp").as_double(), get_parameter("wheel_2_ki").as_double(),
                  get_parameter("wheel_2_kd").as_double()),
              pid::PidCalculator(
                  get_parameter("wheel_3_kp").as_double(), get_parameter("wheel_3_ki").as_double(),
                  get_parameter("wheel_3_kd").as_double()),
              pid::PidCalculator(
                  get_parameter("wheel_4_kp").as_double(), get_parameter("wheel_4_ki").as_double(),
                  get_parameter("wheel_4_kd").as_double())} {
        register_input("/remote/joystick/left", joystick_left_);
        register_input("/remote/joystick/right", joystick_right_);
        register_input("/remote/switch/left", switch_left_);
        register_input("/remote/switch/right", switch_right_);

        register_input("/steering/wheel/lf/velocity", wheel_lf_velocity_);
        register_input("/steering/wheel/lb/velocity", wheel_lb_velocity_);
        register_input("/leg/joint/lf/velocity", wheel_rf_velocity_);
        register_input("/leg/joint/lb/velocity", wheel_rb_velocity_);

        register_input("/leg/encoder/lf/angle", leg_lf_angle_);
        register_input("/leg/encoder/lb/angle", leg_lb_angle_);

        register_output("/steering/wheel/lf/control_torque", wheel_lf_control_torque_, 0.0);
        register_output("/steering/wheel/lb/control_torque", wheel_lb_control_torque_, 0.0);
        register_output("/leg/joint/lf/control_torque", wheel_rf_control_torque_, 0.0);
        register_output("/leg/joint/lb/control_torque", wheel_rb_control_torque_, 0.0);

        register_output("/steering/steering/lf/control_torque", steering_lf_control_torque_, 0.0);
        register_output("/steering/steering/lb/control_torque", steering_lb_control_torque_, 0.0);
        register_output("/leg/omni/l/control_torque", omni_l_control_torque_, 0.0);

        register_output("/leg/joint/lf/target_theta", leg_lf_target_theta_, 0.0);
        register_output("/leg/joint/lb/target_theta", leg_lb_target_theta_, 0.0);

        register_output("/chassis/omni/wheel_1/target_velocity", wheel_target_velocity_[0], 0.0);
        register_output("/chassis/omni/wheel_2/target_velocity", wheel_target_velocity_[1], 0.0);
        register_output("/chassis/omni/wheel_3/target_velocity", wheel_target_velocity_[2], 0.0);
        register_output("/chassis/omni/wheel_4/target_velocity", wheel_target_velocity_[3], 0.0);

        register_output("/chassis/omni/x", x_output_, 0.0);
        register_output("/chassis/omni/y", y_output_, 0.0);
        register_output("/chassis/omni/w", w_output_, 0.0);

        for (auto& pid : wheel_pid_) {
            pid.output_min = get_parameter("torque_min").as_double();
            pid.output_max = get_parameter("torque_max").as_double();
        }
    }

    void update() override {
        *steering_lf_control_torque_ = 0.0;
        *steering_lb_control_torque_ = 0.0;
        *omni_l_control_torque_      = 0.0;
        *leg_lf_target_theta_        = *leg_lf_angle_;
        *leg_lb_target_theta_        = *leg_lb_angle_;

        if (*switch_left_ == rmcs_msgs::Switch::DOWN && *switch_right_ == rmcs_msgs::Switch::DOWN) {
            reset_and_stop();
            return;
        }

        const double vx_gain = get_parameter("vx_gain").as_double();
        const double vy_gain = get_parameter("vy_gain").as_double();
        const double wz_gain = get_parameter("wz_gain").as_double();

        const double x = joystick_left_->x() * vx_gain;
        const double y = joystick_left_->y() * vy_gain;
        const double w = joystick_right_->y() * wz_gain;

        *x_output_ = x;
        *y_output_ = y;
        *w_output_ = w;

        const std::array<double, 4> target_velocity{
            y - x - w,
            y + x - w,
            -y - x - w,
            -y + x - w,
        };

        for (std::size_t i = 0; i < target_velocity.size(); ++i) {
            *wheel_target_velocity_[i] = target_velocity[i];
        }

        const std::array<double, 4> measured_velocity{
            *wheel_lf_velocity_,
            *wheel_lb_velocity_,
            *wheel_rf_velocity_,
            *wheel_rb_velocity_,
        };

        *wheel_lf_control_torque_ = wheel_pid_[0].update(target_velocity[0] - measured_velocity[0]);
        *wheel_lb_control_torque_ = wheel_pid_[1].update(target_velocity[1] - measured_velocity[1]);
        *wheel_rf_control_torque_ = wheel_pid_[2].update(target_velocity[2] - measured_velocity[2]);
        *wheel_rb_control_torque_ = wheel_pid_[3].update(target_velocity[3] - measured_velocity[3]);
    }

private:
    void reset_and_stop() {
        for (auto& pid : wheel_pid_) {
            pid.reset();
        }
        *x_output_ = 0.0;
        *y_output_ = 0.0;
        *w_output_ = 0.0;
        for (auto& output : wheel_target_velocity_) {
            *output = 0.0;
        }
        *wheel_lf_control_torque_ = 0.0;
        *wheel_lb_control_torque_ = 0.0;
        *wheel_rf_control_torque_ = 0.0;
        *wheel_rb_control_torque_ = 0.0;
    }

    InputInterface<Eigen::Vector2d> joystick_left_;
    InputInterface<Eigen::Vector2d> joystick_right_;
    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<rmcs_msgs::Switch> switch_right_;

    InputInterface<double> wheel_lf_velocity_;
    InputInterface<double> wheel_lb_velocity_;
    InputInterface<double> wheel_rf_velocity_;
    InputInterface<double> wheel_rb_velocity_;

    InputInterface<double> leg_lf_angle_;
    InputInterface<double> leg_lb_angle_;

    OutputInterface<double> wheel_lf_control_torque_;
    OutputInterface<double> wheel_lb_control_torque_;
    OutputInterface<double> wheel_rf_control_torque_;
    OutputInterface<double> wheel_rb_control_torque_;

    OutputInterface<double> steering_lf_control_torque_;
    OutputInterface<double> steering_lb_control_torque_;
    OutputInterface<double> omni_l_control_torque_;

    OutputInterface<double> leg_lf_target_theta_;
    OutputInterface<double> leg_lb_target_theta_;

    std::array<OutputInterface<double>, 4> wheel_target_velocity_;
    OutputInterface<double> x_output_;
    OutputInterface<double> y_output_;
    OutputInterface<double> w_output_;

    std::array<pid::PidCalculator, 4> wheel_pid_;
};

} // namespace rmcs_core::controller::chassis

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::chassis::OmniLeftBoardController, rmcs_executor::Component)
