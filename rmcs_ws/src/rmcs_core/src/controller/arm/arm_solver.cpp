#include "controller/pid/pid_calculator.hpp"
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rmcs_executor/component.hpp>
#include <string>
#include <tuple>
#include <unordered_set>
namespace rmcs_core::controller::arm {

class ArmSolver final
    : public rmcs_executor::Component
    , public rclcpp::Node {

    static constexpr std::size_t num_axis = 6;
    static constexpr std::size_t total_axis = num_axis * 2;
    using TorqueVec = Eigen::Array<double, total_axis, 1>;

public:
    explicit ArmSolver()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , left_joint_angle_pid_controller{
              pid::PidCalculator(500.0, 0.0, 0.0), // joint_1
              pid::PidCalculator(200.0, 0.0, 0.0), // joint_2
              pid::PidCalculator(800.0, 0.0, 10.0), // joint_3
              pid::PidCalculator(250.0, 0.0, 1.0), // joint_4
              pid::PidCalculator(600.0, 0.0, 10.0), // joint_5
              pid::PidCalculator(200.0, 0.0, 1.0), // joint_6
          }
        , left_joint_vel_pid_controller{
              pid::PidCalculator(0.3, 0.0, 0.0), // joint_1
              pid::PidCalculator(1.3, 0.0, 0.00), // joint_2
              pid::PidCalculator(0.6, 0.0, 0.004), // joint_3
              pid::PidCalculator(0.65, 0.0, 0.002), // joint_4
              pid::PidCalculator(0.121, 0.0, 0.004), // joint_5
              pid::PidCalculator(0.01400, 0.0, 0.004), // joint_6
          }
        , right_joint_angle_pid_controller{
              pid::PidCalculator(500.0, 0.0, 0.0), // joint_1
              pid::PidCalculator(200.0, 0.0, 0.0), // joint_2
              pid::PidCalculator(800.0, 0.0, 10.0), // joint_3
              pid::PidCalculator(250.0, 0.0, 1.0), // joint_4
              pid::PidCalculator(600.0, 0.0, 10.0), // joint_5
              pid::PidCalculator(200.0, 0.0, 1.0), // joint_6
          }
        , right_joint_vel_pid_controller{
              pid::PidCalculator(0.3, 0.0, 0.0), // joint_1
              pid::PidCalculator(1.3, 0.0, 0.00), // joint_2
              pid::PidCalculator(0.6, 0.0, 0.004), // joint_3
              pid::PidCalculator(0.65, 0.0, 0.002), // joint_4
              pid::PidCalculator(0.121, 0.0, 0.004), // joint_5
              pid::PidCalculator(0.01400, 0.0, 0.004), // joint_6
          } {
        for (std::size_t i = 0; i < num_axis; ++i) {
            const std::string left_joint_prefix = "/left_arm/joint_" + std::to_string(i + 1);
            register_input(left_joint_prefix + "/theta", left_joint_theta[i]);
            register_input(left_joint_prefix + "/target_theta", left_joint_target_theta[i]);
            register_input(left_joint_prefix + "/lower_limit", left_joint_lower_limit[i]);
            register_input(left_joint_prefix + "/upper_limit", left_joint_upper_limit[i]);
            register_input(left_joint_prefix + "/velocity", left_joint_velocity[i]);
            register_input(left_joint_prefix + "/friction", left_joint_friction[i]);
            register_output(left_joint_prefix + "/motor/control_torque", left_joint_control_torque[i], NAN);

            const std::string right_joint_prefix = "/right_arm/joint_" + std::to_string(i + 1);
            register_input(right_joint_prefix + "/theta", right_joint_theta[i]);
            register_input(right_joint_prefix + "/target_theta", right_joint_target_theta[i]);
            register_input(right_joint_prefix + "/lower_limit", right_joint_lower_limit[i]);
            register_input(right_joint_prefix + "/upper_limit", right_joint_upper_limit[i]);
            register_input(right_joint_prefix + "/velocity", right_joint_velocity[i]);
            register_input(right_joint_prefix + "/friction", right_joint_friction[i]);
            register_output(right_joint_prefix + "/motor/control_torque", right_joint_control_torque[i], NAN);
        }

        for (std::size_t i = 0; i < num_axis; ++i) {
            const std::string left_link_prefix = "/left_arm/link_" + std::to_string(i + 1);
            register_input(left_link_prefix + "/mass", left_link_mass[i]);
            register_input(left_link_prefix + "/com", left_link_com[i]);
            register_input(left_link_prefix + "/length", left_link_length[i]);

            const std::string right_link_prefix = "/right_arm/link_" + std::to_string(i + 1);
            register_input(right_link_prefix + "/mass", right_link_mass[i]);
            register_input(right_link_prefix + "/com", right_link_com[i]);
            register_input(right_link_prefix + "/length", right_link_length[i]);
        }

        register_input("urdf_loaded", is_loaded);
        register_input("/left_arm/joint_4/position", left_joint4_position);
        register_input("/right_arm/joint_4/position", right_joint4_position);
        register_input("/arm/enable_flag", is_arm_enable);

        const auto list = this->get_parameter("controller_list").as_string_array();
        load_controller_list(list);
    }

    void update() override {
        if (!*is_loaded)
            return;
        TorqueVec tau_cmd;
        tau_cmd.setZero();
        if (*is_arm_enable) {
            if (!last_arm_enable_) {
                for (auto& pid : left_joint_angle_pid_controller)
                    pid.reset();
                for (auto& pid : left_joint_vel_pid_controller)
                    pid.reset();
                for (auto& pid : right_joint_angle_pid_controller)
                    pid.reset();
                for (auto& pid : right_joint_vel_pid_controller)
                    pid.reset();
            }
            for (auto fn : controller_list) {
                tau_cmd += (this->*fn)();
            }
        } else {
            tau_cmd = calculate_zero_torque();
        }
        last_arm_enable_ = *is_arm_enable;
        for (std::size_t i = 0; i < num_axis; ++i) {
            *left_joint_control_torque[i] = tau_cmd(i);
            *right_joint_control_torque[i] = tau_cmd(i + num_axis);
        }
    }

private:
    using controller_type = TorqueVec (ArmSolver::*)();

    template <typename ThetaArr, typename TargetArr, typename LowerArr, typename UpperArr,
              typename VelArr>
    static TorqueVec calculate_side_pid(
        const ThetaArr& joint_theta, const TargetArr& joint_target_theta, const LowerArr& joint_lower_limit,
        const UpperArr& joint_upper_limit, const VelArr& joint_velocity,
        std::array<pid::PidCalculator, num_axis>& angle_pid,
        std::array<pid::PidCalculator, num_axis>& vel_pid, std::size_t offset) {
        (void)offset;
        auto clamp_target_theta = [&](std::size_t idx, double target_theta) {
            const double lower_limit    = *joint_lower_limit[idx];
            const double upper_limit    = *joint_upper_limit[idx];
            return std::clamp(target_theta, lower_limit, upper_limit);
        };

        TorqueVec tau_pid;
        tau_pid.setZero();
        for (std::size_t i = 0; i < num_axis; ++i) {
            const double current_theta = *joint_theta[i];
            const double target_theta  = clamp_target_theta(i, *joint_target_theta[i]);
            const double current_vel   = *joint_velocity[i];
            const double angle_error   = normalize_angle(target_theta - current_theta);
            const double target_vel    = angle_pid[i].update(angle_error);
            const double vel_error     = target_vel - current_vel;
            tau_pid(i)                 = vel_pid[i].update(vel_error);
        }
        return tau_pid;
    }

    template <typename VelArr, typename FArr>
    static TorqueVec calculate_side_friction(
        const VelArr& joint_velocity, const FArr& joint_friction) {
        TorqueVec joint_vel, tau_c;
        for (std::size_t i = 0; i < num_axis; ++i) {
            joint_vel(i) = *joint_velocity[i];
            tau_c(i)     = *joint_friction[i];
        }

        TorqueVec speed_threshold;
        speed_threshold << 0.6, 0.2, 0.5, 0.6, 0.6, 0.6;

        TorqueVec tau_f = tau_c * (joint_vel / speed_threshold).tanh();
        tau_f(0) = 0.0;
        tau_f(4) = 0.0;
        tau_f(5) = 0.0;
        return tau_f;
    }

    template <typename ThetaArr, typename MassArr, typename LenArr, typename ComArr, typename PositionIfc>
    static TorqueVec calculate_side_gravity(
        const ThetaArr& joint_theta, const MassArr& link_mass, const LenArr& link_length,
        const ComArr& link_com, const PositionIfc& joint4_position) {
        static constexpr double g       = 9.81;
        static constexpr double reverse = -1.0;
        const double theta_1            = -(*joint_theta[1]);
        const double theta_2            = -*joint_theta[2] + std::numbers::pi / 2.0;
        const double theta_4            = -*joint_theta[3];
        const double theta_3            = -*joint_theta[4];

        const double mass_1 = *link_mass[1];
        const double mass_2 = (*link_mass[3] + *link_mass[2]);
        const double mass_3 = (*link_mass[4] + *link_mass[5]);

        const double l_1m     = link_com[1]->y();
        const double l_2m     = ((link_com[2]->y() * (*link_mass[2]))
                                 + ((joint4_position->y() + link_com[3]->z()) * (*link_mass[3])))
                              / ((*link_mass[2] + *link_mass[3]));
        constexpr double l_3m = 0.08;

        const double l1  = *link_length[1];
        const double l2  = *link_length[2];
        const double s12 = sin(theta_1 + theta_2);

        const double x     = sin(theta_3) * cos(theta_4);
        const double phi   = std::asin(std::clamp(x, -1.0, 1.0));
        const double denom = std::sqrt(std::max(0.0, 1.0 - x * x));

        const double k_5 = (denom > 0.0) ? ((cos(theta_3) * cos(theta_4)) / denom) : 0.0;
        const double k   = l_3m * sin(theta_1 + theta_2 + phi);

        const double joint_5_tau_g = (-k * mass_3 * k_5) * g;
        const double joint_4_tau_g = (-mass_3 * l_3m * sin(theta_3) * sin(theta_4) * s12) * g;
        const double joint_3_tau_g = (-l_2m * s12 * mass_2 - (l2 * s12 + k) * mass_3) * g;

        const double k_2          = -l_1m * sin(theta_1) * mass_1;
        const double j_2          = -l1 * sin(theta_1) - l_2m * s12;
        const double i_2          = -(l1 * sin(theta_1) + l2 * s12 + k);
        const double joint2_tau_g = (k_2 + j_2 * mass_2 + i_2 * mass_3) * g;

        TorqueVec tau_g;
        tau_g.setZero();
        tau_g(1) = reverse * joint2_tau_g;
        tau_g(2) = reverse * joint_3_tau_g;
        tau_g(3) = joint_4_tau_g;
        tau_g(4) = reverse * joint_5_tau_g;
        return tau_g;
    }

     static double normalize_angle(double angle) {
        angle = std::fmod(angle + M_PI, 2 * M_PI);
        return angle < 0 ? angle + M_PI : angle - M_PI;
    }

    TorqueVec calculate_pid() {
        TorqueVec tau_pid;
        tau_pid.setZero();
        tau_pid.head(num_axis) = calculate_side_pid(
            left_joint_theta, left_joint_target_theta, left_joint_lower_limit, left_joint_upper_limit,
            left_joint_velocity, left_joint_angle_pid_controller, left_joint_vel_pid_controller, 0);
        tau_pid.tail(num_axis) = calculate_side_pid(
            right_joint_theta, right_joint_target_theta, right_joint_lower_limit, right_joint_upper_limit,
            right_joint_velocity, right_joint_angle_pid_controller, right_joint_vel_pid_controller, num_axis);
        return tau_pid;
    }
    TorqueVec calculate_friction_compensation() {
        TorqueVec tau_f;
        tau_f.setZero();
        tau_f.head(num_axis) = calculate_side_friction(left_joint_velocity, left_joint_friction);
        tau_f.tail(num_axis) = calculate_side_friction(right_joint_velocity, right_joint_friction);
        return tau_f;
    }

    TorqueVec calculate_gravity_compensation() {
        TorqueVec tau_g;
        tau_g.setZero();
        tau_g.head(num_axis) = calculate_side_gravity(
            left_joint_theta, left_link_mass, left_link_length, left_link_com, left_joint4_position);
        tau_g.tail(num_axis) = calculate_side_gravity(
            right_joint_theta, right_link_mass, right_link_length, right_link_com, right_joint4_position);
        return tau_g;
    }
    TorqueVec calculate_zero_torque() {
        TorqueVec tau;
        tau.fill(NAN);
        return tau;
    }
    
    static constexpr std::array<std::tuple<std::string_view, controller_type>, 4> term_table_{
        {{"gravity", &ArmSolver::calculate_gravity_compensation},
         {"pid", &ArmSolver::calculate_pid},
         {"friction", &ArmSolver::calculate_friction_compensation},
         {"zero_torque", &ArmSolver::calculate_zero_torque}}
    };

    std::vector<controller_type> controller_list;

    void load_controller_list(const std::vector<std::string>& list) {
        controller_list.clear();
        controller_list.reserve(list.size());
        // record's string_views point into list's elements; list must outlive record
        std::unordered_set<std::string_view> record;
        record.reserve(list.size());

        for (const auto& l : list) {
            const std::string_view sv{l};

            if (!record.insert(sv).second)
                continue;

            bool matched = false;
            for (const auto& [name, fn] : term_table_) {
                if (sv == name) {
                    controller_list.push_back(fn);
                    matched = true;
                    break;
                }
            }

            if (!matched) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "Unknown enable_terms entry: '%s' (allowed: gravity, pid, friction, zero_torque)", l.c_str());
            }
        }
    }
    std::array<pid::PidCalculator, num_axis> left_joint_angle_pid_controller;
    std::array<pid::PidCalculator, num_axis> left_joint_vel_pid_controller;
    std::array<pid::PidCalculator, num_axis> right_joint_angle_pid_controller;
    std::array<pid::PidCalculator, num_axis> right_joint_vel_pid_controller;

    std::array<OutputInterface<double>, num_axis> left_joint_control_torque;
    std::array<OutputInterface<double>, num_axis> right_joint_control_torque;

    std::array<InputInterface<double>, num_axis> left_joint_target_theta;
    std::array<InputInterface<double>, num_axis> left_joint_lower_limit;
    std::array<InputInterface<double>, num_axis> left_joint_upper_limit;
    std::array<InputInterface<double>, num_axis> left_joint_friction;
    std::array<InputInterface<double>, num_axis> left_joint_velocity;
    std::array<InputInterface<double>, num_axis> left_joint_theta;
    std::array<InputInterface<double>, num_axis> left_link_mass;
    std::array<InputInterface<double>, num_axis> left_link_length;
    std::array<InputInterface<Eigen::Vector3d>, num_axis> left_link_com;

    std::array<InputInterface<double>, num_axis> right_joint_target_theta;
    std::array<InputInterface<double>, num_axis> right_joint_lower_limit;
    std::array<InputInterface<double>, num_axis> right_joint_upper_limit;
    std::array<InputInterface<double>, num_axis> right_joint_friction;
    std::array<InputInterface<double>, num_axis> right_joint_velocity;
    std::array<InputInterface<double>, num_axis> right_joint_theta;
    std::array<InputInterface<double>, num_axis> right_link_mass;
    std::array<InputInterface<double>, num_axis> right_link_length;
    std::array<InputInterface<Eigen::Vector3d>, num_axis> right_link_com;

    InputInterface<Eigen::Vector3d> left_joint4_position;
    InputInterface<Eigen::Vector3d> right_joint4_position;
    InputInterface<bool> is_arm_enable;
    bool last_arm_enable_ = false;

    InputInterface<bool> is_loaded;

};

} // namespace rmcs_core::controller::arm

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rmcs_core::controller::arm::ArmSolver, rmcs_executor::Component)
