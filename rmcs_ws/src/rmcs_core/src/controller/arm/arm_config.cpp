#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"
#include <Eigen/Dense>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <mutex>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/visibility_control.hpp>
#include <rmcs_executor/component.hpp>
#include <string>
#include <urdf/model.h>
namespace rmcs_core::controller::arm {
class ArmConfig
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    explicit ArmConfig()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , left_link{
              Link(*this, "/left_arm/link_1"), Link(*this, "/left_arm/link_2"),
              Link(*this, "/left_arm/link_3"), Link(*this, "/left_arm/link_4"),
              Link(*this, "/left_arm/link_5"), Link(*this, "/left_arm/link_6"),
          }
        , right_link{
              Link(*this, "/right_arm/link_1"), Link(*this, "/right_arm/link_2"),
              Link(*this, "/right_arm/link_3"), Link(*this, "/right_arm/link_4"),
              Link(*this, "/right_arm/link_5"), Link(*this, "/right_arm/link_6"),
          }
          , left_joint{
              Joint(*this, "/left_arm/joint_1"), Joint(*this, "/left_arm/joint_2"),
              Joint(*this, "/left_arm/joint_3"), Joint(*this, "/left_arm/joint_4"),
              Joint(*this, "/left_arm/joint_5"), Joint(*this, "/left_arm/joint_6"),
          }
          , right_joint{
              Joint(*this, "/right_arm/joint_1"), Joint(*this, "/right_arm/joint_2"),
              Joint(*this, "/right_arm/joint_3"), Joint(*this, "/right_arm/joint_4"),
              Joint(*this, "/right_arm/joint_5"), Joint(*this, "/right_arm/joint_6"),
          } {
        arm_urdf_sub = this->create_subscription<std_msgs::msg::String>(
            "/robot_description", rclcpp::QoS(1).transient_local().reliable(),
            [this](const std_msgs::msg::String::ConstSharedPtr& msg) { this->load_urdf(msg); });
        joint_states_pub =
            this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);

        for (std::size_t i = 0; i < num_axis; ++i) {
            register_input(
                "/left_arm/joint_" + std::to_string(i + 1) + "/motor/angle", joint_motor_angle[i]);
            register_input(
                "/left_arm/joint_" + std::to_string(i + 1) + "/motor/velocity", joint_motor_velocity[i]);
            register_input(
                "/left_arm/joint_" + std::to_string(i + 1) + "/motor/torque", joint_motor_torque[i]);
            register_input(
                "/right_arm/joint_" + std::to_string(i + 1) + "/motor/angle", right_joint_motor_angle[i]);
            register_input(
                "/right_arm/joint_" + std::to_string(i + 1) + "/motor/velocity", right_joint_motor_velocity[i]);
            register_input(
                "/right_arm/joint_" + std::to_string(i + 1) + "/motor/torque", right_joint_motor_torque[i]);
        }
        register_input("/left_arm/joint_2/encoder/angle", joint_encode_angle);
        register_output("urdf_loaded", is_load, false);
    };

    void update() override {
        std::lock_guard<std::mutex> lock(data_mutex_);
        for (std::size_t i = 0; i < num_axis; ++i) {
            const double angle = (i == 1) ? *joint_encode_angle : *joint_motor_angle[i];
            left_joint[i].update(angle, *joint_motor_velocity[i], *joint_motor_torque[i]);
            right_joint[i].update(
                *right_joint_motor_angle[i], *right_joint_motor_velocity[i], *right_joint_motor_torque[i]);
        }

        auto finite_or_last = [this](std::size_t index, double value) {
            if (std::isfinite(value)) {
                published_joint_positions_[index] = value;
            }
            return published_joint_positions_[index];
        };

        sensor_msgs::msg::JointState msg;
        msg.header.stamp    = this->now();
        msg.header.frame_id = "base_link";
        msg.name            = {"left_joint_1", "left_joint_2", "left_joint_3",
                               "left_joint_4", "left_joint_5", "left_joint_6",
                               "right_joint_1", "right_joint_2", "right_joint_3",
                               "right_joint_4", "right_joint_5", "right_joint_6"};
        msg.position        = {
            finite_or_last(0, *joint_motor_angle[0]),
            finite_or_last(1, *joint_encode_angle),
            finite_or_last(2, *joint_motor_angle[2]),
            finite_or_last(3, *joint_motor_angle[3]),
            finite_or_last(4, *joint_motor_angle[4]),
            finite_or_last(5, *joint_motor_angle[5]),
            finite_or_last(6, *right_joint_motor_angle[0]),
            finite_or_last(7, *right_joint_motor_angle[1]),
            finite_or_last(8, *right_joint_motor_angle[2]),
            finite_or_last(9, *right_joint_motor_angle[3]),
            finite_or_last(10, *right_joint_motor_angle[4]),
            finite_or_last(11, *right_joint_motor_angle[5])};
        joint_states_pub->publish(msg);
    }

private:
    static constexpr std::size_t num_axis = 6;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_states_pub;
    std::array<double, num_axis * 2> published_joint_positions_{};

    void modify_link_length(const urdf::Model& model) {
        left_link[0].load_length(model.getJoint("joint_2")->parent_to_joint_origin_transform.position.z);
        left_link[1].load_length(model.getJoint("joint_3")->parent_to_joint_origin_transform.position.y);
        left_link[2].load_length(model.getJoint("joint_4")->parent_to_joint_origin_transform.position.x);
        left_link[3].load_length(
            model.getJoint("joint_4")->parent_to_joint_origin_transform.position.y
            + model.getJoint("joint_5")->parent_to_joint_origin_transform.position.z);
        left_link[4].load_length(0.0);
        left_link[5].load_length(model.getJoint("joint_6")->parent_to_joint_origin_transform.position.y);
        for (std::size_t i = 0; i < num_axis; ++i) {
            right_link[i].load_length(left_link[i].get_length());
        }
    }

    class Link {
    public:
        explicit Link(rmcs_executor::Component& status_component, const std::string& name_prefix) {
            status_component.register_output(
                name_prefix + "/com", com_,
                Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN()));
            status_component.register_output(name_prefix + "/length", length_, NAN);
            status_component.register_output(
                name_prefix + "/inertia", inertia_,
                Eigen::Matrix3d::Constant(std::numeric_limits<double>::quiet_NaN()));
            status_component.register_output(name_prefix + "/mass", mass_, NAN);
        }
        double get_mass() const { return *mass_; }
        double get_length() const { return *length_; }
        Eigen::Vector3d get_com() const { return *com_; }
        Eigen::Matrix3d get_inertia() const { return *inertia_; }

        void load_parameter(const double& m, const Eigen::Vector3d& c, const Eigen::Matrix3d& I) {
            *mass_    = m;
            *com_     = c;
            *inertia_ = I;
        }
        void load_length(const double& l) { *length_ = l; }

    private:
        OutputInterface<double> length_;
        OutputInterface<double> mass_;
        OutputInterface<Eigen::Vector3d> com_;
        OutputInterface<Eigen::Matrix3d> inertia_;
    };
    class Joint {
    public:
        explicit Joint(rmcs_executor::Component& status_component, const std::string& name_prefix) {
            status_component.register_output(name_prefix + "/lower_limit", lower_limit_, NAN);
            status_component.register_output(name_prefix + "/upper_limit", upper_limit_, NAN);
            status_component.register_output(name_prefix + "/velocity_limit", velocity_limit_, NAN);
            status_component.register_output(name_prefix + "/torque_limit", torque_limit_, NAN);
            status_component.register_output(name_prefix + "/theta", theta_, NAN);
            status_component.register_output(name_prefix + "/velocity", velocity_, NAN);
            status_component.register_output(name_prefix + "/torque", torque_, NAN);
            status_component.register_output(
                name_prefix + "/position", pos_,
                Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN()));
            status_component.register_output(name_prefix + "/friction", friction_, NAN);
        }

        double get_lower_limit() const { return *lower_limit_; }
        double get_upper_limit() const { return *upper_limit_; }
        double get_velocity_limit() const { return *velocity_limit_; }
        double get_torque_limit() const { return *torque_limit_; }
        double get_angle() { return *theta_; }

        void load_parameter(
            const double& upper, const double& lower, const double& vel, const double& torque,
            const Eigen::Vector3d& pos, const double& f) {
            *lower_limit_    = lower;
            *upper_limit_    = upper;
            *velocity_limit_ = vel;
            *torque_limit_   = torque;
            *pos_            = pos;
            *friction_       = f;
        }
        void update(const double& angle, const double& vel, const double& t) {
            *theta_    = angle;
            *velocity_ = vel;
            *torque_   = t;
        };

    private:
        OutputInterface<double> lower_limit_;
        OutputInterface<double> upper_limit_;
        OutputInterface<double> velocity_limit_;
        OutputInterface<double> torque_limit_;

        OutputInterface<double> theta_;
        OutputInterface<double> velocity_;
        OutputInterface<double> torque_;

        OutputInterface<double> friction_;

        OutputInterface<Eigen::Vector3d> pos_;
    };

    void load_urdf(const std_msgs::msg::String::ConstSharedPtr& msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (*is_load)
            return;
        const std::string& urdf_xml = msg->data;
        urdf::Model model;
        if (!model.initString(urdf_xml)) {
            RCLCPP_ERROR(get_logger(), "URDF parse failed");
            return;
        }
        for (std::size_t i = 0; i < num_axis; ++i) {
            const std::string link_name = "link_" + std::to_string(i + 1);
            auto link_urdf              = model.getLink(link_name);
            if (!link_urdf) {
                RCLCPP_ERROR(get_logger(), "URDF missing link: %s", link_name.c_str());
                return;
            }
            if (!link_urdf->inertial) {
                RCLCPP_ERROR(get_logger(), "URDF link has no inertial: %s", link_name.c_str());
                return;
            }
            const double mass = link_urdf->inertial->mass;

            const auto& p = link_urdf->inertial->origin.position;
            Eigen::Vector3d com(p.x, p.y, p.z);

            const auto& I = link_urdf->inertial;
            Eigen::Matrix3d inertia;
            inertia << I->ixx, I->ixy, I->ixz, I->ixy, I->iyy, I->iyz, I->ixz, I->iyz, I->izz;

            left_link[i].load_parameter(mass, com, inertia);
            right_link[i].load_parameter(mass, com, inertia);

            const std::string joint_name = "joint_" + std::to_string(i + 1);
            auto joint_urdf              = model.getJoint(joint_name);
            if (!joint_urdf) {
                RCLCPP_ERROR(get_logger(), "URDF missing joint: %s", joint_name.c_str());
                return;
            }
            if (!joint_urdf->limits) {
                RCLCPP_ERROR(get_logger(), "URDF joint has no limits: %s", joint_name.c_str());
                return;
            }
            const auto& jp = joint_urdf->parent_to_joint_origin_transform.position;
            const Eigen::Vector3d joint_pos(jp.x, jp.y, jp.z);

            left_joint[i].load_parameter(
                joint_urdf->limits->upper, joint_urdf->limits->lower, joint_urdf->limits->velocity,
                joint_urdf->limits->effort, joint_pos, joint_urdf->dynamics->friction);
            right_joint[i].load_parameter(
                joint_urdf->limits->upper, joint_urdf->limits->lower, joint_urdf->limits->velocity,
                joint_urdf->limits->effort, joint_pos, joint_urdf->dynamics->friction);
        }
        modify_link_length(model);

        *is_load = true;
        arm_urdf_sub.reset();
    };

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr arm_urdf_sub;
    std::array<Link, num_axis> left_link;
    std::array<Link, num_axis> right_link;
    std::array<Joint, num_axis> left_joint;
    std::array<Joint, num_axis> right_joint;

    OutputInterface<bool> is_load;
    std::mutex data_mutex_;

    std::array<InputInterface<double>, num_axis> joint_motor_angle;
    std::array<InputInterface<double>, num_axis> joint_motor_velocity;
    std::array<InputInterface<double>, num_axis> joint_motor_torque;
    std::array<InputInterface<double>, num_axis> right_joint_motor_angle;
    std::array<InputInterface<double>, num_axis> right_joint_motor_velocity;
    std::array<InputInterface<double>, num_axis> right_joint_motor_torque;
    InputInterface<double> joint_encode_angle;
};
} // namespace rmcs_core::controller::arm
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::controller::arm::ArmConfig, rmcs_executor::Component)
