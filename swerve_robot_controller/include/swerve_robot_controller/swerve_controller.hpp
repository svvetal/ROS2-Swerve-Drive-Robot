#ifndef SWERVE_VELOCITY_CONTROLLER_HPP
#define SWERVE_VELOCITY_CONTROLLER_HPP

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <tf2_ros/transform_broadcaster.h>                                    

class SwerveController : public rclcpp::Node
{
public:
    SwerveController(const std::string &name);

private:
    void controlVelocityCallback(const geometry_msgs::msg::TwistStamped &msg);
    void jointStateCallback(const sensor_msgs::msg::JointState &msg);

    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr move_velocity_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr drive_wheel_velocity_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr steer_wheel_angle_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

    std::pair<float, float> calculatePodVelocity(
    float vx, float vy, float w, float x_offset, float y_offset);

    float adjustForShortestRotationWithFlip(float prev_angle, float &target_angle, float &speed);
    float normalizeAngle(float angle);

    float TL_speed, TL_angle;
    float TR_speed, TR_angle;
    float BL_speed, BL_angle;
    float BR_speed, BR_angle;

    std::vector<float> prev_angles_;

    // Odometry Calculations
    double x_;
    double y_;
    double theta_;

    rclcpp::Time last_time_;
    rclcpp::Time last_odom_time_;
    bool have_joint_state_ = false;
    bool odom_published_ = false;
    void updateOdometry(double vx, double vy, double w, double dt, const rclcpp::Time &stamp);

    std::unique_ptr<tf2_ros::TransformBroadcaster> transform_broadcaster_;
    geometry_msgs::msg::TransformStamped transformed_stamped_;
};

#endif // SWERVE_VELOCITY_CONTROLLER_HPP