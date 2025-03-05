#include "swerve_robot_controller/swerve_controller.hpp"

using std::placeholders::_1;

SwerveController::SwerveController(const std::string &name)
    : Node(name),
      x_(0.0),
      y_(0.0),
      theta_(0.0),
      last_time_(now())
{
    move_velocity_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "swerve_robot_controller/cmd_vel", 10,
        std::bind(&SwerveController::controlVelocityCallback, this, _1));
    drive_wheel_velocity_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
        "simple_velocity_controller/commands", 10);
    steer_wheel_angle_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
        "simple_position_controller/commands", 10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);

    transform_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    transformed_stamped_.header.frame_id = "odom";
    transformed_stamped_.child_frame_id = "base_footprint";
}

void SwerveController::controlVelocityCallback(const geometry_msgs::msg::TwistStamped &msg)
{
    float vx = static_cast<float>(msg.twist.linear.x); // Linear velocity in X
    float vy = static_cast<float>(msg.twist.linear.y); // Linear velocity in Y
    float w = static_cast<float>(msg.twist.angular.z); // Angular velocity about Z

    float wheel_radius = 240.416f / 1000.0f; // Convert mm to meters

    // Calculate wheel velocities and angles
    auto [TL_speed, TL_angle] = calculatePodVelocity(vx, vy, w, wheel_radius, -wheel_radius);  // TL_POD
    auto [TR_speed, TR_angle] = calculatePodVelocity(vx, vy, w, -wheel_radius, -wheel_radius); // TR_POD
    auto [BL_speed, BL_angle] = calculatePodVelocity(vx, vy, w, wheel_radius, wheel_radius);   // BL_POD
    auto [BR_speed, BR_angle] = calculatePodVelocity(vx, vy, w, -wheel_radius, wheel_radius);  // BR_POD

    // Publish wheel velocities
    std_msgs::msg::Float64MultiArray drive_msg;
    // drive_msg.data = {BR_speed, TR_speed, BL_speed, TL_speed};
    drive_msg.data = {TR_speed, TL_speed, BR_speed, BL_speed};
    drive_wheel_velocity_pub_->publish(drive_msg);

    // Publish steering angles
    std_msgs::msg::Float64MultiArray steer_msg;
    // steer_msg.data = {BR_angle, TR_angle, BL_angle, TL_angle};
    steer_msg.data = {TR_angle, TL_angle, BR_angle, BL_angle};
    steer_wheel_angle_pub_->publish(steer_msg);

    RCLCPP_INFO(get_logger(), "Wheel TL: Speed=%.2f Angle=%.2f, TR: Speed=%.2f Angle=%.2f",
                TL_speed, TL_angle, TR_speed, TR_angle);
    RCLCPP_INFO(get_logger(), "Wheel BL: Speed=%.2f Angle=%.2f, BR: Speed=%.2f Angle=%.2f",
                BL_speed, BL_angle, BR_speed, BR_angle);

    RCLCPP_INFO_STREAM(get_logger(), "Published wheel velocities and angles");

    // Publish odometry
    publishOdometry(vx, vy, w);
}

std::pair<float, float> SwerveController::calculatePodVelocity(
    float vx, float vy, float w, float x_offset, float y_offset)
{
    // Corrected rotational components
    float wx = -w * x_offset; // Rotational velocity x-component
    float wy = w * y_offset;  // Rotational velocity y-component

    float vx_wheel = vx + wx; // Total x-component for the wheel
    float vy_wheel = vy + wy; // Total y-component for the wheel

    float speed = std::sqrt(vx_wheel * vx_wheel + vy_wheel * vy_wheel); // Magnitude
    float angle = std::atan2(vy_wheel, vx_wheel);                       // Angle in radians

    return {speed, angle};
}

void SwerveController::publishOdometry(float vx, float vy, float w)
{
    rclcpp::Time current_time = now();
    float dt = (current_time - last_time_).seconds();
    last_time_ = current_time;

    // Update position and orientation using velocities
    float delta_x = (vx * std::cos(theta_) - vy * std::sin(theta_)) * dt;
    float delta_y = (vx * std::sin(theta_) + vy * std::cos(theta_)) * dt;
    float delta_theta = w * dt;

    x_ += delta_x;
    y_ += delta_y;
    theta_ += delta_theta;

    // Create and publish the odometry message
    nav_msgs::msg::Odometry odom_msg;
    odom_msg.header.stamp = current_time;
    odom_msg.header.frame_id = "odom";
    odom_msg.child_frame_id = "base_footprint";

    // Set the position
    odom_msg.pose.pose.position.x = x_;
    odom_msg.pose.pose.position.y = y_;
    odom_msg.pose.pose.position.z = 0.0;

    // Set the orientation as a quaternion
    tf2::Quaternion q;
    q.setRPY(0, 0, theta_);
    odom_msg.pose.pose.orientation.x = q.x();
    odom_msg.pose.pose.orientation.y = q.y();
    odom_msg.pose.pose.orientation.z = q.z();
    odom_msg.pose.pose.orientation.w = q.w();

    // Set the velocity
    odom_msg.twist.twist.linear.x = vx;
    odom_msg.twist.twist.linear.y = vy;
    odom_msg.twist.twist.angular.z = w;

    transformed_stamped_.transform.translation.x = x_;
    transformed_stamped_.transform.translation.y = y_;
    transformed_stamped_.transform.rotation.x = q.x();
    transformed_stamped_.transform.rotation.y = q.y();
    transformed_stamped_.transform.rotation.z = q.z();
    transformed_stamped_.transform.rotation.w = q.w();
    transformed_stamped_.header.stamp = get_clock()->now();

    odom_pub_->publish(odom_msg);
    transform_broadcaster_->sendTransform(transformed_stamped_);
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SwerveController>("swerve_robot_controller");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
