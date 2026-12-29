#include "swerve_robot_controller/swerve_controller.hpp"

using std::placeholders::_1;

namespace
{
constexpr float WHEEL_RADIUS = 0.08f; // m, including the tyre
constexpr float POD_OFFSET = 0.17f;   // m, from the robot centre to each pod in x and y
constexpr double ODOM_PERIOD = 0.02;  // s
}

SwerveController::SwerveController(const std::string &name)
    : Node(name),
      x_(0.0),
      y_(0.0),
      theta_(0.0)
{
    move_velocity_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "swerve_robot_controller/cmd_vel", 10,
        std::bind(&SwerveController::controlVelocityCallback, this, _1));
    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", rclcpp::SensorDataQoS(),
        std::bind(&SwerveController::jointStateCallback, this, _1));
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

    // Calculate the drive speed (rad/s) and steering joint angle of each pod
    // from its position relative to the robot centre (x forward, y left)
    auto [TL_speed, TL_angle] = calculatePodVelocity(vx, vy, w, POD_OFFSET, POD_OFFSET);   // TL_POD
    auto [TR_speed, TR_angle] = calculatePodVelocity(vx, vy, w, POD_OFFSET, -POD_OFFSET);  // TR_POD
    auto [BL_speed, BL_angle] = calculatePodVelocity(vx, vy, w, -POD_OFFSET, POD_OFFSET);  // BL_POD
    auto [BR_speed, BR_angle] = calculatePodVelocity(vx, vy, w, -POD_OFFSET, -POD_OFFSET); // BR_POD

    // Turn each wheel by the shortest route, in the order TR, TL, BR, BL
    if (prev_angles_.empty())
        prev_angles_.assign(4, 0.0f);
    prev_angles_[0] = adjustForShortestRotationWithFlip(prev_angles_[0], TR_angle, TR_speed);
    prev_angles_[1] = adjustForShortestRotationWithFlip(prev_angles_[1], TL_angle, TL_speed);
    prev_angles_[2] = adjustForShortestRotationWithFlip(prev_angles_[2], BR_angle, BR_speed);
    prev_angles_[3] = adjustForShortestRotationWithFlip(prev_angles_[3], BL_angle, BL_speed);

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
}

std::pair<float, float> SwerveController::calculatePodVelocity(
    float vx, float vy, float w, float x_offset, float y_offset)
{
    // Velocity of the pod: body velocity plus the rotation about the centre
    float vx_wheel = vx - w * y_offset;
    float vy_wheel = vy + w * x_offset;

    // Convert the ground speed (m/s) to a wheel speed (rad/s)
    float speed = std::hypot(vx_wheel, vy_wheel) / WHEEL_RADIUS;

    // The steering joints turn about -Z, so a left turn is a negative joint angle
    float angle = -std::atan2(vy_wheel, vx_wheel);

    return {speed, angle};
}

float SwerveController::normalizeAngle(float angle)
{
    return std::remainder(angle, 2.0f * static_cast<float>(M_PI));
}

float SwerveController::adjustForShortestRotationWithFlip(float prev_angle, float &target_angle, float &speed)
{
    // Keep the wheel where it is when it has no direction to point in
    if (std::fabs(speed) < 1e-3f)
    {
        target_angle = prev_angle;
        return target_angle;
    }

    // Never turn more than 90 degrees: point the wheel backwards and reverse it instead
    float delta = normalizeAngle(target_angle - prev_angle);
    if (std::fabs(delta) > static_cast<float>(M_PI_2))
    {
        delta = normalizeAngle(delta + static_cast<float>(M_PI));
        speed = -speed;
    }

    // The steering joints are continuous, so the angle may pass 180 degrees
    target_angle = prev_angle + delta;
    return target_angle;
}

void SwerveController::jointStateCallback(const sensor_msgs::msg::JointState &msg)
{
    struct Pod
    {
        const char *name;
        double x, y;
    };
    static const std::array<Pod, 4> pods = {{{"TL", POD_OFFSET, POD_OFFSET},
                                             {"TR", POD_OFFSET, -POD_OFFSET},
                                             {"BL", -POD_OFFSET, POD_OFFSET},
                                             {"BR", -POD_OFFSET, -POD_OFFSET}}};

    auto find = [&msg](const std::string &joint)
    {
        return static_cast<size_t>(std::find(msg.name.begin(), msg.name.end(), joint) - msg.name.begin());
    };

    // Least-squares body velocity from the measured speed and angle of the four pods
    double vx = 0.0, vy = 0.0, w = 0.0;
    for (const auto &pod : pods)
    {
        const size_t drive = find(std::string(pod.name) + "_Wheel_Drive");
        const size_t steer = find(std::string(pod.name) + "_Wheel_Steer");
        if (drive >= msg.velocity.size() || steer >= msg.position.size())
            return;

        const double speed = msg.velocity[drive] * WHEEL_RADIUS;
        const double pod_vx = speed * std::cos(-msg.position[steer]);
        const double pod_vy = speed * std::sin(-msg.position[steer]);
        vx += pod_vx / 4.0;
        vy += pod_vy / 4.0;
        w += (pod.x * pod_vy - pod.y * pod_vx) / (8.0 * POD_OFFSET * POD_OFFSET);
    }

    const rclcpp::Time stamp(msg.header.stamp);
    if (have_joint_state_ && stamp > last_time_)
        updateOdometry(vx, vy, w, (stamp - last_time_).seconds(), stamp);
    last_time_ = stamp;
    have_joint_state_ = true;
}

void SwerveController::updateOdometry(double vx, double vy, double w, double dt, const rclcpp::Time &stamp)
{
    // Integrate using the heading halfway through the step
    const double heading = theta_ + 0.5 * w * dt;
    x_ += (vx * std::cos(heading) - vy * std::sin(heading)) * dt;
    y_ += (vx * std::sin(heading) + vy * std::cos(heading)) * dt;
    theta_ += w * dt;

    // Joint states arrive much faster than odometry is needed
    if (odom_published_ && (stamp - last_odom_time_).seconds() < ODOM_PERIOD)
        return;
    last_odom_time_ = stamp;
    odom_published_ = true;

    // Create and publish the odometry message
    nav_msgs::msg::Odometry odom_msg;
    odom_msg.header.stamp = stamp;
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
    transformed_stamped_.header.stamp = stamp;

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
