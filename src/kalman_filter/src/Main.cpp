#include <iostream>
#include <vector>
#include <memory>
#include <unordered_map>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "extended_kalman_filter/extended_kalman_filter.h"

int main(int argc, const char* argv[]) {

    rclcpp::init(argc, argv);

    std::shared_ptr<Extended_Kalman_Filter::Filter> kalman = std::make_shared<Extended_Kalman_Filter::Filter>("base_link", "kalman_link", "imu/data", "imu/magnetometer/data");
    
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(kalman);
    executor.spin();
    rclcpp::shutdown();

};
