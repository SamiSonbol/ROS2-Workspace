#include <iostream>
#include <vector>
#include <memory>
#include <unordered_map>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "RPLIDAR_C1/RPLIDAR_C1.h"
#include "Reactive_Navigation/Reactive_Navigation.hpp"

int main(int argc, const char* argv[]) {


    rclcpp::init(argc, argv);
   
    std::shared_ptr<RPLIDAR_C1> lidar = std::make_shared<RPLIDAR_C1>("RPLIDAR_C1/laser_scan", "emaros_base_link");
    lidar->start(lidar->get_motor_speed().second ,"Standard");

    std::shared_ptr<Reactive_Navigation::Movement_Handler> navigator = std::make_shared<Reactive_Navigation::Movement_Handler>();

    rclcpp::executors::SingleThreadedExecutor executor;
    
    executor.add_node(lidar);
    executor.add_node(navigator);

    executor.spin();

    //lidar->terminate_process_and_connection();

    rclcpp::shutdown();

    //we dont need to call stop scanning or terminate since said funcitons are in lidar destructor

    return 0;
    
};
