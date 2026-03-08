#pragma once

#include <algorithm>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <chrono>
#include <thread>

namespace drive{
    class Drive : public rclcpp::Node{

        public:
            Drive();
            void rotate(const double& rotation_angle_in_grad);
            double calculate_needed_time_for_angular_rotation(const double& rotation_angle_in_radians);


        private:
            double frontScan;
            double  leftScan;
            double rightScan;
            double  backScan;
            //Enthält in wechsel start- und endpunkt der vom LIDAR gemessenen freien Bereiche, wovon nur 3 geben kann.


        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub;

        void laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg);

    };
}

