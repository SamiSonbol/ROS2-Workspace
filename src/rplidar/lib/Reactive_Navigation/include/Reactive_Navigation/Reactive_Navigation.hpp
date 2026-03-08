#pragma once

#include <algorithm>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace Reactive_Navigation {
    
    //used to store the data retured from a scanned point
    struct Point {

        int degree = -1;
        double distance = -1.0; 

    };

    //used to identify directions
    enum direction {

        left,
        forwards,
        right,
        backwards

    };

    //used to store a path which is made up of 2 points describing the edges of the paths entrance
    struct Path {

        bool is_free;
        Point starting_point;
        Point ending_point;

    };

    //used to store a crossing of paths as a checkpoint, which is described as 3 paths and pointers to which is entry or exit. In addition it has the robots position and orientation
    struct Checkpoint {

        Path left_path;
        Path forward_path;
        Path right_path;

        Path* entry_path;
        Path* exit_path;

        geometry_msgs::msg::Vector3 robot_saved_position;
        geometry_msgs::msg::Quaternion robot_saved_orientation;

    };

    class Movement_Handler : public rclcpp::Node {

        //Direction Handling=========================================================================================================================
        private:

        double linear_velocity;//meters per second
        double angular_velocity;//meters per second
        double time_per_command;//time needed for a full movement command to be fullfilled when the subscriber of "cmd_vel" recieves the message

        double robot_radius_in_meters;
        double safe_distance_from_obstacles;//the minimum distance between the robot and a scanned point

        std::vector<Checkpoint> checkpoints;//holds the checkpoints

        //calculates the time needed in seconds for the robot to rotate or cross a distance based off of our linear and angular velocity member variables
        double calculate_needed_time_for_angular_rotation(const double& rotation_angle_in_radians);
        double calculate_needed_time_for_crossing_distance(const double& distance_in_meters);

        void add_checkpoint();//adds a checkpoint to the checkpoints vector
        void switch_checkpoint_orientation(const size_t& index);//switches the checkpoints left and right paths depending on the robots current orientation (if the robot came back through the checkpoint again from its exit)

        public:

        void stop_movement();
        void move_linear(const direction& movement_direction);
        void move_linear(const direction& movement_direction, const double& vel);

        void rotate(const double& rotation_angle_in_grad);
        double get_yaw_from_orientation(const geometry_msgs::msg::Quaternion& orientation);
        void check_and_correct_rotation_overshoot(const geometry_msgs::msg::Quaternion& last_orientation, const geometry_msgs::msg::Quaternion& current_orientation, const double& target_rotation_in_radians);

        void handle_blocked_directions(const double& front_scan_distance, const double& back_scan_distance, const double& right_scan_distance, const double& left_scan_distance);
        void go_forwards(const double& front_scan_distance, const double& back_scan_distance, const double& right_scan_distance, const double& left_scan_distance);
        void turn_right(const double& right_scan_distance);
        void turn_left(const double& left_scan_distance);

        void drive(const bool& is_front_obstructed, const double& front_scan_distance, const bool& is_right_obstructed, const double& right_scan_distance, const bool& is_left_obstructed, const double& left_scan_distance, const double& back_scan_distance);

        //Data Processing=========================================================================================================================
        private:

        //flags to set if a path is free or not
        bool front_flag;
        bool left_flag;
        bool right_flag;

        //the returned distance from the lidar for the absolute middle point of each view
        float frontScan;
        float leftScan;
        float rightScan;
        float backScan;
        
        std::vector<float> cur_ranges;
        double cur_range_min;
        double cur_range_max;

        bool goal_flag;
       
        //hold current robots geometry information
        geometry_msgs::msg::Vector3 cur_pos;
        //geometry_msgs::msg::Vector3 last_pos;
        geometry_msgs::msg::Quaternion cur_orientation;
        //geometry_msgs::msg::Quaternion last_orientation;

        //Enthält in wechsel start- und endpunkt der vom LIDAR gemessenen freien Bereiche, wovon nur 3 geben kann.
        std::vector<Point> freeRanges; 
    
        std::shared_ptr<rclcpp::Publisher<geometry_msgs::msg::Twist>> cmd_vel_publisher;
        std::shared_ptr<rclcpp::Subscription<sensor_msgs::msg::Imu>> imu_subscription;
        std::shared_ptr<rclcpp::Subscription<sensor_msgs::msg::LaserScan>> laser_subscription;
        std::shared_ptr<rclcpp::Subscription<nav_msgs::msg::Odometry>> odom_subscription;

        public:

        bool getFrontObstacle() const;
        bool getLeftObstacle() const;
        bool getRightObstacle() const;
        geometry_msgs::msg::Vector3 getCurrPos() const;
        //geometry_msgs::msg::Vector3 getLastPos() const;
        geometry_msgs::msg::Quaternion getOrientation() const;
        //geometry_msgs::msg::Quaternion getLastOrientation() const;
        std::vector<float> getRanges() const;

        float getFrontScan() const;
        float getLeftScan() const;
        float getRightScan() const;
        float getBackScan() const;
        std::vector<Point> getFreeRangeVector() const;

        void laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
        void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
        void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg);

        Movement_Handler(const double& linear_velocity = 0.1, const double& angular_velocity = 1.0, const double& safe_distance_from_obstacles = 0.09);

    };

};