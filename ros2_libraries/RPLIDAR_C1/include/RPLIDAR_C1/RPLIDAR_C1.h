#pragma once

#include <iostream>
#include <vector>
#include <cmath>
#include <unordered_map>

#include <sl_lidar.h>
#include <sl_lidar_driver.h>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

//combines hashed seeds
static std::size_t hash_combine(std::size_t seed, std::size_t value) { return seed ^ (value + 0x9e3779b97f4a7c15 + (seed << 6) + (seed >> 2)); };

//struct which will be used in hashing to check if a vec3 is equal to another
struct geometry_msgs_msg_Vector3_equal {

    bool operator()(const geometry_msgs::msg::Vector3& a, const geometry_msgs::msg::Vector3& b) const;

};

//struct which hashes a vec3
struct geometry_msgs_msg_Vector3_hasher {

    std::size_t operator()(const geometry_msgs::msg::Vector3& message) const ;

};

class RPLIDAR_C1 : public rclcpp::Node {

    private:

    sl::IChannel* channel;//pointer to the channel object that will handle hardware communication
    sl::ILidarDriver* driver;//pointer to the driver object that will be initialized by the sl_lidar_driver

    sl_result result;//used to hold the outcome of various sl_lidar_driver operations and then check for errors or success
    sl_u16 minimum_motor_speed;//holds the minimum speed returned from the driver
    sl_u16 maximum_motor_speed;//holds the maximum speed returned from the driver
    float time_needed_for_single_360_degree_scan_in_seconds;//holds the time needed for a full single scan by the lidar
    float minimum_sensor_range_in_meters;//holds the minimum range at which the lidar can detect objects
    float maximum_sesnor_range_in_meters;//holds the maximum range at which the lidar can detect objects

    std::vector<sl_lidar_response_measurement_node_hq_t> nodes;//used to hold all returned data (represented as *sl_lidar_response_measurement_node_hq_t*) from a single full 360 degree laser scan

    std::string laser_scan_topic;//holds the ROS2 topic which the node should publish its LaserScan message under
    sensor_msgs::msg::LaserScan laser_scan_message;//holds the LaserScan message so we wont have to create a new one every time we publish
    std::shared_ptr<rclcpp::Publisher<sensor_msgs::msg::LaserScan>> laser_scan_publisher;//publishes our LaserScan message

    size_t max_point_cloud_size;//holds the maximum number of points which our point cloud can have
    std::string point_cloud_topic;//holds the ROS2 topic which the node should publish its PointCloud2 message under
    sensor_msgs::msg::PointCloud2 point_cloud_message;//holds the PointCloud2 message so we wont have to create a new one every time we publish
    std::shared_ptr<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>> point_cloud_publisher;//publishes our PointCloud2 message
    std::unordered_map<geometry_msgs::msg::Vector3, size_t, geometry_msgs_msg_Vector3_hasher, geometry_msgs_msg_Vector3_equal> stored_positions;//stores the positions of the scanned points by the lidar as vec3. It uses the position as key in the map inorder to avoid adding duplicates

    rclcpp::TimerBase::SharedPtr callback_timer;//handles the delay between each publish and another
    std::vector<geometry_msgs::msg::Vector3> data_returned_from_latest_scan;//used to hold all the data from the member variable *nodes* after the data have been processed by our logic from raw lidar data to usefull angle,distance,intensity structure

    std::string laser_scan_frame_id;//holds the frame ID of which the LaserScan message should be published under
    std::string point_cloud_frame_id;//holds the frame ID of which the PointCloud2 message should be published under
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> transform_broadcaster;//handles the publishing of frame transformations on the tf tree, this is needed to keep track of the robots orientation and movement so the same points which are scanned from different prespectives can be identified and transformed

    std::string robot_odometry_subscription_topic;//holds the ROS2 topic from which the class subscribes and recieves Odometry messages from. This message should be the robots current odomery and used in transforming the scanned points from the lidars coordinates to the robots local coordinates
    nav_msgs::msg::Odometry stored_odometry_message;//holds the Odometry message that we will recieve   
    std::shared_ptr<rclcpp::Subscription<nav_msgs::msg::Odometry>> robot_odometry_subscription;//handles the subscription 

    std::string robot_imu_subscription_topic;//holds the ROS2 topic from which the class will subscribe and recieve Imu messages from. This message should be the robots current imu data (orientation, acc ..). Will be used in transforming the scanned points from the lidars coordinates to the robots local coordinates
    sensor_msgs::msg::Imu stored_imu_message;//holds the Imu message that we will recieve   
    std::shared_ptr<rclcpp::Subscription<sensor_msgs::msg::Imu>> robot_imu_subscription;

    std::string robot_target_frame_id;//get the robots position and orientation correctly, we use the tf2 transformation tree
    tf2::Vector3 lidar_offset;//since our lidar is mounted to the robot, the position of the lidar would be that of the robot but offseted by values that represent how the lidar was mounted (height of the robot if the lidar was mounted on top, or robots half-length if the lidar was mounted on the absolute end of the robot). Hence this variable holds this offset. This variable is important for determining correct lidar reading, especially PointCloud2
    std::shared_ptr<tf2_ros::Buffer> tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;//handles recieving tf tree transformations

    void increment_scanned_point_into_point_cloud(const double& angle, const double& distance, const double& intensity);//turns the angle,distance,intensity data taken from the processed lidar output and turns it into a positon based off of the robots position and orientation. Then said position is inserted into the point cloud if it was not a duplicate
    void data_callback();//callback function that publishes the processed lidar data 

    void check_and_handle_error(const sl_result& operation_result, const std::string& error_description);
    void get_device_info();
    void check_device_health();

    public:
    void start_scanning(const std::string& scanning_mode);
    void start(const sl_u16& motor_speed, const std::string& scanning_mode);
    void stop();

    private:
    void read_data(std::vector<geometry_msgs::msg::Vector3>& data_storage);

    public:
    
    std::pair<sl_u16, sl_u16> get_motor_speed();
    bool check_if_point_cloud_is_activated();

    void terminate_process_and_connection();
    ~RPLIDAR_C1();

    RPLIDAR_C1(const std::string& laser_scan_topic, const std::string& laser_scan_frame_id, const std::string& point_cloud_topic = "", const std::string& point_cloud_frame_id = "", const std::string& robot_odometry_subscription_topic = "", const std::string& robot_imu_subscription_topic = "", const std::string& robot_target_frame_id = "", const tf2::Vector3& lidar_offset = {0.0, 0.0, 0.0}, const size_t& callback_delay_ms = 1, const size_t& max_point_cloud_size = 500000, const std::string& port = "/dev/ttyUSB0", const int& baud_rate = 460800);

};