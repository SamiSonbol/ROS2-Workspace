#pragma once

#include <iostream>
#include <memory>
#include <functional>
#include <cstdio>

#include <rclcpp/rclcpp.hpp>

#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <eigen3/Eigen/Dense>

#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/time_reference.hpp>
#include <geographic_msgs/msg/geo_point.hpp>
#include <geodesy/utm.h>
#include <geodesy/wgs84.h>

#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/time_reference.hpp>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

namespace Extended_Kalman_Filter {

    class State {

        public:

        /*state vector X = [position.x, position.y, position.z,  
                            linear_velocity.x, linear_velocity.y, linear_velocity.z, 
                            angular_velocity.x, angular_velocity.y, angular_velocity.z,
                            linear_acceleration.x, linear_acceleration.y, linear_acceleration.z, 
                            orientation.w, orientation.x, orientation.y, orientation.z]*/

        static constexpr size_t state_size = 13;
        static constexpr size_t position_x = 0; static constexpr size_t position_y = 1; static constexpr size_t position_z = 2;
        static constexpr size_t linear_velocity_x = 3; static constexpr size_t linear_velocity_y = 4; static constexpr size_t linear_velocity_z = 5;
        static constexpr size_t angular_velocity_x = 6; static constexpr size_t angular_velocity_y = 7; static constexpr size_t angular_velocity_z = 8;
        //static constexpr size_t linear_acceleration_x = 9; static constexpr size_t linear_acceleration_y = 10; static constexpr size_t linear_acceleration_z = 11;
        static constexpr size_t orientation_w = 9; static constexpr size_t orientation_x = 10; static constexpr size_t orientation_y = 11; static constexpr size_t orientation_z = 12;
        
        Eigen::VectorXd X = Eigen::VectorXd::Zero(state_size);
        Eigen::MatrixXd variance_covariance = Eigen::MatrixXd::Identity(state_size, state_size);
        
        const Eigen::Vector3d get_position() const;
        const Eigen::Vector3d get_linear_velocity() const;
        const Eigen::Vector3d get_angular_velocity() const;
        //const Eigen::Vector3d get_linear_acceleration() const;
        const Eigen::Quaterniond get_normalized_orientation() const;

        State() {

            X(orientation_w) = 1.0;

        };

        State (const Eigen::VectorXd& X, const Eigen::MatrixXd& variance_covariance) : 
        
            X(X),
            variance_covariance(variance_covariance) {

        };

    };//State class bracket

    //we need to map as row-major because ROS 2 uses row-major flattening
    template <size_t N>
    Eigen::Matrix<double, N, N> flattened_array_to_row_major_matrix(const std::array<double, N * N>& covariance_array) {

        Eigen::Matrix<double, N, N, Eigen::RowMajor> row_major_matrix = Eigen::Map<const Eigen::Matrix<double, N, N, Eigen::RowMajor>>(covariance_array.data());

        return row_major_matrix;

    };

    double get_yaw_from_quaternion(const Eigen::Quaterniond& quaternion);
    Eigen::Quaterniond quaternionExp(const Eigen::Vector3d& v);
    Eigen::Vector3d get_innovation_vector(const Eigen::Quaterniond& measured_orientation, const Eigen::Quaterniond& predicted_orientation);
    Eigen::Vector3d compute_rotation_innovation_vector(const geometry_msgs::msg::Quaternion& measured_orientation, const State& predicted_state);

    State predict_next_state(const State& current_state, const Eigen::VectorXd& control_vector, const Eigen::VectorXd& control_vector_variances, const double& delta_time);
    Eigen::MatrixXd calculate_kalman_gain(const State& state, const Eigen::MatrixXd& observation_matrix, const Eigen::MatrixXd& measurement_covariance);
    State correct_predicted_state(const State& predicted_state, const Eigen::MatrixXd& kalman_gain, const Eigen::MatrixXd& observation_matrix, const Eigen::VectorXd& measured_values);

    const Eigen::MatrixXd get_gyroscope_observation_matrix();
    const Eigen::MatrixXd get_gyroscope_covariance_matrix(const sensor_msgs::msg::Imu::SharedPtr& message);

    const Eigen::MatrixXd get_accelerometer_observation_matrix(const Extended_Kalman_Filter::State& predicted_state);
    const Eigen::MatrixXd get_accelerometer_covariance_matrix(const sensor_msgs::msg::Imu::SharedPtr& message);
    State accelerometer_correct_state(const State& predicted_state, const sensor_msgs::msg::Imu::SharedPtr& message);

    const Eigen::MatrixXd get_magnetometer_observation_matrix(const Extended_Kalman_Filter::State& predicted_state);
    const Eigen::MatrixXd get_magnetometer_covariance_matrix(const sensor_msgs::msg::MagneticField::SharedPtr& message);
    State magnetometer_correct_state(const State& predicted_state, const sensor_msgs::msg::MagneticField::SharedPtr& message);

    const Eigen::MatrixXd get_gnss_observation_matrix();  
    const Eigen::MatrixXd get_gnss_covariance_matrix(const sensor_msgs::msg::NavSatFix::SharedPtr& message);
    State gnss_correct_state(const sensor_msgs::msg::NavSatFix::SharedPtr& message, const geographic_msgs::msg::GeoPoint& original_location, const State& predicted_state);

    const Eigen::MatrixXd get_odometry_observation_matrix();
    const Eigen::MatrixXd get_odometry_covariance_matrix(const nav_msgs::msg::Odometry::SharedPtr& message);
    State odometry_correct_state(const nav_msgs::msg::Odometry::SharedPtr& message, const State& predicted_state);

    class Filter : public rclcpp::Node {

        private:

        std::string odometry_subscription_topic;
        nav_msgs::msg::Odometry::SharedPtr stored_odometry_message;   
        std::shared_ptr<rclcpp::Subscription<nav_msgs::msg::Odometry>> odometry_subscription; 

        std::string imu_subscription_topic;
        sensor_msgs::msg::Imu::SharedPtr stored_imu_message;
        std::shared_ptr<rclcpp::Subscription<sensor_msgs::msg::Imu>> imu_subscription;

        std::string magnetometer_subscription_topic;
        sensor_msgs::msg::MagneticField::SharedPtr stored_magnetometer_message;
        std::shared_ptr<rclcpp::Subscription<sensor_msgs::msg::MagneticField>> magnetometer_subscription;     
            
        bool gnss_caught_first_fix;
        geographic_msgs::msg::GeoPoint gnss_first_fix_location;
        std::string gnss_subscription_topic;
        sensor_msgs::msg::NavSatFix::SharedPtr stored_gnss_message;
        std::shared_ptr<rclcpp::Subscription<sensor_msgs::msg::NavSatFix>> gnss_subscription;

        std::shared_ptr<tf2_ros::TransformBroadcaster> transformation_broadcaster;

        Extended_Kalman_Filter::State current_state;
        Extended_Kalman_Filter::State last_state;
        rclcpp::Time last_recorded_time;
        std::string child_frame_id;
        std::string frame_id;
        
        void gyroscope_and_accelerometer_filter_callback(const sensor_msgs::msg::Imu::SharedPtr imu_message);
        void magnetometer_filter_callback(const sensor_msgs::msg::MagneticField::SharedPtr imu_message);
        void odometry_filter_callback(const nav_msgs::msg::Odometry::SharedPtr odometry_message);
        void gnss_filter_callback(const sensor_msgs::msg::NavSatFix::SharedPtr gnss_message);


        public:

        Filter(const std::string& frame_id, const std::string& child_frame_id, const std::string& imu_subscription_topic = "", const std::string& magnetometer_subscription_topic = "", const std::string& gnss_subscription_topic = "", const std::string& odometry_subscription_topic = "");

    };
    
};