#include "RPLIDAR_C1/RPLIDAR_C1.h"

bool geometry_msgs_msg_Vector3_equal::operator()(const geometry_msgs::msg::Vector3& a, const geometry_msgs::msg::Vector3& b) const {

    constexpr double epsilon = 1e-4;
        return std::fabs(a.x - b.x) < epsilon &&
               std::fabs(a.y - b.y) < epsilon &&
               std::fabs(a.z - b.z) < epsilon;

};
size_t geometry_msgs_msg_Vector3_hasher::operator()(const geometry_msgs::msg::Vector3& message) const {

    size_t h1 = std::hash<float>()(message.x);
    size_t h2 = std::hash<float>()(message.y);
    size_t h3 = std::hash<float>()(message.z);

    size_t seed = h1;
    seed ^= h2 + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    seed ^= h3 + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    return seed;

};

//takes in the result of an operation and an error/operation description. It checks the results value if it failed and what kind of failure. If it did indeed fail, it prints out a message indicating that a failure of said type has taken place and prints out the inputed error/operation description. It then sends and exit failure.
void RPLIDAR_C1::check_and_handle_error(const sl_result& operation_result, const std::string& error_description) {

    if (SL_IS_FAIL(this->result)) {
        switch (this->result) {

            case SL_RESULT_OPERATION_TIMEOUT:
                std::cerr << "ERROR: " << error_description << " Operation timed out! Error code: 0x" << std::hex << this->result << std::dec << "\n";
                break;

            case SL_RESULT_INVALID_DATA:
                std::cerr << "ERROR: " << error_description << " Received invalid data! Error code: 0x" << std::hex << this->result << std::dec << "\n";
                break;

            case SL_RESULT_OPERATION_FAIL:
                std::cerr << "ERROR: " << error_description << " General operation failure! Error code: 0x" << std::hex << this->result << std::dec << "\n";
                break;

            case SL_RESULT_INSUFFICIENT_MEMORY:
                std::cerr << "ERROR: " << error_description << " Not enough memory! Error code: 0x" << std::hex << this->result << std::dec << "\n";
                break;

            case SL_RESULT_ALREADY_DONE:
                std::cerr << "ERROR: " << error_description << " Operation already done! Error code: 0x" << std::hex << this->result << std::dec << "\n";
                break;

            default:
                std::cerr << "ERROR: " << error_description << " Unknown failure! Error code: 0x" << std::hex << this->result << std::dec << "\n";
                break;

        };

        exit(EXIT_FAILURE);

    };

};

//collects the information (such as max and min speed) of the lidar from its driver and orders it into member variables of the class and prints some of them
void RPLIDAR_C1::get_device_info() {
    
    sl_lidar_response_device_info_t device_information;
    this->result = this->driver->getDeviceInfo(device_information);
    this->check_and_handle_error(this->result, "failed to get device information!");

    
    char serial_number_str[37] = {'\0'};//the serial number is stored as a 16 byte binary array. In order to print it out as a string, we have to turn each byte into 2 hexadecimal characters; hence, the new array will contian 36 characters + 1 terminating character
    for (int pos = 0; pos < 16; ++pos) {

        sprintf(serial_number_str + (pos * 2),"%02X", device_information.serialnum[pos]);

    };

    std::string model_name;//the model name is stored as a simple uint8_t, where each number represent a certain Lidar model
    switch (device_information.model) {

        case 0:
            model_name = "RPLIDAR A1";
            break;
        case 1:
            model_name = "RPLIDAR A2";
            break;
        case 2:
            model_name = "RPLIDAR A3";
            break;
        case 3:
            model_name = "RPLIDAR S1";
            break;
        case 4:
            model_name = "RPLIDAR S2";
            break;
        case 5:
            model_name = "RPLIDAR C1";
            break;
        default:
            model_name = "Unknown Model";
            break;

    };

    std::cout << "Model name: " << model_name << "\n";
    std::cout << "Serial number: " << serial_number_str << "\n";
    std::cout << "Firmware version: " << (int)device_information.firmware_version << "\n";
    std::cout << "Hardware version: " << (int)device_information.hardware_version << "\n";

    sl::LidarMotorInfo motor_information;
    this->result = this->driver->getMotorInfo(motor_information);
    this->check_and_handle_error(this->result, "failed to get motor speed information!");

    this->minimum_motor_speed = motor_information.min_speed;
    this->maximum_motor_speed = motor_information.max_speed;
    std::cout << "Minimum speed: " << this->minimum_motor_speed << ", Maximum speed: " << this->maximum_motor_speed << "\n";

};

//checks if the lidar is healthy on start
void RPLIDAR_C1::check_device_health() {

    sl_lidar_response_device_health_t health_information;
    this->result = this->driver->getHealth(health_information);
    this->check_and_handle_error(this->result, "failed to get lidar health check!");

    switch (health_information.status) {

        case SL_LIDAR_STATUS_OK: {std::cout << "Health Status: OK!\n"; break;};
        case SL_LIDAR_STATUS_WARNING: {std::cout << "Health Status: WARNING, possible degraded performance!\n"; break;};
        case SL_LIDAR_STATUS_ERROR: {std::cerr << "Health Status: serious issue! Error Code: " << health_information.error_code << "\n"; exit(EXIT_FAILURE);};
        default: {std::cerr << "Health Status: UNKNOWN (" << (int)health_information.status << ")\n"; exit(EXIT_FAILURE);};

    };

};

//takes in the scanning mode of the lidar as a string. The lidar takes modes as its parameters, these modes tell the lidar how fast should it scan and how should it rotate and what ranges should it work at. This function checks if the inputted scan mode is correct and sends it to the lidar to start using it, otherwise it checks what modes can be used with the lidar and prints them out to the user with an error message that what he inputted was false, but he can use the following modes.
void RPLIDAR_C1::start_scanning(const std::string& scanning_mode) {

    std::string scan_mode = scanning_mode;
    sl::LidarScanMode current_scan_mode;

    if (scan_mode.empty()) {

        this->result = this->driver->startScan(false, true , 0, &current_scan_mode);
        this->check_and_handle_error(this->result, "failed to start scanning!");

    } else {

        std::vector<sl::LidarScanMode> all_supported_scan_modes;
        this->result = this->driver->getAllSupportedScanModes(all_supported_scan_modes);
        this->check_and_handle_error(this->result, "failed to get all supported scan modes!");

        sl_u16 selected_scan_mode = sl_u16(-1);
        for (const auto& mode : all_supported_scan_modes) {

            if (mode.scan_mode == scan_mode) {

                selected_scan_mode = mode.id;
                break;

            };

        };

        if (selected_scan_mode == sl_u16(-1)) {

            std::cerr<< "ERROR: scan mode " << scan_mode << " is not supported by lidar! Supported modes are:\n";
            for (const auto& mode : all_supported_scan_modes) {

                std::cout << "scan mode: " << mode.scan_mode << ", max distance: " << mode.max_distance << "m, number of points: " << (1000/mode.us_per_sample) << "K\n";

            };

            exit(EXIT_FAILURE);


        } else {

            this->result = this->driver->startScanExpress(false, selected_scan_mode, 0, &current_scan_mode);
            if (this->result != SL_RESULT_OK) {

                this->check_and_handle_error(this->result, "failed to start express scanning!");

            };
            std::cout << "Using scan mode: " << current_scan_mode.scan_mode << ", max distance: " << current_scan_mode.max_distance << "m, number of points: " << (1000/current_scan_mode.us_per_sample) << "K\n";

        };

    };

};

//this function starts the lidar up, when its called, the lidar will start scanning and rotating. It takes in scanning mode and motor speed as input, it then sets the motor speed and calls the start_scanning function. Between these 2 calls it checks for errors and has delays and sleep since the lidar needs time to initialize between each step
void RPLIDAR_C1::start(const sl_u16& motor_speed, const std::string& scanning_mode) {

    this->result = this->driver->setMotorSpeed(motor_speed);
    this->check_and_handle_error(this->result, "setting motor speed failed!");

    std::cout<<"Motor has been started!\n";

    //the delays are VERY IMPORTANT otherwise the lidar wont have enough time to set itself up and will break when we try to grab the scanned data
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    this->check_device_health();

    this->start_scanning(scanning_mode);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    
};

//stops the scaning and rotating
void RPLIDAR_C1::stop() {
    
    this->driver->stop();
    this->driver->setMotorSpeed(0);

};

//returns the values brought by the lidar from one 360 degree sweep, its blocking unless timeout parameter in grabScanDataHq is set to 0
void RPLIDAR_C1::read_data(std::vector<geometry_msgs::msg::Vector3>& data_storage) {

    size_t count = 8192;
    this->nodes.resize(count);

    this->result = this->driver->grabScanDataHq(this->nodes.data(), count);
    if(SL_IS_FAIL(this->result)) {//grabbing the scanned data might timeout the first time, hence we handle the errors that are not the timed out error

        if(this->result != SL_RESULT_OPERATION_TIMEOUT) {

            this->check_and_handle_error(this->result, "failed to grab scanned data!");

        };
        
    };
    this->nodes.resize(count);
    
    //sorting the data from angle with lowest value to largest
    this->driver->ascendScanData(this->nodes.data(), count);

    data_storage.clear();
    data_storage.resize(count);
    for (size_t i = 0; i < this->nodes.size(); ++i) {

        //the value returned from the lidar as angle, is stored as a uint16_t and with a Q14 fixed-point format, which just means we have to turn said value into a floating point that resembles the true angle in degrees. The formula we used is ripped straight from the sdk material examples
        float angle = this->nodes[i].angle_z_q14 * 90.f / (1 << 14);
        double angle_in_radians = angle * M_PI / 180.0;

        //the value returned from the lidar as distance, is stored as Q2 fixed-point in the struct, it basically means that we have to divide said value by 4 to get the actual distance as a floating point value in milli-meter then turn it into meters
        float distance  = (this->nodes[i].dist_mm_q2 / 4.0f) / 1000.0f;

        //quality value returns how good or bad the scan returned is. 0 is worst and larger numbers mean better quality. This value isnt based on any physical formulas or measurments, just like this in the sdk
        uint16_t quality = this->nodes[i].quality;

        data_storage[i].x = angle_in_radians; data_storage[i].y = distance; data_storage[i].z = quality;
        
    };

};

//checks if the scanned point exists already or not in the unordered_map, if it does nothing happens, if it doesnt exist then its added to the unordered_map and to the PointCloud2 message
void RPLIDAR_C1::increment_scanned_point_into_point_cloud(const double& angle, const double& distance, const double& intensity) {

    // geometry_msgs::msg::TransformStamped tf_message;
    // try {

    //     tf_message = this->tf_buffer->lookupTransform(this->robot_target_frame_id, this->point_cloud_frame_id, tf2::TimePointZero);
    // } catch (tf2::TransformException &ex) {

    //     RCLCPP_WARN(this->get_logger(), "WARNING: Could not get from robot to lidar transform: %s", ex.what());
    //     return;

    // };

    tf2::Quaternion robot_orientation;
    tf2::fromMsg(this->stored_imu_message.orientation, robot_orientation);
    tf2::Vector3 robot_position(this->stored_odometry_message.pose.pose.position.x, this->stored_odometry_message.pose.pose.position.y, this->stored_odometry_message.pose.pose.position.z);

    double X = distance * std::cos(angle);
    double Y = distance * std::sin(angle);
    double Z = 0.0f;//since the RPLIAR_C1 is 2D, the Z coord of every point would be that of the lidars position. However, we determine the lidars position down below as the robots position + lidar offset AFTER TF TRANSFORM => initoal local Z is always 0.0
    tf2::Vector3 local_point(X, Y, Z);
    
    //tf2::Vector3 rotated_point = tf2::quatRotate(robot_orientation, local_point);
    tf2::Vector3 global_point = robot_position + local_point;

    geometry_msgs::msg::Vector3 point_position; 
    point_position.x = global_point.x();
    point_position.y = global_point.y();
    point_position.z = global_point.z();

    auto search = this->stored_positions.find(point_position);
    if (search == this->stored_positions.end()) {

        if (this->stored_positions.size() < this->max_point_cloud_size) {

            std::cout<<"POINT POSITION: " << point_position.x << ", " << point_position.y << ", " << point_position.z << "\n";
            std::cout <<"ROBOT POSITION: " << robot_position.x() << ", " << robot_position.y() << ", " << robot_position.z() << "\n";
            std::cout << "DISTANCE: " << distance << "\n";
            size_t new_index = this->stored_positions.size();
            this->stored_positions.insert({point_position, new_index});

            this->point_cloud_message.width = this->stored_positions.size();
            this->point_cloud_message.row_step = this->point_cloud_message.point_step * this->point_cloud_message.width * this->point_cloud_message.height;
            this->point_cloud_message.data.resize(this->point_cloud_message.row_step);

            sensor_msgs::PointCloud2Iterator<float> x_iterator(this->point_cloud_message, "x");
            sensor_msgs::PointCloud2Iterator<float> y_iterator(this->point_cloud_message, "y");
            sensor_msgs::PointCloud2Iterator<float> z_iterator(this->point_cloud_message, "z");
            sensor_msgs::PointCloud2Iterator<float> intensity_iterator(this->point_cloud_message, "intensity");

            x_iterator += new_index;
            y_iterator += new_index;
            z_iterator += new_index;
            intensity_iterator += new_index;

            *x_iterator = static_cast<float>(point_position.x);
            *y_iterator = static_cast<float>(point_position.y);
            *z_iterator = static_cast<float>(point_position.z);
            *intensity_iterator = static_cast<float>(intensity);
            
        };

    };

};

//reads the data from the lidar and organizes it then publishes it under the choses ROS2 topics
void RPLIDAR_C1::data_callback() {

    this->read_data(this->data_returned_from_latest_scan);

    this->laser_scan_message.angle_increment = 2.0 * M_PI / this->nodes.size(); //for points evenly spaced
    this->laser_scan_message.time_increment = 0.0;          
    this->laser_scan_message.ranges.resize(this->nodes.size(), std::numeric_limits<float>::quiet_NaN());
    this->laser_scan_message.intensities.resize(this->nodes.size(), 0);

    for(const auto& node : this->data_returned_from_latest_scan) {

        double angle = node.x;
        double distance = node.y;
        double intensity = node.z;

        //clamp angle into [0, 2π]
        angle = std::fmod(angle + 2.0 * M_PI, 2.0 * M_PI);

        //get index from angle
        int index = static_cast<int>((angle - this->laser_scan_message.angle_min) / this->laser_scan_message.angle_increment);
        if(index >= 0 && index < static_cast<int>(this->laser_scan_message.ranges.size())) {

            //LaserScan logic
            this->laser_scan_message.ranges[index] = distance;
            this->laser_scan_message.intensities[index] = intensity;

            //PointCloud2 logic
            if(this->check_if_point_cloud_is_activated()) {

                this->increment_scanned_point_into_point_cloud(angle, distance, intensity);

            };

        };

    };

    this->laser_scan_message.header.stamp = this->get_clock()->now();
    this->laser_scan_publisher->publish(this->laser_scan_message);

    if(this->check_if_point_cloud_is_activated()) {

        this->point_cloud_message.header.stamp = this->get_clock()->now();
        this->point_cloud_publisher->publish(this->point_cloud_message);

    };

};

//gets the minimum and maximum motor speeds as a pair
std::pair<sl_u16, sl_u16> RPLIDAR_C1::get_motor_speed() {

    return std::make_pair(this->minimum_motor_speed, this->maximum_motor_speed);

};

//checks if the point cloud feature has been activated by checking if the parameters of the point cloud in during the constructor call are still at default or new
bool RPLIDAR_C1::check_if_point_cloud_is_activated() {

    return !this->robot_target_frame_id.empty();

};

//stops the lidar and kills its connection off
void RPLIDAR_C1::terminate_process_and_connection() {

    this->stop();
    this->driver->disconnect();
    this->channel->close();

    this->driver = nullptr;
    this->channel = nullptr;

};
RPLIDAR_C1::~RPLIDAR_C1() {

    this->terminate_process_and_connection();

};

RPLIDAR_C1::RPLIDAR_C1(const std::string& laser_scan_topic, const std::string& laser_scan_frame_id, const std::string& point_cloud_topic, const std::string& point_cloud_frame_id, const std::string& robot_odometry_subscription_topic, const std::string& robot_imu_subscription_topic, const std::string& robot_target_frame_id, const tf2::Vector3& lidar_offset, const size_t& callback_delay_ms, const size_t& max_point_cloud_size, const std::string& port, const int& baud_rate) :

    channel(*sl::createSerialPortChannel(port.c_str(), baud_rate)),//we currently use serial port since lidar will is connected to the robot by USB
    driver(*sl::createLidarDriver()),
    rclcpp::Node("RPLIDAR_C1_Node"),
    laser_scan_topic(laser_scan_topic),
    laser_scan_frame_id(laser_scan_frame_id),
    point_cloud_topic(point_cloud_topic),
    point_cloud_frame_id(point_cloud_frame_id),
    robot_odometry_subscription_topic(robot_odometry_subscription_topic),
    robot_imu_subscription_topic(robot_imu_subscription_topic),
    robot_target_frame_id(robot_target_frame_id),
    lidar_offset(lidar_offset),
    max_point_cloud_size(max_point_cloud_size) {

    //connect serial to lidar
    if (!this->channel) {

        this->check_and_handle_error(this->result, "failed to create channel!");
        
    };
    if (!this->driver) {

        this->check_and_handle_error(this->result, "failed to create lidar driver!");

    };
    
    this->result = driver->connect(this->channel);
    this->check_and_handle_error(this->result, "failed to connect lidar on port!");
    
    this->get_device_info();

    //these values cannot be returned from the lidar's driver. Thus they are from the data sheet and have to be hardcoded.
    this->time_needed_for_single_360_degree_scan_in_seconds = 0.1;//time per full scan 10Hz = 0.1s
    this->minimum_sensor_range_in_meters = 0.05;//sensor minimum range 5 cm
    this->maximum_sesnor_range_in_meters = 16.0;//sensor maximum range 16 m

    //our C1 lidar returns 5000 points every second whilst scanning; however, every a single scan is a full 360 degree turn, which isnt necessary completed in a single second (depend on speed of motor in RPM).
    //Moreover, our C1 lidar does 10 full scans each second (10 full 360 degree turns) => hence the number of points returned from a single scan = 5000/10 = 500
    this->nodes.resize(8192);

    this->laser_scan_publisher = this->create_publisher<sensor_msgs::msg::LaserScan>(laser_scan_topic, 1);
    this->laser_scan_message.header.frame_id = this->laser_scan_frame_id;
    this->laser_scan_message.angle_min = 0.0;               
    this->laser_scan_message.angle_max = 2.0 * M_PI;//full 360 degrees
    this->laser_scan_message.scan_time = this->time_needed_for_single_360_degree_scan_in_seconds;
    this->laser_scan_message.range_min = this->minimum_sensor_range_in_meters;
    this->laser_scan_message.range_max = this->maximum_sesnor_range_in_meters;

    //since PointCloud2 requires live position and orientation of the robot => if a target_frame_id for robots position or state is explicitly added in the constructor parameter, then we initialize the PointCloud2 logic
    if(this->check_if_point_cloud_is_activated()) {

        this->point_cloud_publisher = this->create_publisher<sensor_msgs::msg::PointCloud2>(point_cloud_topic, 1);

        sensor_msgs::msg::PointField X;
        X.name = "x";//name of the field
        X.datatype = sensor_msgs::msg::PointField::FLOAT32;//the c++ data type that we should store this field as
        X.count = 1;//the number of components this field has, example: some field F can have components (size, length, width), but since we want to represent each field as a single component, the count is always 1
        X.offset = 0;//how many bytes exist in the point before we reach this field. Since X is the first of the 4 field components (X,Y,Z,intensity) then its offset is 0. Each time we move up a component, we go up 4 bytes since each component is a float (4 bytes large)

        sensor_msgs::msg::PointField Y;
        Y.name = "y";
        Y.datatype = sensor_msgs::msg::PointField::FLOAT32;
        Y.count = 1;
        Y.offset = 4;//since field X comes before this Y field => X takes up the first 4 bytes then Y comes in, hence Y starts after 4 bytes  

        sensor_msgs::msg::PointField Z;
        Z.name = "z";
        Z.datatype = sensor_msgs::msg::PointField::FLOAT32;
        Z.count = 1;
        Z.offset = 8;//since fields X and Y come before this Z field => X and Y each take up 4 bytes => X and Y take up the first 8 bytes => Z starts after the first 8 bytes

        sensor_msgs::msg::PointField intensity;//this field represents in light intensity how far an object is from the laser
        intensity.name = "intensity";
        intensity.datatype = sensor_msgs::msg::PointField::FLOAT32;
        intensity.count = 1;
        intensity.offset = 12;//since fields X and Y and Z come before this intensity field => X and Y and Z each take up 4 bytes => X and Y and Z take up the first 12 bytes => intensiy starts after the first 12 bytes

        this->point_cloud_message.fields = {X, Y, Z, intensity};
        this->point_cloud_message.header.frame_id = this->robot_target_frame_id;
        this->point_cloud_message.height = 1;//since our data isnt nested or structured (simple linear storage) => we have a single row of data => height is 1
        this->point_cloud_message.is_bigendian = false;
        this->point_cloud_message.is_dense = true;
        this->point_cloud_message.point_step = sizeof(float) * 4;// x,y,z,intensity each are 4 bytes in size => 4 floats × 4 bytes => 16 bytes the size of each point

        this->tf_buffer = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);

        this->transform_broadcaster = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
        RCLCPP_INFO(this->get_logger(), "RPLIDAR_C1 StaticTransformBroadcaster initialized successfully!");

        // //we broadcast once so the *lockupTransform* call inside our *increment_point_into_point_cloud* function can see a lidar transformation. Moreover, since the lidar is rigdly mounted on robot, we only need to broadcast once during the whole code lifetime
        // geometry_msgs::msg::TransformStamped static_transform;
        // static_transform.header.stamp = this->get_clock()->now();
        // static_transform.header.frame_id = this->robot_target_frame_id;
        // static_transform.child_frame_id = this->point_cloud_frame_id;
        // static_transform.transform.translation.x = this->lidar_offset.x();
        // static_transform.transform.translation.y = this->lidar_offset.y();
        // static_transform.transform.translation.z = this->lidar_offset.z();

        // tf2::Quaternion quat;
        // quat.setRPY(0, 0, 0);//no rotation
        // static_transform.transform.rotation = tf2::toMsg(quat);
        // this->transform_broadcaster->sendTransform(static_transform);

        this->robot_odometry_subscription = this->create_subscription<nav_msgs::msg::Odometry>(this->robot_odometry_subscription_topic, 10, [this](const nav_msgs::msg::Odometry& message){ this->stored_odometry_message = message;});
        this->robot_imu_subscription = this->create_subscription<sensor_msgs::msg::Imu>(this->robot_imu_subscription_topic, 10, [this](const sensor_msgs::msg::Imu& message){ this->stored_imu_message = message;});

    };

    this->callback_timer = this->create_wall_timer(std::chrono::milliseconds(callback_delay_ms), [this](){ this->data_callback(); });

};
