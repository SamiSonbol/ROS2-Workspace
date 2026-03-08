#include "drive/drive.hpp"

using std::placeholders::_1;
namespace drive{

Drive::Drive() : Node("Drive"){
	this->publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);
	laser_sub = this->create_subscription<sensor_msgs::msg::LaserScan>("RPLIDAR_C1/laser_scan", 1, std::bind(&Drive::laser_callback, this, _1));
}
void Drive::laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg){
    
    int ranges_size = msg->ranges.size();
	this->frontScan = msg->ranges[0];
    this->leftScan = msg->ranges[static_cast<int>(ranges_size * 0.75)];
    this->rightScan = msg->ranges[static_cast<int>(ranges_size * 0.25)];
    this->backScan = msg->ranges[static_cast<int>(ranges_size * 0.50)];
    RCLCPP_INFO(this->get_logger(), "this frontScan: %3f \n", this->frontScan);
    RCLCPP_INFO(this->get_logger(), "this leftScan: %3f \n", this->leftScan);
    RCLCPP_INFO(this->get_logger(), "this rightScan: %3f \n", this->rightScan);
    RCLCPP_INFO(this->get_logger(), "this backScan: %3f \n", this->backScan);


    // Setze die Geschwindigkeitsbefehle basierend auf den Abständen
    auto pub_msg = geometry_msgs::msg::Twist();
    double cur_val = 0;
    double max_val = 0;
    int max_value_index;
    int iterations = ranges_size + static_cast<int>(0.375 * ranges_size) + 1;
    for (int i = static_cast<int>(0.625 * ranges_size); i < iterations; i++){
        cur_val = msg->ranges[i % ranges_size];
        if (cur_val >= max_val){
            max_val = cur_val;
            max_value_index = i % ranges_size;
        }    
    }

    // Logik zur Hindernisvermeidung
    if(frontScan > 0.12){
        //pub_msg.linear.x = 0.0;
        //pub_msg.angular.z = 0.0;
     
        pub_msg.linear.x = 0.08;
        pub_msg.angular.z = 0.0;
        publisher_->publish(pub_msg);
        
    } else if(leftScan > frontScan && frontScan <= 0.1  && leftScan > rightScan ) {
        RCLCPP_INFO(this->get_logger(), "this rotate left:\n");
        pub_msg.linear.x = 0.0;
        //pub_msg.angular.z = 0.0;
        pub_msg.angular.z = 0.4;
        publisher_->publish(pub_msg);

        //this->rotate(90);

    } else if(rightScan > frontScan && frontScan <= 0.1 && rightScan > leftScan){
        //this->rotate(-90);
        RCLCPP_INFO(this->get_logger(), "this rotate right:\n");

        pub_msg.linear.x = 0.0;
        //pub_msg.angular.z = 0.0;
        pub_msg.angular.z = -0.45;
        publisher_->publish(pub_msg);

    }
    /*else if (backScan > leftScan && backScan > frontScan && backScan > rightScan){
        this->rotate(170);
    }
    ((max_value_index/ranges_size) * 360)
    */
		  
}

double drive::Drive::calculate_needed_time_for_angular_rotation(const double &rotation_angle_in_radians) {

  return std::fabs(rotation_angle_in_radians / 0.4);

};

void drive::Drive::rotate(const double& rotation_angle_in_grad) {

  geometry_msgs::msg::Twist velocity_vector;
  velocity_vector.linear.x = 0.0;
  velocity_vector.linear.y = 0.0;
  velocity_vector.linear.z = 0.0;
  velocity_vector.angular.x = 0.0;
  velocity_vector.angular.y = 0.0;

  if (rotation_angle_in_grad > 0.0) {

    velocity_vector.angular.z = -0.4;

  } else {

    velocity_vector.angular.z = 0.4;

  };

  double rotation_angle_in_radians = rotation_angle_in_grad * (M_PI / 180.0);
  double time_limit = this->calculate_needed_time_for_angular_rotation(rotation_angle_in_radians);

  double delta_time = 0.0;
  double last_recorded_time = this->get_clock()->now().seconds();
  while (true) {

    this->publisher_->publish(velocity_vector);
    delta_time = this->get_clock()->now().seconds() - last_recorded_time;

    if (delta_time >= time_limit) { break; };

  };

};


}

 /*
	// Analysiere die Scan-Daten um Hindernisse zu erkennen:
	std::vector<double> front_distances; 
	std::vector<double> left_distances;
	std::vector<double> right_distances;
	
    //frontRange
    size_t starting_index_of_front_view = static_cast<int>(ranges_size * 0.875);
    size_t ending_index_of_front_view = static_cast<int>(ranges_size * 0.125);
    size_t loop_limit_front_view = ranges_size + starting_index_of_front_view;
    for (size_t i = starting_index_of_front_view; i < loop_limit_front_view; i++) {
        double range = msg->ranges[i % ranges_size];
        if(range >= msg->range_min && range <= msg->range_max){
            front_distances.emplace_back(range);
        }

    }
    //leftRange
    size_t starting_index_of_left_view = static_cast<int>(ranges_size * 0.625);
		size_t ending_index_of_left_view = starting_index_of_front_view;
		size_t loop_limit_left_view = ending_index_of_left_view + 1;
		for (size_t i = starting_index_of_left_view; i < loop_limit_left_view; i++) {
			double range = msg->ranges[i % ranges_size];
			if (range >= msg->range_min && range <= msg->range_max){
				left_distances.emplace_back(range);

			}
		}

    //rightRange
    size_t starting_index_of_right_view = ending_index_of_front_view;
    size_t ending_index_of_right_view = static_cast<int>(ranges_size * 0.375);
    size_t loop_limit_right_view = ending_index_of_right_view + 1;
    for (size_t i = starting_index_of_right_view; i < loop_limit_right_view; i++) {
        double range = msg->ranges[i % ranges_size];
        if (range >= msg->range_min && range <= msg->range_max){
            right_distances.emplace_back(range);
        }
    }
	
    int counter = 0;

		int n_points_to_flag_as_obstacle_front = front_distances.size() * 0.778;
		for(auto& distance : front_distances) {
			
			if (distance <= min_safe_distance_from_obstacle){
				counter +=1;
			}
			
			if (counter >= n_points_to_flag_as_obstacle_front) {
				counter = 0;
				this->front_flag = true;
				break;
			};
		}
		counter = 0;

		int n_points_to_flag_as_obstacle_left = left_distances.size() * 0.778;
		for(auto& distance : left_distances){
			if (distance <= min_safe_distance_from_obstacle){
				counter +=1;
			}
			if (counter >= n_points_to_flag_as_obstacle_left) {
				counter = 0;
				this->left_flag = true;
				break;
			};
		}
		counter = 0;

		int n_points_to_flag_as_obstacle_right = right_distances.size() * 0.778;
		for(auto& distance : right_distances){
			if (distance <= min_safe_distance_from_obstacle){
				counter +=1;
			}
			if (counter >= n_points_to_flag_as_obstacle_right) {
				counter = 0;
				this->right_flag = true;
				break;
			};
		}
		counter = 0;


    */

   /*
    RCLCPP_INFO(this->get_logger(), "this frontScan: %3f \n", this->leftScan);
    RCLCPP_INFO(this->get_logger(), "this frontScan: %3f \n", this->rightScan);
    RCLCPP_INFO(this->get_logger(), "this frontScan: %3f \n", this->backScan);
    */