#pragma once

//#include "robot_gui/cvui.h"
#include "robot_gui/cvui.h"
#include "robotinfo_msgs/RobotInfo10Fields.h"
#include "ros/publisher.h"
#include "ros/service_client.h"
#include "ros/subscriber.h"
#include "std_srvs/Empty.h"
#include "std_srvs/Trigger.h"
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <opencv2/opencv.hpp>
#include <ros/node_handle.h>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <string>
#include <vector>

class RobotGUI {

private:
  // configuration parameters
  const std::string WINDOW_NAME = "Robot Control Panel";
  const float ANGULAR_VEL_STEP = 0.05;
  const float LINEAR_VEL_STEP = 0.05;
  const bool JUMP_UP_DN_VEL =
      false; /* this parameter causes switching vel direction to happen
              immediately by zeroing velocity value before applying inc/dec
              value */

  // private data members
  cv::Mat frame;
  ros::NodeHandle *nh;
  ros::ServiceClient get_dist_client;
  ros::ServiceClient rst_dist_client;
  ros::Publisher ctrl_pub;
  ros::Subscriber odom_sub;
  ros::Subscriber info_sub;
  float odom_x;
  float odom_y;
  float odom_z;
  std::vector<float> angular_vel = std::vector<float>(3);
  std::vector<float> linear_vel = std::vector<float>(3);
  float travel_dist;
  std::vector<std::string> robot_info = std::vector<std::string>(10);

public:
  RobotGUI(){};
  RobotGUI(ros::NodeHandle *node_handle);
  void run();
  void init_gui();
  void publishTeleop();
  void odomCallback(const nav_msgs::OdometryConstPtr &msg);
  void infoCallback(const robotinfo_msgs::RobotInfo10Fields &msg);
  void callGetDistanceService();
  void callResetDistanceService();
  void incrementLinearVelocity();
  void decrementLinearVelocity();
  void incrementAngularVelocity();
  void decrementAngularVelocity();
  void stopRobot();
  float getOdomX();
  float getOdomY();
  float getOdomZ();
  float getTravelDistance();
  std::vector<float> getAngularVelocity();
  std::vector<float> getLinearVelocity();
  std::vector<std::string> getRobotInfo();
  std::string toString(float value, int precision);
};