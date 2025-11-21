

#include "robot_gui/robot_gui_class.h"
#include "ros/init.h"
#include "ros/node_handle.h"
#include "ros/rate.h"
#include <ros/ros.h>
#include <thread>

int main(int argc, char **argv) {
  ros::init(argc, argv, "robot_gui_node");
  ros::NodeHandle nh;
  RobotGUI robot_gui = RobotGUI(&nh);

  // Start async thread for subscriber callbacks
  ros::AsyncSpinner sub_spin(2);
  sub_spin.start();

  // All node pusblishing happens here
  ros::Rate rate(10);

  while (ros::ok()) {

    robot_gui.run();

    // publish movement commands
    robot_gui.publishTeleop();

    rate.sleep();
  }

  return 0;
}