#include <ros/ros.h>
#include "novatel_oem7_driver/replayer.hpp"

int main(int argc, char* argv[0])
{
  using namespace novatel_oem7_driver;

  ros::init(argc, argv, "cpt7_replay_node");
  ros::NodeHandlePtr nh(new ros::NodeHandle("~"));

  std::shared_ptr<RosbagRangeDataProcessorRos> rosbagRangeDataProcessorRos;
  // Write me a nice function that checks if parameters exist in the rosparam server.
  rosbagRangeDataProcessorRos = std::make_shared<RosbagRangeDataProcessorRos>(nh);
  try
  {
    rosbagRangeDataProcessorRos->initialize();
  }
  catch (const std::exception& error)
  {
    ROS_FATAL_STREAM("CPT7 replay initialization failed: " << error.what());
    ros::shutdown();
    return 1;
  }

  ros::shutdown();
  return 0;
}
