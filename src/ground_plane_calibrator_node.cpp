#include <ros/ros.h>
#include "ground_plane_calibrator/ground_plane_calibrator.h"

int main(int argc, char** argv)
{
  ros::init(argc, argv, "ground_plane_calibrator_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  ground_plane_calibrator::GroundPlaneCalibrator calibrator(nh, pnh);

  ros::spin();
  return 0;
}
