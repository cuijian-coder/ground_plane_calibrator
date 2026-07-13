#ifndef GROUND_PLANE_CALIBRATOR_GROUND_PLANE_CALIBRATOR_H
#define GROUND_PLANE_CALIBRATOR_GROUND_PLANE_CALIBRATOR_H

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <visualization_msgs/Marker.h>
#include <Eigen/Dense>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <mutex>
#include <string>
#include <vector>

#include "ground_plane_calibrator/PlaneCoefficients.h"
#include "ground_plane_calibrator/hybrid_ground_segmenter.h"

namespace ground_plane_calibrator
{

/**
 * @brief Collects point clouds for a configurable duration and fits a ground plane.
 *
 * The resulting plane is published in the form:
 *   A*x + B*y + C*z + D = 0
 * where [A, B, C] is the unit normal and D is the plane offset.
 *
 * Usage:
 *   1. Node starts.
 *   2. Incoming point clouds are accumulated for collect_duration seconds.
 *   3. After collection, a RANSAC + least-squares plane fit is performed.
 *   4. The resulting PlaneCoefficients message is published periodically.
 */
class GroundPlaneCalibrator
{
public:
  GroundPlaneCalibrator(ros::NodeHandle& nh, ros::NodeHandle& pnh);

private:
  void loadParameters();

  void pointCloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg);

  void publishTimerCallback(const ros::TimerEvent& event);

  /**
   * @brief Fit a plane from the accumulated point cloud.
   * @param normal Output unit normal (A, B, C).
   * @param d Output plane offset D.
   * @return true if a valid plane was found.
   */
  bool fitPlane(Eigen::Vector3d& normal, double& d);

  void publishPlane(const Eigen::Vector3d& normal, double d);

  visualization_msgs::Marker buildPlaneMarker(const Eigen::Vector3d& normal,
                                              double d,
                                              const std_msgs::Header& header) const;

  // Plane fitting helpers (RANSAC + least-squares refinement).
  bool fitPlaneRansac(const std::vector<Eigen::Vector3d>& points,
                      Eigen::Vector3d& best_normal,
                      double& best_d,
                      std::vector<size_t>& inlier_indices) const;

  bool refinePlaneFromInliers(const std::vector<Eigen::Vector3d>& points,
                              const std::vector<size_t>& inlier_indices,
                              Eigen::Vector3d& normal,
                              double& d) const;

  bool computePlaneFromSamples(const std::vector<Eigen::Vector3d>& points,
                               size_t i0,
                               size_t i1,
                               size_t i2,
                               Eigen::Vector3d& normal,
                               double& d) const;

  size_t countInliers(const std::vector<Eigen::Vector3d>& points,
                      const Eigen::Vector3d& normal,
                      double d,
                      double threshold) const;

  bool isValidPlane(const Eigen::Vector3d& normal) const;

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber cloud_sub_;
  ros::Publisher plane_pub_;
  ros::Publisher marker_pub_;
  ros::Timer publish_timer_;

  std::string point_cloud_topic_;
  double collect_duration_;
  double publish_rate_;
  double ransac_distance_threshold_;
  int ransac_max_iterations_;
  double max_plane_angle_deg_;
  int min_candidate_points_;
  double min_inlier_ratio_;
  int frame_sampling_;

  ros::Time start_time_;
  int frame_count_;
  bool finished_collecting_;
  bool plane_ready_;

  pcl::PointCloud<pcl::PointXYZ>::Ptr accumulated_cloud_;
  mutable std::mutex cloud_mutex_;

  std::string last_frame_id_;

  HybridGroundSegmenter ground_segmenter_;

  Eigen::Vector3d cached_normal_;
  double cached_d_;
  mutable std::mutex plane_mutex_;
};

}  // namespace ground_plane_calibrator

#endif  // GROUND_PLANE_CALIBRATOR_GROUND_PLANE_CALIBRATOR_H
