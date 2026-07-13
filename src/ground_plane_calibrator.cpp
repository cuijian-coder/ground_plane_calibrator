#include "ground_plane_calibrator/ground_plane_calibrator.h"

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/filter.h>
#include <Eigen/Dense>
#include <cmath>
#include <random>
#include <numeric>

namespace ground_plane_calibrator
{

namespace
{

Eigen::Vector3d ComputeNormal(const Eigen::Vector3d& a,
                              const Eigen::Vector3d& b,
                              const Eigen::Vector3d& c)
{
  Eigen::Vector3d ab = b - a;
  Eigen::Vector3d ac = c - a;
  Eigen::Vector3d n = ab.cross(ac);
  const double norm = n.norm();
  if (norm < 1e-9)
  {
    return Eigen::Vector3d::UnitZ();
  }
  return n / norm;
}

}  // namespace

GroundPlaneCalibrator::GroundPlaneCalibrator(ros::NodeHandle& nh, ros::NodeHandle& pnh)
  : nh_(nh), pnh_(pnh),
    ground_segmenter_(ros::NodeHandle(pnh, "ground_segmentation")),
    start_time_(ros::Time::now()),
    frame_count_(0),
    finished_collecting_(false),
    plane_ready_(false),
    accumulated_cloud_(new pcl::PointCloud<pcl::PointXYZ>),
    cached_normal_(Eigen::Vector3d::UnitZ()),
    cached_d_(0.0)
{
  loadParameters();

  plane_pub_ = nh_.advertise<PlaneCoefficients>("ground_plane/coefficients", 1, true);
  marker_pub_ = nh_.advertise<visualization_msgs::Marker>("ground_plane/marker", 1, true);

  cloud_sub_ = nh_.subscribe(point_cloud_topic_, 1,
                             &GroundPlaneCalibrator::pointCloudCallback, this);

  publish_timer_ = nh_.createTimer(ros::Duration(1.0 / publish_rate_),
                                   &GroundPlaneCalibrator::publishTimerCallback, this);

  ROS_INFO("GroundPlaneCalibrator started.");
  ROS_INFO("Point cloud topic: %s", point_cloud_topic_.c_str());
  ROS_INFO("Collect duration: %.2f s", collect_duration_);
  ROS_INFO("Publish rate: %.2f Hz", publish_rate_);
}

void GroundPlaneCalibrator::loadParameters()
{
  pnh_.param<std::string>("point_cloud_topic", point_cloud_topic_, "/camera/depth_registered/points");
  pnh_.param("collect_duration", collect_duration_, 7.5);
  pnh_.param("publish_rate", publish_rate_, 1.0);
  pnh_.param("ransac_distance_threshold", ransac_distance_threshold_, 0.03);
  pnh_.param("ransac_max_iterations", ransac_max_iterations_, 100);
  pnh_.param("max_plane_angle_deg", max_plane_angle_deg_, 20.0);
  pnh_.param("min_candidate_points", min_candidate_points_, 3);
  pnh_.param("min_inlier_ratio", min_inlier_ratio_, 0.30);
  pnh_.param("frame_sampling", frame_sampling_, 1);

  if (collect_duration_ <= 0.0)
  {
    ROS_WARN("collect_duration must be positive, reset to 7.5");
    collect_duration_ = 7.5;
  }
  if (publish_rate_ <= 0.0)
  {
    ROS_WARN("publish_rate must be positive, reset to 1.0");
    publish_rate_ = 1.0;
  }
  if (frame_sampling_ < 1)
  {
    frame_sampling_ = 1;
  }
}

void GroundPlaneCalibrator::pointCloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg)
{
  // Once collection is done, ignore further clouds.
  if (finished_collecting_)
  {
    return;
  }

  const ros::Duration elapsed = ros::Time::now() - start_time_;
  if (elapsed.toSec() >= collect_duration_)
  {
    finished_collecting_ = true;
    ROS_INFO("Collection finished after %.2f s, accumulated %d frames, %zu points",
             elapsed.toSec(), frame_count_, accumulated_cloud_->size());

    Eigen::Vector3d normal;
    double d = 0.0;
    if (fitPlane(normal, d))
    {
      {
        std::lock_guard<std::mutex> lock(plane_mutex_);
        cached_normal_ = normal;
        cached_d_ = d;
        plane_ready_ = true;
      }
      publishPlane(normal, d);
    }
    else
    {
      ROS_ERROR("Failed to fit ground plane from accumulated cloud");
    }
    return;
  }

  ++frame_count_;

  {
    std::lock_guard<std::mutex> lock(cloud_mutex_);
    last_frame_id_ = cloud_msg->header.frame_id;
  }

  if ((frame_count_ % frame_sampling_) != 0)
  {
    return;
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::fromROSMsg(*cloud_msg, *cloud);

  // Remove NaN points.
  std::vector<int> indices;
  pcl::removeNaNFromPointCloud(*cloud, *cloud, indices);

  {
    std::lock_guard<std::mutex> lock(cloud_mutex_);
    *accumulated_cloud_ += *cloud;
  }

  ROS_INFO_THROTTLE(1.0,
                    "Collecting... %.2f / %.2f s, frames: %d, accumulated points: %zu",
                    elapsed.toSec(), collect_duration_, frame_count_, accumulated_cloud_->size());
}

void GroundPlaneCalibrator::publishTimerCallback(const ros::TimerEvent& event)
{
  if (!plane_ready_)
  {
    return;
  }

  Eigen::Vector3d normal;
  double d = 0.0;
  {
    std::lock_guard<std::mutex> lock(plane_mutex_);
    normal = cached_normal_;
    d = cached_d_;
  }

  publishPlane(normal, d);
}

bool GroundPlaneCalibrator::fitPlane(Eigen::Vector3d& normal, double& d)
{
  pcl::PointCloud<pcl::PointXYZI>::Ptr input_cloud(new pcl::PointCloud<pcl::PointXYZI>);
  {
    std::lock_guard<std::mutex> lock(cloud_mutex_);
    if (accumulated_cloud_->empty())
    {
      ROS_WARN("No accumulated points to fit plane");
      return false;
    }

    // Convert accumulated PointXYZ cloud to PointXYZI for the ground segmenter.
    input_cloud->reserve(accumulated_cloud_->size());
    for (const auto& pt : accumulated_cloud_->points)
    {
      if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z))
      {
        pcl::PointXYZI p;
        p.x = pt.x;
        p.y = pt.y;
        p.z = pt.z;
        p.intensity = 0.0f;
        input_cloud->points.push_back(p);
      }
    }
  }

  if (input_cloud->size() < 3)
  {
    ROS_WARN("Not enough valid points to segment ground: %zu", input_cloud->size());
    return false;
  }

  input_cloud->width = static_cast<uint32_t>(input_cloud->size());
  input_cloud->height = 1;
  input_cloud->is_dense = true;

  auto result = ground_segmenter_.Run(input_cloud);

  ROS_INFO("Ground segmentation result: input %zu, ground %zu, obstacle %zu",
           input_cloud->size(), result.ground_cloud->size(), result.obstacle_cloud->size());

  std::vector<Eigen::Vector3d> points;
  points.reserve(result.ground_cloud->size());
  for (const auto& pt : result.ground_cloud->points)
  {
    if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z))
    {
      points.emplace_back(static_cast<double>(pt.x),
                          static_cast<double>(pt.y),
                          static_cast<double>(pt.z));
    }
  }

  if (points.size() < 3)
  {
    ROS_WARN("Not enough ground points to fit plane: %zu", points.size());
    return false;
  }

  ROS_INFO("Fitting plane from %zu ground points", points.size());

  std::vector<size_t> inlier_indices;
  if (fitPlaneRansac(points, normal, d, inlier_indices))
  {
    ROS_INFO("Ground plane (RANSAC): A=%.6f B=%.6f C=%.6f D=%.6f, inliers=%zu/%zu",
             normal.x(), normal.y(), normal.z(), d,
             inlier_indices.size(), points.size());
    return true;
  }

  // Fallback: least-squares plane fit on all ground points.
  std::vector<size_t> all_indices(points.size());
  std::iota(all_indices.begin(), all_indices.end(), 0);
  if (refinePlaneFromInliers(points, all_indices, normal, d))
  {
    ROS_INFO("Ground plane (LS fallback): A=%.6f B=%.6f C=%.6f D=%.6f, points=%zu",
             normal.x(), normal.y(), normal.z(), d, points.size());
    return true;
  }

  ROS_ERROR("Failed to estimate ground plane from %zu ground points", points.size());
  return false;
}

void GroundPlaneCalibrator::publishPlane(const Eigen::Vector3d& normal, double d)
{
  std::string frame_id;
  {
    std::lock_guard<std::mutex> lock(cloud_mutex_);
    frame_id = last_frame_id_;
  }
  if (frame_id.empty())
  {
    frame_id = "camera_color_optical_frame";
  }

  PlaneCoefficients msg;
  msg.header.stamp = ros::Time::now();
  msg.header.frame_id = frame_id;
  msg.A = normal.x();
  msg.B = normal.y();
  msg.C = normal.z();
  msg.D = d;

  plane_pub_.publish(msg);

  visualization_msgs::Marker marker = buildPlaneMarker(normal, d, msg.header);
  marker_pub_.publish(marker);

  ROS_INFO_THROTTLE(1.0,
                    "Published ground plane: A=%.6f B=%.6f C=%.6f D=%.6f",
                    msg.A, msg.B, msg.C, msg.D);
}

visualization_msgs::Marker GroundPlaneCalibrator::buildPlaneMarker(
    const Eigen::Vector3d& normal,
    double d,
    const std_msgs::Header& header) const
{
  visualization_msgs::Marker marker;
  marker.header = header;
  marker.ns = "ground_plane";
  marker.id = 0;
  marker.type = visualization_msgs::Marker::ARROW;
  marker.action = visualization_msgs::Marker::ADD;

  // Centroid of the plane is at -D * n (closest point to origin).
  const Eigen::Vector3d centroid = -d * normal;

  marker.pose.position.x = centroid.x();
  marker.pose.position.y = centroid.y();
  marker.pose.position.z = centroid.z();

  // Align arrow with plane normal.
  const Eigen::Vector3d z_axis = Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d axis = z_axis.cross(normal);
  const double angle = std::atan2(axis.norm(), z_axis.dot(normal));
  if (axis.norm() > 1e-9)
  {
    const Eigen::Vector3d unit_axis = axis.normalized();
    marker.pose.orientation.x = unit_axis.x() * std::sin(angle / 2.0);
    marker.pose.orientation.y = unit_axis.y() * std::sin(angle / 2.0);
    marker.pose.orientation.z = unit_axis.z() * std::sin(angle / 2.0);
    marker.pose.orientation.w = std::cos(angle / 2.0);
  }
  else
  {
    marker.pose.orientation.w = 1.0;
  }

  marker.scale.x = 0.3;
  marker.scale.y = 0.05;
  marker.scale.z = 0.05;
  marker.color.r = 0.0f;
  marker.color.g = 1.0f;
  marker.color.b = 0.0f;
  marker.color.a = 0.8f;

  marker.lifetime = ros::Duration(2.0 / publish_rate_);

  return marker;
}

bool GroundPlaneCalibrator::fitPlaneRansac(const std::vector<Eigen::Vector3d>& points,
                                           Eigen::Vector3d& best_normal,
                                           double& best_d,
                                           std::vector<size_t>& inlier_indices) const
{
  inlier_indices.clear();
  const size_t num_points = points.size();
  if (num_points < 3)
  {
    return false;
  }

  std::mt19937 rng(0);
  std::uniform_int_distribution<size_t> dist(0, num_points - 1);

  size_t best_inlier_count = 0;
  Eigen::Vector3d best_n = Eigen::Vector3d::UnitZ();
  double best_offset = 0.0;

  for (int iter = 0; iter < ransac_max_iterations_; ++iter)
  {
    size_t i0 = 0, i1 = 0, i2 = 0;
    do
    {
      i0 = dist(rng);
      i1 = dist(rng);
      i2 = dist(rng);
    } while (i0 == i1 || i0 == i2 || i1 == i2);

    Eigen::Vector3d n;
    double d = 0.0;
    if (!computePlaneFromSamples(points, i0, i1, i2, n, d))
    {
      continue;
    }

    const size_t inlier_count = countInliers(points, n, d, ransac_distance_threshold_);
    if (inlier_count > best_inlier_count)
    {
      best_inlier_count = inlier_count;
      best_n = n;
      best_offset = d;
    }
  }

  if (best_inlier_count < static_cast<size_t>(min_candidate_points_))
  {
    return false;
  }

  const double inlier_ratio = static_cast<double>(best_inlier_count) /
                              static_cast<double>(num_points);
  if (inlier_ratio < min_inlier_ratio_)
  {
    return false;
  }

  inlier_indices.clear();
  for (size_t i = 0; i < points.size(); ++i)
  {
    const double dist_signed = best_n.dot(points[i]) + best_offset;
    if (std::abs(dist_signed) <= ransac_distance_threshold_)
    {
      inlier_indices.push_back(i);
    }
  }

  return refinePlaneFromInliers(points, inlier_indices, best_normal, best_d);
}

bool GroundPlaneCalibrator::refinePlaneFromInliers(const std::vector<Eigen::Vector3d>& points,
                                                   const std::vector<size_t>& inlier_indices,
                                                   Eigen::Vector3d& normal,
                                                   double& d) const
{
  if (inlier_indices.size() < 3)
  {
    return false;
  }

  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (size_t idx : inlier_indices)
  {
    mean += points[idx];
  }
  mean /= static_cast<double>(inlier_indices.size());

  Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
  for (size_t idx : inlier_indices)
  {
    const Eigen::Vector3d diff = points[idx] - mean;
    scatter += diff * diff.transpose();
  }

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(scatter);
  if (solver.info() != Eigen::Success)
  {
    return false;
  }

  normal = solver.eigenvectors().col(0);
  if (normal.z() < 0.0)
  {
    normal = -normal;
  }
  if (!isValidPlane(normal))
  {
    return false;
  }

  d = -normal.dot(mean);
  return true;
}

bool GroundPlaneCalibrator::computePlaneFromSamples(const std::vector<Eigen::Vector3d>& points,
                                                    size_t i0,
                                                    size_t i1,
                                                    size_t i2,
                                                    Eigen::Vector3d& normal,
                                                    double& d) const
{
  normal = ComputeNormal(points[i0], points[i1], points[i2]);
  if (!isValidPlane(normal))
  {
    return false;
  }
  d = -(normal.dot(points[i0]));
  return true;
}

size_t GroundPlaneCalibrator::countInliers(const std::vector<Eigen::Vector3d>& points,
                                           const Eigen::Vector3d& normal,
                                           double d,
                                           double threshold) const
{
  size_t inlier_count = 0;
  for (const auto& pt : points)
  {
    const double dist_signed = normal.dot(pt) + d;
    if (std::abs(dist_signed) <= threshold)
    {
      ++inlier_count;
    }
  }
  return inlier_count;
}

bool GroundPlaneCalibrator::isValidPlane(const Eigen::Vector3d& normal) const
{
  const double angle_rad = std::acos(std::abs(normal.z()));
  const double angle_deg = angle_rad * 180.0 / M_PI;
  return angle_deg <= max_plane_angle_deg_;
}

}  // namespace ground_plane_calibrator
