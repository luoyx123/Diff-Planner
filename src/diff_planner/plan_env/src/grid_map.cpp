#include "plan_env/grid_map.h"

#include <algorithm>
#include <chrono>
#include <functional>
#include <limits>

#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>

void GridMap::initMap(const rclcpp::Node::SharedPtr &nh)
{
  node_ = nh;

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  /* get parameter */
  // double x_size, y_size, z_size;
  mp_.pose_type_ = node_->declare_parameter("grid_map/pose_type", 1);
  mp_.frame_id_ = node_->declare_parameter("grid_map/frame_id", string("world"));
  mp_.odom_depth_timeout_ = node_->declare_parameter("grid_map/odom_depth_timeout", 1.0);

  mp_.resolution_ = node_->declare_parameter("grid_map/resolution", -1.0);
  mp_.local_update_range3d_(0) = node_->declare_parameter("grid_map/local_update_range_x", -1.0);
  mp_.local_update_range3d_(1) = node_->declare_parameter("grid_map/local_update_range_y", -1.0);
  mp_.local_update_range3d_(2) = node_->declare_parameter("grid_map/local_update_range_z", -1.0);
  mp_.obstacles_inflation_ = node_->declare_parameter("grid_map/obstacles_inflation", -1.0);
  mp_.enable_virtual_wall_ = node_->declare_parameter("grid_map/enable_virtual_wall", false);
  mp_.virtual_ceil_ = node_->declare_parameter("grid_map/virtual_ceil", -1.0);
  mp_.virtual_ground_ = node_->declare_parameter("grid_map/virtual_ground", -1.0);
  mp_.use_online_extrinsic_ = node_->declare_parameter("grid_map/use_online_extrinsic", false);
  mp_.publish_in_front_only_ = node_->declare_parameter("grid_map/publish_in_front_only", false);
  mp_.publish_min_dot_ = node_->declare_parameter("grid_map/publish_min_dot", 0.5);
  mp_.use_sim = node_->declare_parameter("grid_map/use_sim", true);

  mp_.fx_ = node_->declare_parameter("grid_map/fx", -1.0);
  mp_.fy_ = node_->declare_parameter("grid_map/fy", -1.0);
  mp_.cx_ = node_->declare_parameter("grid_map/cx", -1.0);
  mp_.cy_ = node_->declare_parameter("grid_map/cy", -1.0);

  mp_.use_depth_filter_ = node_->declare_parameter("grid_map/use_depth_filter", true);
  mp_.depth_filter_tolerance_ = node_->declare_parameter("grid_map/depth_filter_tolerance", -1.0);
  mp_.depth_filter_mindist_ = node_->declare_parameter("grid_map/depth_filter_mindist", 0.1);
  mp_.depth_filter_margin_ = node_->declare_parameter("grid_map/depth_filter_margin", -1);
  mp_.k_depth_scaling_factor_ = node_->declare_parameter("grid_map/k_depth_scaling_factor", -1.0);
  mp_.skip_pixel_ = node_->declare_parameter("grid_map/skip_pixel", -1);

  mp_.p_hit_ = node_->declare_parameter("grid_map/p_hit", 0.70);
  mp_.p_miss_ = node_->declare_parameter("grid_map/p_miss", 0.35);
  mp_.p_min_ = node_->declare_parameter("grid_map/p_min", 0.12);
  mp_.p_max_ = node_->declare_parameter("grid_map/p_max", 0.97);
  mp_.p_occ_ = node_->declare_parameter("grid_map/p_occ", 0.80);
  mp_.fading_time_ = node_->declare_parameter("grid_map/fading_time", 1000.0);
  mp_.min_ray_length_ = node_->declare_parameter("grid_map/min_ray_length", 0.1);

  mp_.show_occ_time_ = node_->declare_parameter("grid_map/show_occ_time", false);

  mp_.inf_grid_ = ceil((mp_.obstacles_inflation_ - 1e-5) / mp_.resolution_);
  if (mp_.inf_grid_ > 4)
  {
    mp_.inf_grid_ = 4;
    mp_.resolution_ = mp_.obstacles_inflation_ / mp_.inf_grid_;
    RCLCPP_WARN(node_->get_logger(), "Inflation is too big, which will cause siginificant computation! Resolution enalrged to %f automatically.", mp_.resolution_);
  }

  mp_.resolution_inv_ = 1 / mp_.resolution_;
  mp_.local_update_range3i_ = (mp_.local_update_range3d_ * mp_.resolution_inv_).array().ceil().cast<int>();
  mp_.local_update_range3d_ = mp_.local_update_range3i_.array().cast<double>() * mp_.resolution_;
  md_.ringbuffer_size3i_ = 2 * mp_.local_update_range3i_;
  md_.ringbuffer_inf_size3i_ = md_.ringbuffer_size3i_ + Eigen::Vector3i(2 * mp_.inf_grid_, 2 * mp_.inf_grid_, 2 * mp_.inf_grid_);

  mp_.prob_hit_log_ = logit(mp_.p_hit_);
  mp_.prob_miss_log_ = logit(mp_.p_miss_);
  mp_.clamp_min_log_ = logit(mp_.p_min_);
  mp_.clamp_max_log_ = logit(mp_.p_max_);
  mp_.min_occupancy_log_ = logit(mp_.p_occ_);

  cout << "hit: " << mp_.prob_hit_log_ << endl;
  cout << "miss: " << mp_.prob_miss_log_ << endl;
  cout << "min log: " << mp_.clamp_min_log_ << endl;
  cout << "max: " << mp_.clamp_max_log_ << endl;
  cout << "thresh log: " << mp_.min_occupancy_log_ << endl;

  // initialize data buffers
  Eigen::Vector3i map_voxel_num3i = 2 * mp_.local_update_range3i_;
  int buffer_size = map_voxel_num3i(0) * map_voxel_num3i(1) * map_voxel_num3i(2);
  int buffer_inf_size = (map_voxel_num3i(0) + 2 * mp_.inf_grid_) * (map_voxel_num3i(1) + 2 * mp_.inf_grid_) * (map_voxel_num3i(2) + 2 * mp_.inf_grid_);
  md_.ringbuffer_origin3i_ = Eigen::Vector3i(0, 0, 0);
  md_.ringbuffer_inf_origin3i_ = Eigen::Vector3i(0, 0, 0);

  // 初始化高程缓冲区
  int buffer_size_2d = map_voxel_num3i(0) * map_voxel_num3i(1);
  md_.elevation_buffer_ = vector<double>(buffer_size_2d, UNKNOWN_HEIGHT);

  md_.occupancy_buffer_ = vector<double>(buffer_size, mp_.clamp_min_log_);
  md_.occupancy_buffer_inflate_ = vector<uint16_t>(buffer_inf_size, 0);

  md_.count_hit_and_miss_ = vector<short>(buffer_size, 0);
  md_.count_hit_ = vector<short>(buffer_size, 0);
  md_.flag_rayend_ = vector<char>(buffer_size, -1);
  md_.flag_traverse_ = vector<char>(buffer_size, -1);
  md_.cache_voxel_ = vector<Eigen::Vector3i>(buffer_size, Eigen::Vector3i(0, 0, 0));

  md_.raycast_num_ = 0;
  md_.proj_points_cnt_ = 0;
  md_.cache_voxel_cnt_ = 0;

  md_.cam2body_ << 1.0, 0.0, 0.0, 0.0,
    0.0, 1.0, 0.0, 0.0,
    0.0, 0.0, 1.0, 0.301,
    0.0, 0.0, 0.0, 1.0;

  /* init callback */
    depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>();
    depth_sub_->subscribe(node_.get(), "grid_map/depth", rmw_qos_profile_sensor_data);
  if (mp_.use_online_extrinsic_)
  {
    extrinsic_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "/vins_estimator/extrinsic", 10, std::bind(&GridMap::extrinsicCallback, this, std::placeholders::_1));
  }

  if (mp_.pose_type_ == POSE_STAMPED)
  {
    pose_sub_ = std::make_shared<message_filters::Subscriber<geometry_msgs::msg::PoseStamped>>();
    pose_sub_->subscribe(node_.get(), "grid_map/pose", rmw_qos_profile_sensor_data);

    sync_image_pose_.reset(new message_filters::Synchronizer<SyncPolicyImagePose>(
        SyncPolicyImagePose(100), *depth_sub_, *pose_sub_));
    sync_image_pose_->registerCallback(std::bind(&GridMap::depthPoseCallback, this, std::placeholders::_1, std::placeholders::_2));
  }
  else if (mp_.pose_type_ == ODOMETRY)
  {
    odom_sub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>();
    odom_sub_->subscribe(node_.get(), "grid_map/odom", rmw_qos_profile_sensor_data);

    sync_image_odom_.reset(new message_filters::Synchronizer<SyncPolicyImageOdom>(
        SyncPolicyImageOdom(100), *depth_sub_, *odom_sub_));
    sync_image_odom_->registerCallback(std::bind(&GridMap::depthOdomCallback, this, std::placeholders::_1, std::placeholders::_2));
  }

  // use odometry and point cloud
  indep_odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "grid_map/odom", 10, std::bind(&GridMap::odomCallback, this, std::placeholders::_1));
  // indep_cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
  //     "grid_map/cloud", 10, std::bind(&GridMap::cloudCallback, this, std::placeholders::_1));

  ground_cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/ground", 10, std::bind(&GridMap::groundCloudCallback, this, std::placeholders::_1));
  obstacle_cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/nonground", 10, std::bind(&GridMap::obstacleCloudCallback, this, std::placeholders::_1));

  occ_timer_ = node_->create_wall_timer(std::chrono::duration<double>(0.032), std::bind(&GridMap::updateOccupancyCallback, this));
  vis_timer_ = node_->create_wall_timer(std::chrono::duration<double>(0.125), std::bind(&GridMap::visCallback, this));
  if (mp_.fading_time_ > 0)
    fading_timer_ = node_->create_wall_timer(std::chrono::duration<double>(0.5), std::bind(&GridMap::fadingCallback, this));

  map_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/occupancy", 10);
  map_inf_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/occupancy_inflate", 10);

  md_.occ_need_update_ = false;
  md_.has_first_depth_ = false;
  md_.has_odom_ = false;
  md_.last_occ_update_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);

  md_.flag_have_ever_received_depth_ = false;
  md_.flag_depth_odom_timeout_ = false;

}

void GridMap::updateOccupancyCallback()
{
  if (!checkDepthOdomNeedupdate())
    return;

  /* update occupancy */
  rclcpp::Time t1, t2, t3, t4, t5;
  t1 = node_->now();

  moveRingBuffer();
  t2 = node_->now();

  projectDepthImage();
  t3 = node_->now();

  if (md_.proj_points_cnt_ > 0)
  {
    raycastProcess();
    t4 = node_->now();

    clearAndInflateLocalMap();
    t5 = node_->now();

    if (mp_.show_occ_time_)
    {
      cout << setprecision(7);
      cout << "t2=" << (t2 - t1).seconds() << " t3=" << (t3 - t2).seconds() << " t4=" << (t4 - t3).seconds() << " t5=" << (t5 - t4).seconds() << endl;

      static int updatetimes = 0;
      static double raycasttime = 0;
      static double max_raycasttime = 0;
      static double inflationtime = 0;
      static double max_inflationtime = 0;
      raycasttime += (t4 - t3).seconds();
      max_raycasttime = max(max_raycasttime, (t4 - t3).seconds());
      inflationtime += (t5 - t4).seconds();
      max_inflationtime = max(max_inflationtime, (t5 - t4).seconds());
      ++updatetimes;

      printf("Raycast(ms): cur t = %lf, avg t = %lf, max t = %lf\n", (t4 - t3).seconds() * 1000, raycasttime / updatetimes * 1000, max_raycasttime * 1000);
      printf("Infaltion(ms): cur t = %lf, avg t = %lf, max t = %lf\n", (t5 - t4).seconds() * 1000, inflationtime / updatetimes * 1000, max_inflationtime * 1000);
    }
  }

  md_.occ_need_update_ = false;
}

void GridMap::visCallback()
{
  if (!mp_.have_initialized_)
    return;

  rclcpp::Time t0 = node_->now();
  publishMapInflate();
  publishMap();
  showElevationMap();
  rclcpp::Time t1 = node_->now();

  if (mp_.show_occ_time_)
  {
    printf("Visualization(ms):%f\n", (t1 - t0).seconds() * 1000);
  }
}

void GridMap::fadingCallback()
{
  const double reduce = (mp_.clamp_max_log_ - mp_.min_occupancy_log_) / (mp_.fading_time_ * 2); // function called at 2Hz
  const double low_thres = mp_.clamp_min_log_ + reduce;

  rclcpp::Time t0 = node_->now();
  for (size_t i = 0; i < md_.occupancy_buffer_.size(); ++i)
  {
    if (md_.occupancy_buffer_[i] > low_thres)
    {
      bool obs_flag = md_.occupancy_buffer_[i] >= mp_.min_occupancy_log_;
      md_.occupancy_buffer_[i] -= reduce;
      if (obs_flag && md_.occupancy_buffer_[i] < mp_.min_occupancy_log_)
      {
        Eigen::Vector3i idx = BufIdx2GlobalIdx(i);
        int inf_buf_idx = globalIdx2InfBufIdx(idx);
        changeInfBuf(false, inf_buf_idx, idx);
      }
    }
  }
  rclcpp::Time t1 = node_->now();

  if (mp_.show_occ_time_)
  {
    printf("Fading(ms):%f\n", (t1 - t0).seconds() * 1000);
  }
}

void GridMap::depthPoseCallback(const sensor_msgs::msg::Image::ConstSharedPtr &img,
                                const geometry_msgs::msg::PoseStamped::ConstSharedPtr &pose)
{
  /* get depth image */
  cv_bridge::CvImagePtr cv_ptr;
  cv_ptr = cv_bridge::toCvCopy(img, img->encoding);

  if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
  {
    (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, mp_.k_depth_scaling_factor_);
  }
  cv_ptr->image.copyTo(md_.depth_image_);

  static bool first_flag = true;
  if (first_flag)
  {
    first_flag = false;
    md_.proj_points_.resize(md_.depth_image_.cols * md_.depth_image_.rows / mp_.skip_pixel_ / mp_.skip_pixel_);
  }

  // std::cout << "depth: " << md_.depth_image_.cols << ", " << md_.depth_image_.rows << std::endl;

  /* get pose */
  md_.camera_pos_(0) = pose->pose.position.x;
  md_.camera_pos_(1) = pose->pose.position.y;
  md_.camera_pos_(2) = pose->pose.position.z;
  md_.camera_r_m_ = Eigen::Quaterniond(pose->pose.orientation.w, pose->pose.orientation.x,
                                       pose->pose.orientation.y, pose->pose.orientation.z)
                        .toRotationMatrix();

  md_.occ_need_update_ = true;
  md_.flag_have_ever_received_depth_ = true;
}

void GridMap::depthOdomCallback(const sensor_msgs::msg::Image::ConstSharedPtr &img,
                                const nav_msgs::msg::Odometry::ConstSharedPtr &odom)
{

  /* get pose */
  Eigen::Quaterniond body_q = Eigen::Quaterniond(odom->pose.pose.orientation.w,
                                                 odom->pose.pose.orientation.x,
                                                 odom->pose.pose.orientation.y,
                                                 odom->pose.pose.orientation.z);
  Eigen::Matrix3d body_r_m = body_q.toRotationMatrix();
  Eigen::Matrix4d body2world;
  body2world.block<3, 3>(0, 0) = body_r_m;
  body2world(0, 3) = odom->pose.pose.position.x;
  body2world(1, 3) = odom->pose.pose.position.y;
  body2world(2, 3) = odom->pose.pose.position.z;
  body2world(3, 3) = 1.0;

  Eigen::Matrix4d cam_T = body2world * md_.cam2body_;
  md_.camera_pos_(0) = cam_T(0, 3);
  md_.camera_pos_(1) = cam_T(1, 3);
  md_.camera_pos_(2) = cam_T(2, 3);
  md_.camera_r_m_ = cam_T.block<3, 3>(0, 0);

  /* get depth image */
  cv_bridge::CvImagePtr cv_ptr;
  cv_ptr = cv_bridge::toCvCopy(img, img->encoding);
  if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
  {
    (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, mp_.k_depth_scaling_factor_);
  }
  cv_ptr->image.copyTo(md_.depth_image_);

  static bool first_flag = true;
  if (first_flag)
  {
    first_flag = false;
    md_.proj_points_.resize(md_.depth_image_.cols * md_.depth_image_.rows / mp_.skip_pixel_ / mp_.skip_pixel_);
  }

  md_.occ_need_update_ = true;
  md_.flag_have_ever_received_depth_ = true;
}

void GridMap::odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &odom)
{
  if (md_.flag_have_ever_received_depth_)
  {
    indep_odom_sub_.reset();
    return;
  }

  /* get pose */
  Eigen::Quaterniond body_q = Eigen::Quaterniond(odom->pose.pose.orientation.w,
                                                 odom->pose.pose.orientation.x,
                                                 odom->pose.pose.orientation.y,
                                                 odom->pose.pose.orientation.z);
  Eigen::Matrix3d body_r_m = body_q.toRotationMatrix();
  Eigen::Matrix4d body2world;
  body2world.block<3, 3>(0, 0) = body_r_m;
  body2world(0, 3) = odom->pose.pose.position.x;
  body2world(1, 3) = odom->pose.pose.position.y;
  body2world(2, 3) = odom->pose.pose.position.z;
  body2world(3, 3) = 1.0;

  Eigen::Matrix4d cam_T = body2world * md_.cam2body_;
  md_.camera_pos_(0) = cam_T(0, 3);
  md_.camera_pos_(1) = cam_T(1, 3);
  md_.camera_pos_(2) = cam_T(2, 3);
  md_.camera_r_m_ = cam_T.block<3, 3>(0, 0);

  md_.has_odom_ = true;
}

// void GridMap::cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
// {
//   if (!md_.has_odom_)
//   {
//     std::cout << "grid_map: no odom!" << std::endl;
//     return;
//   }
//   // 每隔100次点云回调输出一次当前点云数量和相机位置，供调试使用
//   static int cloud_callback_count = 0;
//   cloud_callback_count++;
//   if (cloud_callback_count % 100 == 0)
//   {
//     std::cout << "Cloud callback count: " << cloud_callback_count << ", PointCloud size: " << msg->width * msg->height
//               << ", Camera position: (" << md_.camera_pos_(0) << ", " << md_.camera_pos_(1) << ", " << md_.camera_pos_(2) << ")" << std::endl;
//   }

//   pcl::PointCloud<pcl::PointXYZ> latest_cloud;
//   pcl::fromROSMsg(*msg, latest_cloud);
//   if (latest_cloud.empty())
//     return;
//   if (isnan(md_.camera_pos_(0)) || isnan(md_.camera_pos_(1)) || isnan(md_.camera_pos_(2)))
//     return;
//   md_.proj_points_cnt_ = 0;
//   if (md_.proj_points_.size() < latest_cloud.size())
//     md_.proj_points_.resize(latest_cloud.size());

//   for (const auto &pt : latest_cloud.points)
//   {
//     if (!std::isfinite(pt.x + pt.y + pt.z))
//       continue;
//     md_.proj_points_[md_.proj_points_cnt_++] = Eigen::Vector3d(pt.x, pt.y, pt.z);
//   }
//   moveRingBuffer();          
//   raycastFromCloud();// TODO by glq        
//   clearAndInflateLocalMap(); 
//   md_.occ_need_update_ = true; 
// }

// ==============================================================================
// 2.5D 高程映射与概率过滤核心模块 (UGV Edition)
// ==============================================================================

inline int GridMap::globalIdx2BufIdx2D(const Eigen::Vector2i &id)
{
  int x_buffer = (id(0) - md_.ringbuffer_origin3i_(0)) % md_.ringbuffer_size3i_(0);
  int y_buffer = (id(1) - md_.ringbuffer_origin3i_(1)) % md_.ringbuffer_size3i_(1);
  if (x_buffer < 0) x_buffer += md_.ringbuffer_size3i_(0);
  if (y_buffer < 0) y_buffer += md_.ringbuffer_size3i_(1);
  return md_.ringbuffer_size3i_(0) * y_buffer + x_buffer;
}

double GridMap::getElevation(double x, double y)
{
  Eigen::Vector3i id3d = pos2GlobalIdx(Eigen::Vector3d(x, y, 0.0));
  Eigen::Vector2i id2d(id3d(0), id3d(1));

  // 越界检查
  if (id2d(0) < md_.ringbuffer_lowbound3i_(0) || id2d(0) > md_.ringbuffer_upbound3i_(0) ||
      id2d(1) < md_.ringbuffer_lowbound3i_(1) || id2d(1) > md_.ringbuffer_upbound3i_(1))
      return UNKNOWN_HEIGHT;

  return md_.elevation_buffer_[globalIdx2BufIdx2D(id2d)];
}

double GridMap::getNearestKnownElevation(double x, double y, double search_radius)
{
  double current_z = getElevation(x, y);
  if (current_z != UNKNOWN_HEIGHT) return current_z;

  double min_dist2 = 99999.0;
  double nearest_z = UNKNOWN_HEIGHT;
  int radius_grid = std::ceil(search_radius / mp_.resolution_);

  Eigen::Vector3i center_id = pos2GlobalIdx(Eigen::Vector3d(x, y, 0.0));

  for (int dx = -radius_grid; dx <= radius_grid; ++dx) {
      for (int dy = -radius_grid; dy <= radius_grid; ++dy) {
          if (dx == 0 && dy == 0) continue;
          Eigen::Vector2i n_id(center_id(0) + dx, center_id(1) + dy);

          if (n_id(0) < md_.ringbuffer_lowbound3i_(0) || n_id(0) > md_.ringbuffer_upbound3i_(0) ||
              n_id(1) < md_.ringbuffer_lowbound3i_(1) || n_id(1) > md_.ringbuffer_upbound3i_(1))
              continue;

          double z = md_.elevation_buffer_[globalIdx2BufIdx2D(n_id)];
          if (z != UNKNOWN_HEIGHT) {
              double dist2 = dx*dx + dy*dy;
              if (dist2 < min_dist2) {
                  min_dist2 = dist2;
                  nearest_z = z;
              }
          }
      }
  }
  return nearest_z;
}

void GridMap::showElevationMap()
{
  static const std::string window_name = "grid_map_elevation";
  static bool window_initialized = false;

  const int width = md_.ringbuffer_upbound3i_(0) - md_.ringbuffer_lowbound3i_(0) + 1;
  const int height = md_.ringbuffer_upbound3i_(1) - md_.ringbuffer_lowbound3i_(1) + 1;
  if (width <= 0 || height <= 0)
    return;

  double min_elevation = std::numeric_limits<double>::max();
  double max_elevation = std::numeric_limits<double>::lowest();

  for (int y = md_.ringbuffer_lowbound3i_(1); y <= md_.ringbuffer_upbound3i_(1); ++y)
  {
    for (int x = md_.ringbuffer_lowbound3i_(0); x <= md_.ringbuffer_upbound3i_(0); ++x)
    {
      const double elevation = md_.elevation_buffer_[globalIdx2BufIdx2D(Eigen::Vector2i(x, y))];
      if (elevation == UNKNOWN_HEIGHT)
        continue;

      min_elevation = std::min(min_elevation, elevation);
      max_elevation = std::max(max_elevation, elevation);
    }
  }

  cv::Mat elevation_image(height, width, CV_32FC1, cv::Scalar(0.0f));
  cv::Mat unknown_mask(height, width, CV_8UC1, cv::Scalar(255));
  const bool has_known_elevation = min_elevation <= max_elevation;
  const double elevation_span = max_elevation - min_elevation;

  for (int y = md_.ringbuffer_lowbound3i_(1); y <= md_.ringbuffer_upbound3i_(1); ++y)
  {
    const int row = md_.ringbuffer_upbound3i_(1) - y;
    for (int x = md_.ringbuffer_lowbound3i_(0); x <= md_.ringbuffer_upbound3i_(0); ++x)
    {
      const double elevation = md_.elevation_buffer_[globalIdx2BufIdx2D(Eigen::Vector2i(x, y))];
      if (elevation == UNKNOWN_HEIGHT)
        continue;

      float gray = 0.5f;
      if (has_known_elevation && elevation_span > 1e-6)
      {
        const double normalized = (elevation - min_elevation) / elevation_span;
        gray = static_cast<float>(std::clamp(normalized, 0.0, 1.0));
      }
      const int col = x - md_.ringbuffer_lowbound3i_(0);
      elevation_image.at<float>(row, col) = gray;
      unknown_mask.at<uint8_t>(row, col) = 0;
    }
  }

  if (!window_initialized)
  {
    cv::namedWindow(window_name, cv::WINDOW_NORMAL);
    window_initialized = true;
  }

  cv::Mat elevation_u8;
  elevation_image.convertTo(elevation_u8, CV_8UC1, 255.0);

  cv::Mat color_image;
  cv::applyColorMap(elevation_u8, color_image, cv::COLORMAP_TURBO);
  color_image.setTo(cv::Scalar(0, 0, 0), unknown_mask);

  cv::Mat display_image;
  cv::resize(color_image, display_image, cv::Size(), 4.0, 4.0, cv::INTER_NEAREST);
  cv::imshow(window_name, display_image);
  cv::waitKey(1);
}

// ======================= 地面点回调：构建高程 =======================
void GridMap::groundCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
{
  if (!md_.has_odom_) return;

  Eigen::Matrix3d current_r_m;
  Eigen::Vector3d current_pos;

  if (mp_.use_sim)
  {
    geometry_msgs::msg::TransformStamped transformStamped;
    try {
        // 查询从 "velodyne" 到 "world" 的变换，TimePointZero 表示获取最新时刻的 TF
        transformStamped = tf_buffer_->lookupTransform(
            "world", "velodyne", tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
        // 如果刚启动时 TF 还没建好，或者中间断了，直接丢弃这帧点云并报警
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, 
            "Could not transform velodyne to world: %s", ex.what());
        return;
    }

    // 提取平移向量 (Translation)
        current_pos = Eigen::Vector3d(
        transformStamped.transform.translation.x,
        transformStamped.transform.translation.y,
        transformStamped.transform.translation.z
    );

    // 提取旋转四元数 (Rotation) 并转为旋转矩阵
    Eigen::Quaterniond current_q(
        transformStamped.transform.rotation.w,
        transformStamped.transform.rotation.x,
        transformStamped.transform.rotation.y,
        transformStamped.transform.rotation.z
    );
    current_r_m = current_q.toRotationMatrix();
    md_.camera_pos_ = current_pos;
    md_.camera_r_m_ = current_r_m;
    md_.has_odom_ = true;  // 告诉系统现在有定位了
  }
  else
  {
    current_r_m = md_.camera_r_m_;
    current_pos = md_.camera_pos_;
  }

  pcl::PointCloud<pcl::PointXYZ> ground_cloud;
  pcl::fromROSMsg(*msg, ground_cloud);
  if (ground_cloud.empty()) return;

  double alpha = 0.18; // EMA 滤波器学习率，平滑底盘颠簸造成的感知跳动

  for (const auto &pt : ground_cloud.points)
  {
      if (!std::isfinite(pt.x + pt.y + pt.z)) continue;

      Eigen::Vector3d pt_sensor(pt.x, pt.y, pt.z);
      Eigen::Vector3d pt_w = current_r_m * pt_sensor + current_pos;
      // Eigen::Vector3d pt_w(pt.x, pt.y, pt.z);

      Eigen::Vector3i id3d = pos2GlobalIdx(pt_w);
      Eigen::Vector2i id2d(id3d(0), id3d(1));

      // 确保在局部地图范围内
      if (id2d(0) < md_.ringbuffer_lowbound3i_(0) || id2d(0) > md_.ringbuffer_upbound3i_(0) ||
          id2d(1) < md_.ringbuffer_lowbound3i_(1) || id2d(1) > md_.ringbuffer_upbound3i_(1))
          continue;

      int buf_id = globalIdx2BufIdx2D(id2d);
      double current_z = md_.elevation_buffer_[buf_id];

      if (current_z == UNKNOWN_HEIGHT) {
          md_.elevation_buffer_[buf_id] = pt_w(2);
      } else {
          // 梯度截断：如果新地面比原地面高出 15cm，认为是扫到了墙根的假阳性，拒绝更新
          if (pt_w(2) - current_z > 0.15) continue; 
          
          md_.elevation_buffer_[buf_id] = (1.0 - alpha) * current_z + alpha * pt_w(2);
      }
  }
}

// ======================= 障碍物回调：双重交叉校验 =======================
void GridMap::obstacleCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
{
  if (!md_.has_odom_) return;

  Eigen::Matrix3d current_r_m;
  Eigen::Vector3d current_pos;

  if (mp_.use_sim)
  {
    geometry_msgs::msg::TransformStamped transformStamped;
    try {
        // 查询从 "velodyne" 到 "world" 的变换，TimePointZero 表示获取最新时刻的 TF
        transformStamped = tf_buffer_->lookupTransform(
            "world", "velodyne", tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
        // 如果刚启动时 TF 还没建好，或者中间断了，直接丢弃这帧点云并报警
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, 
            "Could not transform velodyne to world: %s", ex.what());
        return;
    }

    // 提取平移向量 (Translation)
    current_pos = Eigen::Vector3d(
        transformStamped.transform.translation.x,
        transformStamped.transform.translation.y,
        transformStamped.transform.translation.z
    );

    // 提取旋转四元数 (Rotation) 并转为旋转矩阵
    Eigen::Quaterniond current_q(
        transformStamped.transform.rotation.w,
        transformStamped.transform.rotation.x,
        transformStamped.transform.rotation.y,
        transformStamped.transform.rotation.z
    );
    current_r_m = current_q.toRotationMatrix();
    md_.camera_pos_ = current_pos;
    md_.camera_r_m_ = current_r_m;
    md_.has_odom_ = true;  // 告诉系统现在有定位了
  }
  else
  {
    current_r_m = md_.camera_r_m_;
    current_pos = md_.camera_pos_;
  }

  pcl::PointCloud<pcl::PointXYZ> obs_cloud;
  pcl::fromROSMsg(*msg, obs_cloud);
  if (obs_cloud.empty()) return;

  md_.proj_points_cnt_ = 0;
  if (md_.proj_points_.size() < obs_cloud.size())
      md_.proj_points_.resize(obs_cloud.size());

  for (const auto &pt : obs_cloud.points)
  {
      if (!std::isfinite(pt.x + pt.y + pt.z)) continue;

      Eigen::Vector3d pt_sensor(pt.x, pt.y, pt.z);
      Eigen::Vector3d pt_w = current_r_m * pt_sensor + current_pos;
      // 1. 空间邻域推断：去高程图里找参考高度（最大搜索半径 0.5 米）
      double local_z = getNearestKnownElevation(pt_w(0), pt_w(1), 0.5);

      if (local_z == UNKNOWN_HEIGHT) {
          // 冷启动保守策略：周围连地都没有，不敢轻举妄动，当真障碍物处理
          md_.proj_points_[md_.proj_points_cnt_++] = Eigen::Vector3d(pt_w(0), pt_w(1), pt_w(2));
      } else {
          // 2. 相对高度双重校验
          if (pt_w(2) - local_z > 0.15) { // 假设台阶/石头高度 > 15cm
              md_.proj_points_[md_.proj_points_cnt_++] = Eigen::Vector3d(pt_w(0), pt_w(1), pt_w(2));
          } else {
              // 假阳性幽灵点！Patchwork++ 误判了平地。我们直接将其丢弃！
              // 它将无法进入下面的 Raycast 流程，也就无法增加 Log-odds 占据概率。
              continue;
          }
      }
  }

  // 走原版的 Raycast 占据概率更新流水线
  moveRingBuffer();          
  raycastFromCloud();       
  clearAndInflateLocalMap(); 
  md_.occ_need_update_ = true; 
}



void GridMap::extrinsicCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &odom)
{
  Eigen::Quaterniond cam2body_q = Eigen::Quaterniond(odom->pose.pose.orientation.w,
                                                     odom->pose.pose.orientation.x,
                                                     odom->pose.pose.orientation.y,
                                                     odom->pose.pose.orientation.z);
  Eigen::Matrix3d cam2body_r_m = cam2body_q.toRotationMatrix();
  md_.cam2body_.block<3, 3>(0, 0) = cam2body_r_m;
  md_.cam2body_(0, 3) = odom->pose.pose.position.x;
  md_.cam2body_(1, 3) = odom->pose.pose.position.y;
  md_.cam2body_(2, 3) = odom->pose.pose.position.z;
  md_.cam2body_(3, 3) = 1.0;
}

void GridMap::moveRingBuffer()
{
  if (!mp_.have_initialized_)
    initMapBoundary();

  Eigen::Vector3i center_new = pos2GlobalIdx(md_.camera_pos_);
  Eigen::Vector3i ringbuffer_lowbound3i_new = center_new - mp_.local_update_range3i_;
  Eigen::Vector3d ringbuffer_lowbound3d_new = ringbuffer_lowbound3i_new.cast<double>() * mp_.resolution_;
  Eigen::Vector3i ringbuffer_upbound3i_new = center_new + mp_.local_update_range3i_;
  Eigen::Vector3d ringbuffer_upbound3d_new = ringbuffer_upbound3i_new.cast<double>() * mp_.resolution_;
  ringbuffer_upbound3i_new -= Eigen::Vector3i(1, 1, 1);

  const Eigen::Vector3i inf_grid3i(mp_.inf_grid_, mp_.inf_grid_, mp_.inf_grid_);
  const Eigen::Vector3d inf_grid3d = inf_grid3i.array().cast<double>() * mp_.resolution_;
  Eigen::Vector3i ringbuffer_inf_lowbound3i_new = ringbuffer_lowbound3i_new - inf_grid3i;
  Eigen::Vector3d ringbuffer_inf_lowbound3d_new = ringbuffer_lowbound3d_new - inf_grid3d;
  Eigen::Vector3i ringbuffer_inf_upbound3i_new = ringbuffer_upbound3i_new + inf_grid3i;
  Eigen::Vector3d ringbuffer_inf_upbound3d_new = ringbuffer_upbound3d_new + inf_grid3d;

  if (center_new(0) < md_.center_last3i_(0))
    clearBuffer(0, ringbuffer_upbound3i_new(0));
  if (center_new(0) > md_.center_last3i_(0))
    clearBuffer(1, ringbuffer_lowbound3i_new(0));
  if (center_new(1) < md_.center_last3i_(1))
    clearBuffer(2, ringbuffer_upbound3i_new(1));
  if (center_new(1) > md_.center_last3i_(1))
    clearBuffer(3, ringbuffer_lowbound3i_new(1));
  if (center_new(2) < md_.center_last3i_(2))
    clearBuffer(4, ringbuffer_upbound3i_new(2));
  if (center_new(2) > md_.center_last3i_(2))
    clearBuffer(5, ringbuffer_lowbound3i_new(2));

  for (int i = 0; i < 3; ++i)
  {
    while (md_.ringbuffer_origin3i_(i) < md_.ringbuffer_lowbound3i_(i))
    {
      md_.ringbuffer_origin3i_(i) += md_.ringbuffer_size3i_(i);
    }
    while (md_.ringbuffer_origin3i_(i) > md_.ringbuffer_upbound3i_(i))
    {
      md_.ringbuffer_origin3i_(i) -= md_.ringbuffer_size3i_(i);
    }

    while (md_.ringbuffer_inf_origin3i_(i) < md_.ringbuffer_inf_lowbound3i_(i))
    {
      md_.ringbuffer_inf_origin3i_(i) += md_.ringbuffer_inf_size3i_(i);
    }
    while (md_.ringbuffer_inf_origin3i_(i) > md_.ringbuffer_inf_upbound3i_(i))
    {
      md_.ringbuffer_inf_origin3i_(i) -= md_.ringbuffer_inf_size3i_(i);
    }
  }

  md_.center_last3i_ = center_new;
  md_.ringbuffer_lowbound3i_ = ringbuffer_lowbound3i_new;
  md_.ringbuffer_lowbound3d_ = ringbuffer_lowbound3d_new;
  md_.ringbuffer_upbound3i_ = ringbuffer_upbound3i_new;
  md_.ringbuffer_upbound3d_ = ringbuffer_upbound3d_new;
  md_.ringbuffer_inf_lowbound3i_ = ringbuffer_inf_lowbound3i_new;
  md_.ringbuffer_inf_lowbound3d_ = ringbuffer_inf_lowbound3d_new;
  md_.ringbuffer_inf_upbound3i_ = ringbuffer_inf_upbound3i_new;
  md_.ringbuffer_inf_upbound3d_ = ringbuffer_inf_upbound3d_new;
}

void GridMap::projectDepthImage()
{
  md_.proj_points_cnt_ = 0;

  uint16_t *row_ptr;
  int cols = md_.depth_image_.cols;
  int rows = md_.depth_image_.rows;
  int skip_pix = mp_.skip_pixel_;

  double depth;

  Eigen::Matrix3d camera_r = md_.camera_r_m_;

  if (!mp_.use_depth_filter_)
  {
    for (int v = 0; v < rows; v += skip_pix)
    {
      row_ptr = md_.depth_image_.ptr<uint16_t>(v);

      for (int u = 0; u < cols; u += skip_pix)
      {

        Eigen::Vector3d proj_pt;
        depth = (*row_ptr) / mp_.k_depth_scaling_factor_;
        row_ptr = row_ptr + mp_.skip_pixel_;

        if (depth < 0.1)
          continue;

        proj_pt(0) = (u - mp_.cx_) * depth / mp_.fx_;
        proj_pt(1) = (v - mp_.cy_) * depth / mp_.fy_;
        proj_pt(2) = depth;

        proj_pt = camera_r * proj_pt + md_.camera_pos_;

        md_.proj_points_[md_.proj_points_cnt_++] = proj_pt;
      }
    }
  }
  /* use depth filter */
  else
  {

    if (!md_.has_first_depth_)
      md_.has_first_depth_ = true;
    else
    {
      Eigen::Vector3d pt_cur, pt_world, pt_reproj;

      Eigen::Matrix3d last_camera_r_inv;
      last_camera_r_inv = md_.last_camera_r_m_.inverse();
      const double inv_factor = 1.0 / mp_.k_depth_scaling_factor_;

      for (int v = mp_.depth_filter_margin_; v < rows - mp_.depth_filter_margin_; v += mp_.skip_pixel_)
      {
        row_ptr = md_.depth_image_.ptr<uint16_t>(v) + mp_.depth_filter_margin_;

        for (int u = mp_.depth_filter_margin_; u < cols - mp_.depth_filter_margin_;
             u += mp_.skip_pixel_)
        {

          depth = (*row_ptr) * inv_factor;
          row_ptr = row_ptr + mp_.skip_pixel_;

          // filter depth
          // depth += rand_noise_(eng_);
          // if (depth > 0.01) depth += rand_noise2_(eng_);

          if (depth < mp_.depth_filter_mindist_)
          {
            continue;
          }

          // project to world frame
          pt_cur(0) = (u - mp_.cx_) * depth / mp_.fx_;
          pt_cur(1) = (v - mp_.cy_) * depth / mp_.fy_;
          pt_cur(2) = depth;

          pt_world = camera_r * pt_cur + md_.camera_pos_;

          md_.proj_points_[md_.proj_points_cnt_++] = pt_world;

          // check consistency with last image, disabled...
          if (false)
          {
            pt_reproj = last_camera_r_inv * (pt_world - md_.last_camera_pos_);
            double uu = pt_reproj.x() * mp_.fx_ / pt_reproj.z() + mp_.cx_;
            double vv = pt_reproj.y() * mp_.fy_ / pt_reproj.z() + mp_.cy_;

            if (uu >= 0 && uu < cols && vv >= 0 && vv < rows)
            {
              if (fabs(md_.last_depth_image_.at<uint16_t>((int)vv, (int)uu) * inv_factor -
                       pt_reproj.z()) < mp_.depth_filter_tolerance_)
              {
                md_.proj_points_[md_.proj_points_cnt_++] = pt_world;
              }
            }
            else
            {
              md_.proj_points_[md_.proj_points_cnt_++] = pt_world;
            }
          }
        }
      }
    }
  }

  /* maintain camera pose for consistency check */

  md_.last_camera_pos_ = md_.camera_pos_;
  md_.last_camera_r_m_ = md_.camera_r_m_;
  md_.last_depth_image_ = md_.depth_image_;
}

void GridMap::raycastFromCloud()
{
  if (md_.proj_points_cnt_ == 0)
    return;
  md_.cache_voxel_cnt_ = 0;
  rclcpp::Time t1, t2, t3;
  md_.raycast_num_ += 1;
  RayCaster raycaster;
  Eigen::Vector3d ray_pt, pt_w;
  int pts_num = 0;
  t1 = node_->now();
  for (int i = 0; i < md_.proj_points_cnt_; ++i)
  {
    pt_w = md_.proj_points_[i];

    int vox_idx;
    if (!isInBuf(pt_w))
    {
      pt_w = closetPointInMap(pt_w, md_.camera_pos_);
      vox_idx = setCacheOccupancy(pt_w, 0);
      pts_num++;
    }
    else
    {
      vox_idx = setCacheOccupancy(pt_w, 1);
      pts_num++;
    }
    if (vox_idx != INVALID_IDX)
    {
      if (md_.flag_rayend_[vox_idx] == md_.raycast_num_)
        continue;
      md_.flag_rayend_[vox_idx] = md_.raycast_num_;
    }
    raycaster.setInput(pt_w / mp_.resolution_, md_.camera_pos_ / mp_.resolution_);
    while (raycaster.step(ray_pt))
    {
      Eigen::Vector3d tmp = (ray_pt + Eigen::Vector3d(0.5, 0.5, 0.5)) * mp_.resolution_;
      pts_num++;
      int idx = setCacheOccupancy(tmp, 0); 
      if (idx != INVALID_IDX)
      {
        if (md_.flag_traverse_[idx] == md_.raycast_num_)
          break;
        md_.flag_traverse_[idx] = md_.raycast_num_;
      }
    }
  }
  t2 = node_->now();
  for (int i = 0; i < md_.cache_voxel_cnt_; ++i)
  {
    int buf_id = globalIdx2BufIdx(md_.cache_voxel_[i]);
    double log_update =
        (md_.count_hit_[buf_id] > 0)
            ? mp_.prob_hit_log_
            : mp_.prob_miss_log_;

    md_.count_hit_[buf_id] = md_.count_hit_and_miss_[buf_id] = 0;

    if (log_update >= 0 && md_.occupancy_buffer_[buf_id] >= mp_.clamp_max_log_)
      continue;
    if (log_update <= 0 && md_.occupancy_buffer_[buf_id] <= mp_.clamp_min_log_)
      continue;

    md_.occupancy_buffer_[buf_id] =
        std::min(std::max(md_.occupancy_buffer_[buf_id] + log_update, mp_.clamp_min_log_),
                 mp_.clamp_max_log_);
  }
  t3 = node_->now();
    if (mp_.show_occ_time_)
  {
    RCLCPP_WARN(node_->get_logger(), "Raycast time: t2-t1=%f, t3-t2=%f, pts_num=%d", (t2 - t1).seconds(), (t3 - t2).seconds(), pts_num);
  }
}

void GridMap::raycastProcess()
{
  md_.cache_voxel_cnt_ = 0;

  rclcpp::Time t1, t2, t3;

  md_.raycast_num_ += 1;

  RayCaster raycaster;
  Eigen::Vector3d ray_pt, pt_w;

  int pts_num = 0;
  t1 = node_->now();
  for (int i = 0; i < md_.proj_points_cnt_; ++i)
  {
    int vox_idx;
    pt_w = md_.proj_points_[i];

    // set flag for projected point

    if (!isInBuf(pt_w))
    {
      pt_w = closetPointInMap(pt_w, md_.camera_pos_);
      pts_num++;
      vox_idx = setCacheOccupancy(pt_w, 0);
    }
    else
    {
      pts_num++;
      vox_idx = setCacheOccupancy(pt_w, 1);
    }

    // raycasting between camera center and point

    if (vox_idx != INVALID_IDX)
    {
      if (md_.flag_rayend_[vox_idx] == md_.raycast_num_)
      {
        continue;
      }
      else
      {
        md_.flag_rayend_[vox_idx] = md_.raycast_num_;
      }
    }

    raycaster.setInput(pt_w / mp_.resolution_, md_.camera_pos_ / mp_.resolution_);

    while (raycaster.step(ray_pt))
    {
      Eigen::Vector3d tmp = (ray_pt + Eigen::Vector3d(0.5, 0.5, 0.5)) * mp_.resolution_;

      pts_num++;
      vox_idx = setCacheOccupancy(tmp, 0);

      if (vox_idx != INVALID_IDX)
      {
        if (md_.flag_traverse_[vox_idx] == md_.raycast_num_)
        {
          break;
        }
        else
        {
          md_.flag_traverse_[vox_idx] = md_.raycast_num_;
        }
      }
    }
  }

  t2 = node_->now();

  for (int i = 0; i < md_.cache_voxel_cnt_; ++i)
  {

    int idx_ctns = globalIdx2BufIdx(md_.cache_voxel_[i]);

    double log_odds_update =
        md_.count_hit_[idx_ctns] >= md_.count_hit_and_miss_[idx_ctns] - md_.count_hit_[idx_ctns] ? mp_.prob_hit_log_ : mp_.prob_miss_log_;

    md_.count_hit_[idx_ctns] = md_.count_hit_and_miss_[idx_ctns] = 0;

    if (log_odds_update >= 0 && md_.occupancy_buffer_[idx_ctns] >= mp_.clamp_max_log_)
    {
      continue;
    }
    else if (log_odds_update <= 0 && md_.occupancy_buffer_[idx_ctns] <= mp_.clamp_min_log_)
    {
      continue;
    }

    md_.occupancy_buffer_[idx_ctns] =
        std::min(std::max(md_.occupancy_buffer_[idx_ctns] + log_odds_update, mp_.clamp_min_log_),
                 mp_.clamp_max_log_);
  }

  t3 = node_->now();

  if (mp_.show_occ_time_)
  {
    RCLCPP_WARN(node_->get_logger(), "Raycast time: t2-t1=%f, t3-t2=%f, pts_num=%d", (t2 - t1).seconds(), (t3 - t2).seconds(), pts_num);
  }
}

void GridMap::clearAndInflateLocalMap()
{
  for (int i = 0; i < md_.cache_voxel_cnt_; ++i)
  {
    Eigen::Vector3i idx = md_.cache_voxel_[i];
    int buf_id = globalIdx2BufIdx(idx);
    int inf_buf_id = globalIdx2InfBufIdx(idx);

    if (md_.occupancy_buffer_inflate_[inf_buf_id] < GRID_MAP_OBS_FLAG && md_.occupancy_buffer_[buf_id] >= mp_.min_occupancy_log_)
    {
      changeInfBuf(true, inf_buf_id, idx);
    }

    if (md_.occupancy_buffer_inflate_[inf_buf_id] >= GRID_MAP_OBS_FLAG && md_.occupancy_buffer_[buf_id] < mp_.min_occupancy_log_)
    {
      changeInfBuf(false, inf_buf_id, idx);
    }
  }
}

void GridMap::initMapBoundary()
{
  mp_.have_initialized_ = true;

  md_.center_last3i_ = pos2GlobalIdx(md_.camera_pos_);

  md_.ringbuffer_lowbound3i_ = md_.center_last3i_ - mp_.local_update_range3i_;
  md_.ringbuffer_lowbound3d_ = md_.ringbuffer_lowbound3i_.cast<double>() * mp_.resolution_;
  md_.ringbuffer_upbound3i_ = md_.center_last3i_ + mp_.local_update_range3i_;
  md_.ringbuffer_upbound3d_ = md_.ringbuffer_upbound3i_.cast<double>() * mp_.resolution_;
  md_.ringbuffer_upbound3i_ -= Eigen::Vector3i(1, 1, 1);

  const Eigen::Vector3i inf_grid3i(mp_.inf_grid_, mp_.inf_grid_, mp_.inf_grid_);
  const Eigen::Vector3d inf_grid3d = inf_grid3i.array().cast<double>() * mp_.resolution_;
  md_.ringbuffer_inf_lowbound3i_ = md_.ringbuffer_lowbound3i_ - inf_grid3i;
  md_.ringbuffer_inf_lowbound3d_ = md_.ringbuffer_lowbound3d_ - inf_grid3d;
  md_.ringbuffer_inf_upbound3i_ = md_.ringbuffer_upbound3i_ + inf_grid3i;
  md_.ringbuffer_inf_upbound3d_ = md_.ringbuffer_upbound3d_ + inf_grid3d;

  // cout << "md_.ringbuffer_lowbound3i_=" << md_.ringbuffer_lowbound3i_.transpose() << " md_.ringbuffer_lowbound3d_=" << md_.ringbuffer_lowbound3d_.transpose() << " md_.ringbuffer_upbound3i_=" << md_.ringbuffer_upbound3i_.transpose() << " md_.ringbuffer_upbound3d_=" << md_.ringbuffer_upbound3d_.transpose() << endl;

  for (int i = 0; i < 3; ++i)
  {
    while (md_.ringbuffer_origin3i_(i) < md_.ringbuffer_lowbound3i_(i))
    {
      md_.ringbuffer_origin3i_(i) += md_.ringbuffer_size3i_(i);
    }
    while (md_.ringbuffer_origin3i_(i) > md_.ringbuffer_upbound3i_(i))
    {
      md_.ringbuffer_origin3i_(i) -= md_.ringbuffer_size3i_(i);
    }

    while (md_.ringbuffer_inf_origin3i_(i) < md_.ringbuffer_inf_lowbound3i_(i))
    {
      md_.ringbuffer_inf_origin3i_(i) += md_.ringbuffer_inf_size3i_(i);
    }
    while (md_.ringbuffer_inf_origin3i_(i) > md_.ringbuffer_inf_upbound3i_(i))
    {
      md_.ringbuffer_inf_origin3i_(i) -= md_.ringbuffer_inf_size3i_(i);
    }
  }

#if GRID_MAP_NEW_PLATFORM_TEST
  testIndexingCost();
#endif
}

void GridMap::clearBuffer(char casein, int bound)
{
  for (int x = (casein == 0 ? bound : md_.ringbuffer_lowbound3i_(0)); x <= (casein == 1 ? bound : md_.ringbuffer_upbound3i_(0)); ++x)
  {
    for (int y = (casein == 2 ? bound : md_.ringbuffer_lowbound3i_(1)); y <= (casein == 3 ? bound : md_.ringbuffer_upbound3i_(1)); ++y)
    {
      // 只有在 X 轴 (casein=0,1) 或 Y 轴 (casein=2,3) 发生移动时，才清理该边缘的 2D 高程。
      // 绝不能在 Z 轴 (casein=4,5) 移动时清理，否则爬坡会导致整张图失忆！
      if (casein >= 0 && casein <= 3) 
      {
         Eigen::Vector2i id_global_2d(x, y);
         int id_buf_2d = globalIdx2BufIdx2D(id_global_2d);
         md_.elevation_buffer_[id_buf_2d] = UNKNOWN_HEIGHT;
      }

      for (int z = (casein == 4 ? bound : md_.ringbuffer_lowbound3i_(2)); z <= (casein == 5 ? bound : md_.ringbuffer_upbound3i_(2)); ++z)
      {
        Eigen::Vector3i id_global(x, y, z);
        int id_buf = globalIdx2BufIdx(id_global);
        int id_buf_inf = globalIdx2InfBufIdx(id_global);
        Eigen::Vector3i id_global_inf_clr((casein == 0 ? x + mp_.inf_grid_ : (casein == 1 ? x - mp_.inf_grid_ : x)),
                                          (casein == 2 ? y + mp_.inf_grid_ : (casein == 3 ? y - mp_.inf_grid_ : y)),
                                          (casein == 4 ? z + mp_.inf_grid_ : (casein == 5 ? z - mp_.inf_grid_ : z)));
        // int id_buf_inf_clr = globalIdx2InfBufIdx(id_global_inf_clr);

        // md_.occupancy_buffer_inflate_[id_buf_inf_clr] = 0;
        md_.count_hit_[id_buf] = 0;
        md_.count_hit_and_miss_[id_buf] = 0;
        md_.flag_traverse_[id_buf] = md_.raycast_num_;
        md_.flag_rayend_[id_buf] = md_.raycast_num_;
        md_.occupancy_buffer_[id_buf] = mp_.clamp_min_log_;

        if (md_.occupancy_buffer_inflate_[id_buf_inf] > GRID_MAP_OBS_FLAG)
        {
          changeInfBuf(false, id_buf_inf, id_global);
        }
      }
    }
  }

#if GRID_MAP_NEW_PLATFORM_TEST
  for (int x = (casein == 0 ? bound : md_.ringbuffer_lowbound3i_(0)); x <= (casein == 1 ? bound : md_.ringbuffer_upbound3i_(0)); ++x)
    for (int y = (casein == 2 ? bound : md_.ringbuffer_lowbound3i_(1)); y <= (casein == 3 ? bound : md_.ringbuffer_upbound3i_(1)); ++y)
      for (int z = (casein == 4 ? bound : md_.ringbuffer_lowbound3i_(2)); z <= (casein == 5 ? bound : md_.ringbuffer_upbound3i_(2)); ++z)
      {
        Eigen::Vector3i id_global_inf_clr((casein == 0 ? x + mp_.inf_grid_ : (casein == 1 ? x - mp_.inf_grid_ : x)),
                                          (casein == 2 ? y + mp_.inf_grid_ : (casein == 3 ? y - mp_.inf_grid_ : y)),
                                          (casein == 4 ? z + mp_.inf_grid_ : (casein == 5 ? z - mp_.inf_grid_ : z)));
        int id_buf_inf_clr = globalIdx2InfBufIdx(id_global_inf_clr);
        if (md_.occupancy_buffer_inflate_[id_buf_inf_clr] != 0)
        {
          RCLCPP_ERROR(node_->get_logger(), "Here should be 0!!! md_.occupancy_buffer_inflate_[id_buf_inf_clr]=%d", md_.occupancy_buffer_inflate_[id_buf_inf_clr]);
        }
      }
#endif
}

Eigen::Vector3d GridMap::closetPointInMap(const Eigen::Vector3d &pt, const Eigen::Vector3d &camera_pt)
{
  Eigen::Vector3d diff = pt - camera_pt;
  Eigen::Vector3d max_tc = md_.ringbuffer_upbound3d_ - camera_pt;
  Eigen::Vector3d min_tc = md_.ringbuffer_lowbound3d_ - camera_pt;

  double min_t = 1000000;

  for (int i = 0; i < 3; ++i)
  {
    if (fabs(diff[i]) > 0)
    {

      double t1 = max_tc[i] / diff[i];
      if (t1 > 0 && t1 < min_t)
        min_t = t1;

      double t2 = min_tc[i] / diff[i];
      if (t2 > 0 && t2 < min_t)
        min_t = t2;
    }
  }

  return camera_pt + (min_t - 1e-3) * diff;
}

bool GridMap::checkDepthOdomNeedupdate()
{
  if (md_.last_occ_update_time_.seconds() < 1.0)
  {
    md_.last_occ_update_time_ = node_->now();
  }
  if (!md_.occ_need_update_)
  {
    if (md_.flag_have_ever_received_depth_ && (node_->now() - md_.last_occ_update_time_).seconds() > mp_.odom_depth_timeout_)
    {
      RCLCPP_ERROR(node_->get_logger(), "odom or depth lost! node_->now()=%f, md_.last_occ_update_time_=%f, mp_.odom_depth_timeout_=%f",
                node_->now().seconds(), md_.last_occ_update_time_.seconds(), mp_.odom_depth_timeout_);
      md_.flag_depth_odom_timeout_ = true;
    }
    return false;
  }
  md_.last_occ_update_time_ = node_->now();

  return true;
}

void GridMap::publishMap()
{

  if (!map_pub_ || map_pub_->get_subscription_count() <= 0)
    return;

  Eigen::Vector3d heading = (md_.camera_r_m_ * md_.cam2body_.block<3, 3>(0, 0).transpose()).block<3, 1>(0, 0);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  double lbz = mp_.enable_virtual_wall_ ? max(md_.ringbuffer_lowbound3d_(2), mp_.virtual_ground_) : md_.ringbuffer_lowbound3d_(2);
  double ubz = mp_.enable_virtual_wall_ ? min(md_.ringbuffer_upbound3d_(2), mp_.virtual_ceil_) : md_.ringbuffer_upbound3d_(2);
  if (md_.ringbuffer_upbound3d_(0) - md_.ringbuffer_lowbound3d_(0) > mp_.resolution_ && (md_.ringbuffer_upbound3d_(1) - md_.ringbuffer_lowbound3d_(1)) > mp_.resolution_ && (ubz - lbz) > mp_.resolution_)
    for (double xd = md_.ringbuffer_lowbound3d_(0) + mp_.resolution_ / 2; xd <= md_.ringbuffer_upbound3d_(0); xd += mp_.resolution_)
      for (double yd = md_.ringbuffer_lowbound3d_(1) + mp_.resolution_ / 2; yd <= md_.ringbuffer_upbound3d_(1); yd += mp_.resolution_)
        for (double zd = lbz + mp_.resolution_ / 2; zd <= ubz; zd += mp_.resolution_)
        {
          Eigen::Vector3d relative_dir = (Eigen::Vector3d(xd, yd, zd) - md_.camera_pos_);
          const bool pass_heading = !mp_.publish_in_front_only_ || heading.dot(relative_dir.normalized()) > mp_.publish_min_dot_;
          if (pass_heading)
          {
            if (md_.occupancy_buffer_[globalIdx2BufIdx(pos2GlobalIdx(Eigen::Vector3d(xd, yd, zd)))] >= mp_.min_occupancy_log_)
              cloud.push_back(pcl::PointXYZ(xd, yd, zd));
          }
        }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;
  sensor_msgs::msg::PointCloud2 cloud_msg;

  pcl::toROSMsg(cloud, cloud_msg);
  map_pub_->publish(cloud_msg);
}

void GridMap::publishMapInflate()
{

  if (!map_inf_pub_ || map_inf_pub_->get_subscription_count() <= 0)
    return;

  Eigen::Vector3d heading = (md_.camera_r_m_ * md_.cam2body_.block<3, 3>(0, 0).transpose()).block<3, 1>(0, 0);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  double lbz = mp_.enable_virtual_wall_ ? max(md_.ringbuffer_inf_lowbound3d_(2), mp_.virtual_ground_) : md_.ringbuffer_inf_lowbound3d_(2);
  double ubz = mp_.enable_virtual_wall_ ? min(md_.ringbuffer_inf_upbound3d_(2), mp_.virtual_ceil_) : md_.ringbuffer_inf_upbound3d_(2);
  if (md_.ringbuffer_inf_upbound3d_(0) - md_.ringbuffer_inf_lowbound3d_(0) > mp_.resolution_ &&
      (md_.ringbuffer_inf_upbound3d_(1) - md_.ringbuffer_inf_lowbound3d_(1)) > mp_.resolution_ && (ubz - lbz) > mp_.resolution_)
    for (double xd = md_.ringbuffer_inf_lowbound3d_(0) + mp_.resolution_ / 2; xd < md_.ringbuffer_inf_upbound3d_(0); xd += mp_.resolution_)
      for (double yd = md_.ringbuffer_inf_lowbound3d_(1) + mp_.resolution_ / 2; yd < md_.ringbuffer_inf_upbound3d_(1); yd += mp_.resolution_)
        for (double zd = lbz + mp_.resolution_ / 2; zd < ubz; zd += mp_.resolution_)
        {
          Eigen::Vector3d relative_dir = (Eigen::Vector3d(xd, yd, zd) - md_.camera_pos_);
          const bool pass_heading = !mp_.publish_in_front_only_ || heading.dot(relative_dir.normalized()) > mp_.publish_min_dot_;
          if (pass_heading)
          {
            if (md_.occupancy_buffer_inflate_[globalIdx2InfBufIdx(pos2GlobalIdx(Eigen::Vector3d(xd, yd, zd)))])
              cloud.push_back(pcl::PointXYZ(xd, yd, zd));
          }
        }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;
  sensor_msgs::msg::PointCloud2 cloud_msg;

  pcl::toROSMsg(cloud, cloud_msg);
  map_inf_pub_->publish(cloud_msg);
}

void GridMap::testIndexingCost()
{
  if (!mp_.have_initialized_)
    return;

  rclcpp::Time t0 = node_->now();
  double a = 0;
  int b = 0;
  for (int i = 0; i < 10; ++i)
    for (int x = md_.ringbuffer_lowbound3i_(0); x <= md_.ringbuffer_upbound3i_(0); ++x)
      for (int y = md_.ringbuffer_lowbound3i_(1); y <= md_.ringbuffer_upbound3i_(1); ++y)
        for (int z = md_.ringbuffer_lowbound3i_(2); z <= md_.ringbuffer_upbound3i_(2); ++z)
        {
          b += x + y + z;
        }
  rclcpp::Time t1 = node_->now();

  for (int i = 0; i < 10; ++i)
    for (int x = md_.ringbuffer_lowbound3i_(0); x <= md_.ringbuffer_upbound3i_(0); ++x)
      for (int y = md_.ringbuffer_lowbound3i_(1); y <= md_.ringbuffer_upbound3i_(1); ++y)
        for (int z = md_.ringbuffer_lowbound3i_(2); z <= md_.ringbuffer_upbound3i_(2); ++z)
        {
          int id_buf_inf_clr = globalIdx2InfBufIdx(Eigen::Vector3i(x, y, z)); // 8396us = 7970
          b += id_buf_inf_clr;
          b += x + y + z;
        }
  rclcpp::Time t2 = node_->now();

  for (int i = 0; i < 10; ++i)
    for (int x = md_.ringbuffer_lowbound3i_(0); x <= md_.ringbuffer_upbound3i_(0); ++x)
      for (int y = md_.ringbuffer_lowbound3i_(1); y <= md_.ringbuffer_upbound3i_(1); ++y)
        for (int z = md_.ringbuffer_lowbound3i_(2); z <= md_.ringbuffer_upbound3i_(2); ++z)
        {
          Eigen::Vector3d pos = globalIdx2Pos(Eigen::Vector3i(x, y, z)); // 6553us = 6127
          a += pos.sum();
          b += x + y + z;
        }
  rclcpp::Time t3 = node_->now();

  for (int i = 0; i < 10; ++i)
    for (double xd = md_.ringbuffer_lowbound3d_(0); xd <= md_.ringbuffer_upbound3d_(0); xd += mp_.resolution_)
      for (double yd = md_.ringbuffer_lowbound3d_(1); yd <= md_.ringbuffer_upbound3d_(1); yd += mp_.resolution_)
        for (double zd = md_.ringbuffer_lowbound3d_(2); zd <= md_.ringbuffer_upbound3d_(2); zd += mp_.resolution_)
        {
          a += xd + yd + zd;
        }
  rclcpp::Time t4 = node_->now();

  for (int i = 0; i < 10; ++i)
    for (double xd = md_.ringbuffer_lowbound3d_(0); xd <= md_.ringbuffer_upbound3d_(0); xd += mp_.resolution_)
      for (double yd = md_.ringbuffer_lowbound3d_(1); yd <= md_.ringbuffer_upbound3d_(1); yd += mp_.resolution_)
        for (double zd = md_.ringbuffer_lowbound3d_(2); zd <= md_.ringbuffer_upbound3d_(2); zd += mp_.resolution_)
        {
          Eigen::Vector3i idx = pos2GlobalIdx(Eigen::Vector3d(xd, yd, zd)); // 7088us = 478us
          a += xd + yd + zd;
          b += idx.sum();
        }
  rclcpp::Time t5 = node_->now();

  for (int i = 0; i < 10; ++i)
    for (double xd = md_.ringbuffer_lowbound3d_(0); xd <= md_.ringbuffer_upbound3d_(0); xd += mp_.resolution_)
      for (double yd = md_.ringbuffer_lowbound3d_(1); yd <= md_.ringbuffer_upbound3d_(1); yd += mp_.resolution_)
        for (double zd = md_.ringbuffer_lowbound3d_(2); zd <= md_.ringbuffer_upbound3d_(2); zd += mp_.resolution_)
        {
          int id_buf_inf_clr = globalIdx2InfBufIdx(pos2GlobalIdx(Eigen::Vector3d(xd, yd, zd)));
          a += xd + yd + zd;
          b += id_buf_inf_clr;
        }
  rclcpp::Time t6 = node_->now();

  for (int i = 0; i < 10; ++i)
    for (size_t i = 0; i < md_.occupancy_buffer_.size(); ++i)
    {
      b += i;
    }
  rclcpp::Time t7 = node_->now();

  for (int i = 0; i < 10; ++i)
    for (size_t i = 0; i < md_.occupancy_buffer_.size(); ++i)
    {
      Eigen::Vector3i idx = BufIdx2GlobalIdx(i); // 36939
      b += i;
      b += idx.sum();
    }
  rclcpp::Time t8 = node_->now();

  int n = md_.occupancy_buffer_.size() * 10;

  cout << "a=" << a << " b=" << b << endl;
  printf("iter=%d, t1-t0=%f, t2-t1=%f, t3-t2=%f, t4-t3=%f, t5-t4=%f, t6-t5=%f, t7-t6=%f, t8-t7=%f\n", n, (t1 - t0).seconds(), (t2 - t1).seconds(), (t3 - t2).seconds(), (t4 - t3).seconds(), (t5 - t4).seconds(), (t6 - t5).seconds(), (t7 - t6).seconds(), (t8 - t7).seconds());
  printf("globalIdx2InfBufIdx():%fns(1.88), globalIdx2Pos():%fns(0.70), pos2GlobalIdx():%fns(1.11), globalIdx2InfBufIdx(pos2GlobalIdx()):%fns(3.56), BufIdx2GlobalIdx():%fns(10.05)\n",
         ((t2 - t1) - (t1 - t0)).seconds() * 1e9 / n, ((t3 - t2) - (t1 - t0)).seconds() * 1e9 / n, ((t5 - t4) - (t4 - t3)).seconds() * 1e9 / n, ((t6 - t5) - (t4 - t3)).seconds() * 1e9 / n, ((t8 - t7) - (t7 - t6)).seconds() * 1e9 / n);
}