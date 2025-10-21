#include "scanmatcher/scanmatcher_component.h"
#include <chrono>

using namespace std::chrono_literals;

namespace graphslam
{
ScanMatcherComponent::ScanMatcherComponent(const rclcpp::NodeOptions & options)
: Node("scan_matcher", options),
  clock_(RCL_ROS_TIME),
  tfbuffer_(std::make_shared<rclcpp::Clock>(clock_)),
  listener_(tfbuffer_),
  broadcaster_(this)
{
  double ndt_resolution;
  int ndt_num_threads;
  double gicp_corr_dist_threshold;

  declare_parameter("global_frame_id", "map");
  get_parameter("global_frame_id", global_frame_id_);
  declare_parameter("robot_frame_id", "base_link");
  get_parameter("robot_frame_id", robot_frame_id_);
  declare_parameter("odom_frame_id", "odom");
  get_parameter("odom_frame_id", odom_frame_id_);
  declare_parameter("registration_method", "NDT");
  get_parameter("registration_method", registration_method_);
  declare_parameter("ndt_resolution", 5.0);
  get_parameter("ndt_resolution", ndt_resolution);
  declare_parameter("ndt_num_threads", 0);
  get_parameter("ndt_num_threads", ndt_num_threads);
  declare_parameter("gicp_corr_dist_threshold", 5.0);
  get_parameter("gicp_corr_dist_threshold", gicp_corr_dist_threshold);
  declare_parameter("trans_for_mapupdate", 1.5);
  get_parameter("trans_for_mapupdate", trans_for_mapupdate_);
  declare_parameter("vg_size_for_input", 0.2);
  get_parameter("vg_size_for_input", vg_size_for_input_);
  declare_parameter("vg_size_for_map", 0.1);
  get_parameter("vg_size_for_map", vg_size_for_map_);
  declare_parameter("use_min_max_filter", false);
  get_parameter("use_min_max_filter", use_min_max_filter_);
  declare_parameter("scan_min_range", 0.1);
  get_parameter("scan_min_range", scan_min_range_);
  declare_parameter("scan_max_range", 100.0);
  get_parameter("scan_max_range", scan_max_range_);
  declare_parameter("scan_period", 0.1);
  get_parameter("scan_period", scan_period_);
  declare_parameter("map_publish_period", 15.0);
  get_parameter("map_publish_period", map_publish_period_);  
  declare_parameter("num_targeted_cloud", 10);
  get_parameter("num_targeted_cloud", num_targeted_cloud_);
  if (num_targeted_cloud_ < 1) {
    std::cout << "num_tareged_cloud should be positive" << std::endl;
    num_targeted_cloud_ = 1;
  }

  declare_parameter("initial_pose_x", 0.0);
  get_parameter("initial_pose_x", initial_pose_x_);
  declare_parameter("initial_pose_y", 0.0);
  get_parameter("initial_pose_y", initial_pose_y_);
  declare_parameter("initial_pose_z", 0.0);
  get_parameter("initial_pose_z", initial_pose_z_);
  declare_parameter("initial_pose_qx", 0.0);
  get_parameter("initial_pose_qx", initial_pose_qx_);
  declare_parameter("initial_pose_qy", 0.0);
  get_parameter("initial_pose_qy", initial_pose_qy_);
  declare_parameter("initial_pose_qz", 0.0);
  get_parameter("initial_pose_qz", initial_pose_qz_);
  declare_parameter("initial_pose_qw", 1.0);
  get_parameter("initial_pose_qw", initial_pose_qw_);

  declare_parameter("set_initial_pose", false);
  get_parameter("set_initial_pose", set_initial_pose_);
  declare_parameter("publish_tf", true);
  get_parameter("publish_tf", publish_tf_);
  declare_parameter("use_odom", false);
  get_parameter("use_odom", use_odom_);
  declare_parameter("use_imu", false);
  get_parameter("use_imu", use_imu_);
  declare_parameter("debug_flag", false);
  get_parameter("debug_flag", debug_flag_);
  // topic parameters
  declare_parameter("input_cloud_topic", input_cloud_topic_);
  get_parameter("input_cloud_topic", input_cloud_topic_);
  declare_parameter("imu_topic", imu_topic_);
  get_parameter("imu_topic", imu_topic_);
  declare_parameter("initial_pose_topic", initial_pose_topic_);
  get_parameter("initial_pose_topic", initial_pose_topic_);
  declare_parameter("pose_topic", pose_topic_);
  get_parameter("pose_topic", pose_topic_);
  declare_parameter("pose_with_cov_topic", pose_with_cov_topic_);
  get_parameter("pose_with_cov_topic", pose_with_cov_topic_);
  declare_parameter("map_topic", map_topic_);
  get_parameter("map_topic", map_topic_);
  declare_parameter("map_array_topic", map_array_topic_);
  get_parameter("map_array_topic", map_array_topic_);
  declare_parameter("path_topic", path_topic_);
  get_parameter("path_topic", path_topic_);
  // covariance publishing control
  declare_parameter("publish_pose_with_covariance", publish_pose_with_covariance_);
  get_parameter("publish_pose_with_covariance", publish_pose_with_covariance_);
  declare_parameter("covariance_mode", covariance_mode_);
  get_parameter("covariance_mode", covariance_mode_);
  declare_parameter("cov_scale_trans", cov_scale_trans_);
  get_parameter("cov_scale_trans", cov_scale_trans_);
  declare_parameter("cov_scale_rot", cov_scale_rot_);
  get_parameter("cov_scale_rot", cov_scale_rot_);
  declare_parameter("cov_min_trans", cov_min_trans_);
  get_parameter("cov_min_trans", cov_min_trans_);
  declare_parameter("cov_min_rot", cov_min_rot_);
  get_parameter("cov_min_rot", cov_min_rot_);
  declare_parameter("cov_threshold", cov_threshold_);
  get_parameter("cov_threshold", cov_threshold_);
  declare_parameter("cov_low_value_trans", cov_low_value_trans_);
  get_parameter("cov_low_value_trans", cov_low_value_trans_);
  declare_parameter("cov_low_value_rot", cov_low_value_rot_);
  get_parameter("cov_low_value_rot", cov_low_value_rot_);
  declare_parameter("cov_const_trans", cov_const_trans_);
  get_parameter("cov_const_trans", cov_const_trans_);
  declare_parameter("cov_const_rot", cov_const_rot_);
  get_parameter("cov_const_rot", cov_const_rot_);
  // 2D mode and validation parameters
  declare_parameter("enable_2d_mode", enable_2d_mode_);
  get_parameter("enable_2d_mode", enable_2d_mode_);
  declare_parameter("enable_fitness_score_validation", enable_fitness_score_validation_);
  get_parameter("enable_fitness_score_validation", enable_fitness_score_validation_);
  declare_parameter("fitness_score_threshold", fitness_score_threshold_);
  get_parameter("fitness_score_threshold", fitness_score_threshold_);
  declare_parameter("enable_convergence_check", enable_convergence_check_);
  get_parameter("enable_convergence_check", enable_convergence_check_);
  // Stationary detection parameters
  declare_parameter("enable_stationary_check", enable_stationary_check_);
  get_parameter("enable_stationary_check", enable_stationary_check_);
  declare_parameter("stationary_trans_threshold", stationary_trans_threshold_);
  get_parameter("stationary_trans_threshold", stationary_trans_threshold_);
  declare_parameter("stationary_rot_threshold", stationary_rot_threshold_);
  get_parameter("stationary_rot_threshold", stationary_rot_threshold_);

  // Prior map support parameters
  // These can be set via separate YAML file or command line (not in main lidarslam.yaml)
  declare_parameter("max_submaps_to_keep", 50);
  declare_parameter("use_prior_map", false);
  declare_parameter("initial_map_pcd_path", std::string("/path/to/map.pcd"));
  declare_parameter("modified_map_array_topic", std::string("modified_map_array"));
  
  get_parameter("max_submaps_to_keep", max_submaps_to_keep_);
  get_parameter("use_prior_map", use_prior_map_);
  get_parameter("initial_map_pcd_path", initial_map_pcd_path_);
  get_parameter("modified_map_array_topic", modified_map_array_topic_);

  std::cout << "registration_method:" << registration_method_ << std::endl;
  std::cout << "ndt_resolution[m]:" << ndt_resolution << std::endl;
  std::cout << "ndt_num_threads:" << ndt_num_threads << std::endl;
  std::cout << "gicp_corr_dist_threshold[m]:" << gicp_corr_dist_threshold << std::endl;
  std::cout << "trans_for_mapupdate[m]:" << trans_for_mapupdate_ << std::endl;
  std::cout << "vg_size_for_input[m]:" << vg_size_for_input_ << std::endl;
  std::cout << "vg_size_for_map[m]:" << vg_size_for_map_ << std::endl;
  std::cout << "use_min_max_filter:" << std::boolalpha << use_min_max_filter_ << std::endl;
  std::cout << "scan_min_range[m]:" << scan_min_range_ << std::endl;
  std::cout << "scan_max_range[m]:" << scan_max_range_ << std::endl;
  std::cout << "set_initial_pose:" << std::boolalpha << set_initial_pose_ << std::endl;
  std::cout << "publish_tf:" << std::boolalpha << publish_tf_ << std::endl;
  std::cout << "use_odom:" << std::boolalpha << use_odom_ << std::endl;
  std::cout << "use_imu:" << std::boolalpha << use_imu_ << std::endl;
  std::cout << "scan_period[sec]:" << scan_period_ << std::endl;
  std::cout << "debug_flag:" << std::boolalpha << debug_flag_ << std::endl;
  std::cout << "map_publish_period[sec]:" << map_publish_period_ << std::endl;
  std::cout << "num_targeted_cloud:" << num_targeted_cloud_ << std::endl;
  std::cout << "input_cloud_topic:" << input_cloud_topic_ << std::endl;
  std::cout << "imu_topic:" << imu_topic_ << std::endl;
  std::cout << "initial_pose_topic:" << initial_pose_topic_ << std::endl;
  std::cout << "pose_topic:" << pose_topic_ << std::endl;
  std::cout << "pose_with_cov_topic:" << pose_with_cov_topic_ << std::endl;
  std::cout << "map_topic:" << map_topic_ << std::endl;
  std::cout << "map_array_topic:" << map_array_topic_ << std::endl;
  std::cout << "path_topic:" << path_topic_ << std::endl;
  std::cout << "publish_pose_with_covariance:" << std::boolalpha << publish_pose_with_covariance_ << std::endl;
  std::cout << "covariance_mode:" << covariance_mode_ << std::endl;
  std::cout << "enable_2d_mode:" << std::boolalpha << enable_2d_mode_ << std::endl;
  std::cout << "enable_fitness_score_validation:" << std::boolalpha << enable_fitness_score_validation_ << std::endl;
  std::cout << "fitness_score_threshold:" << fitness_score_threshold_ << std::endl;
  std::cout << "enable_convergence_check:" << std::boolalpha << enable_convergence_check_ << std::endl;
  std::cout << "enable_stationary_check:" << std::boolalpha << enable_stationary_check_ << std::endl;
  std::cout << "stationary_trans_threshold[m]:" << stationary_trans_threshold_ << std::endl;
  std::cout << "stationary_rot_threshold[rad]:" << stationary_rot_threshold_ << std::endl;
  std::cout << "==================" << std::endl;
  std::cout << "Prior Map Settings" << std::endl;
  std::cout << "use_prior_map:" << std::boolalpha << use_prior_map_ << std::endl;
  std::cout << "initial_map_pcd_path:" << initial_map_pcd_path_ << std::endl;
  std::cout << "max_submaps_to_keep:" << max_submaps_to_keep_ << std::endl;
  std::cout << "------------------" << std::endl;

  if (registration_method_ == "NDT") {

    pclomp::NormalDistributionsTransform<pcl::PointXYZI, pcl::PointXYZI>::Ptr
      ndt(new pclomp::NormalDistributionsTransform<pcl::PointXYZI, pcl::PointXYZI>());
    ndt->setResolution(ndt_resolution);
    ndt->setTransformationEpsilon(0.01);
    // ndt_omp
    ndt->setNeighborhoodSearchMethod(pclomp::DIRECT7);
    if (ndt_num_threads > 0) {ndt->setNumThreads(ndt_num_threads);}

    registration_ = ndt;

  } else {
	  boost::shared_ptr<pclomp::GeneralizedIterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI>>
      gicp(new pclomp::GeneralizedIterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI>());
    gicp->setMaxCorrespondenceDistance(gicp_corr_dist_threshold);
    gicp->setTransformationEpsilon(1e-8);
    registration_ = gicp;
  }

  map_array_msg_.header.frame_id = global_frame_id_;
  map_array_msg_.cloud_coordinate = map_array_msg_.LOCAL;

  path_.header.frame_id = global_frame_id_;

  lidar_undistortion_.setScanPeriod(scan_period_);

  initializePubSub();

  if (set_initial_pose_) {
    auto msg = std::make_shared<geometry_msgs::msg::PoseStamped>();
    msg->header.stamp = now();
    msg->header.frame_id = global_frame_id_;
    msg->pose.position.x = initial_pose_x_;
    msg->pose.position.y = initial_pose_y_;
    msg->pose.position.z = initial_pose_z_;
    msg->pose.orientation.x = initial_pose_qx_;
    msg->pose.orientation.y = initial_pose_qy_;
    msg->pose.orientation.z = initial_pose_qz_;
    msg->pose.orientation.w = initial_pose_qw_;
    current_pose_stamped_ = *msg;
    pose_pub_->publish(current_pose_stamped_);
    initial_pose_received_ = true;

    path_.poses.push_back(*msg);
  }

  RCLCPP_INFO(get_logger(), "initialization end");
}

void ScanMatcherComponent::initializePubSub()
{
  RCLCPP_INFO(get_logger(), "initialize Publishers and Subscribers");
  // sub
  auto initial_pose_callback =
    [this](const typename geometry_msgs::msg::PoseStamped::SharedPtr msg) -> void
    {
      if (msg->header.frame_id != global_frame_id_) {
        RCLCPP_WARN(get_logger(), "This initial_pose is not in the global frame");
        return;
      }
      RCLCPP_INFO(get_logger(), "initial_pose is received");

      current_pose_stamped_ = *msg;
      previous_position_.x() = current_pose_stamped_.pose.position.x;
      previous_position_.y() = current_pose_stamped_.pose.position.y;
      previous_position_.z() = current_pose_stamped_.pose.position.z;
      initial_pose_received_ = true;

      pose_pub_->publish(current_pose_stamped_);
    };

  auto cloud_callback =
    [this](const typename sensor_msgs::msg::PointCloud2::SharedPtr msg) -> void
    {
      if (initial_pose_received_) {
        sensor_msgs::msg::PointCloud2 transformed_msg;
        try {
          tf2::TimePoint time_point = tf2::TimePoint(
            std::chrono::seconds(msg->header.stamp.sec) +
            std::chrono::nanoseconds(msg->header.stamp.nanosec));
          const geometry_msgs::msg::TransformStamped transform = tfbuffer_.lookupTransform(
            robot_frame_id_, msg->header.frame_id, time_point);
          tf2::doTransform(*msg, transformed_msg, transform); // TODO:slow now(https://github.com/ros/geometry2/pull/432)
        } catch (tf2::TransformException & e) {
          RCLCPP_ERROR(this->get_logger(), "%s", e.what());
          return;
        }

        pcl::PointCloud<pcl::PointXYZI>::Ptr tmp_ptr(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::fromROSMsg(transformed_msg, *tmp_ptr);

        if (use_imu_) {
          double scan_time = msg->header.stamp.sec +
            msg->header.stamp.nanosec * 1e-9;
          lidar_undistortion_.adjustDistortion(tmp_ptr, scan_time);
        }

        if (use_min_max_filter_) {
          double r;
          pcl::PointCloud<pcl::PointXYZI>::Ptr tmp_ptr2(new pcl::PointCloud<pcl::PointXYZI>());
          for (const auto & p : tmp_ptr->points) {
            r = sqrt(pow(p.x, 2.0) + pow(p.y, 2.0));
            if (scan_min_range_ < r && r < scan_max_range_) {tmp_ptr2->points.push_back(p);}
          }
          tmp_ptr = tmp_ptr2;
        }


        if (!initial_cloud_received_) {
          RCLCPP_INFO(get_logger(), "create a first map");
          pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_ptr(new pcl::PointCloud<pcl::PointXYZI>());
          pcl::VoxelGrid<pcl::PointXYZI> voxel_grid;
          voxel_grid.setLeafSize(vg_size_for_map_, vg_size_for_map_, vg_size_for_map_);
          voxel_grid.setInputCloud(tmp_ptr);
          voxel_grid.filter(*cloud_ptr);

          initial_cloud_received_ = true;

          Eigen::Matrix4f sim_trans = getTransformation(current_pose_stamped_.pose);
          pcl::PointCloud<pcl::PointXYZI>::Ptr transformed_cloud_ptr(
            new pcl::PointCloud<pcl::PointXYZI>());
          pcl::transformPointCloud(*cloud_ptr, *transformed_cloud_ptr, sim_trans);
          registration_->setInputTarget(transformed_cloud_ptr);

          // map
          sensor_msgs::msg::PointCloud2::SharedPtr map_msg_ptr(new sensor_msgs::msg::PointCloud2);
          pcl::toROSMsg(*transformed_cloud_ptr, *map_msg_ptr);

          // map array
          sensor_msgs::msg::PointCloud2::SharedPtr cloud_msg_ptr(
            new sensor_msgs::msg::PointCloud2);
          pcl::toROSMsg(*cloud_ptr, *cloud_msg_ptr);
          lidarslam_msgs::msg::SubMap submap;
          submap.header = msg->header;
          submap.distance = 0;
          submap.pose = current_pose_stamped_.pose;
          submap.cloud = *cloud_msg_ptr;
          map_array_msg_.header = msg->header;
          map_array_msg_.submaps.push_back(submap);

          map_pub_->publish(submap.cloud);

          last_map_time_ = clock_.now();

        }

        if (initial_cloud_received_) {receiveCloud(tmp_ptr, msg->header.stamp);}
      }

    };

  auto imu_callback =
    [this](const typename sensor_msgs::msg::Imu::SharedPtr msg) -> void
    {
      if (initial_pose_received_) {receiveImu(*msg);}
    };

  initial_pose_sub_ =
    create_subscription<geometry_msgs::msg::PoseStamped>(
    initial_pose_topic_, rclcpp::QoS(10), initial_pose_callback);

  imu_sub_ =
    create_subscription<sensor_msgs::msg::Imu>(
    imu_topic_, rclcpp::SensorDataQoS(), imu_callback);

  input_cloud_sub_ =
    create_subscription<sensor_msgs::msg::PointCloud2>(
    input_cloud_topic_, rclcpp::SensorDataQoS(), cloud_callback);

  // pub
  pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
    pose_topic_,
    rclcpp::QoS(10));
  if (publish_pose_with_covariance_) {
    pose_with_cov_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      pose_with_cov_topic_, rclcpp::QoS(10));
  }
  map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(map_topic_, rclcpp::QoS(10));
  map_array_pub_ =
    create_publisher<lidarslam_msgs::msg::MapArray>(
    map_array_topic_, rclcpp::QoS(
      rclcpp::KeepLast(
        1)).reliable());
  path_pub_ = create_publisher<nav_msgs::msg::Path>(path_topic_, rclcpp::QoS(10));

  // Subscribe to modified map array from graph_based_slam
  if (use_prior_map_) {
    modified_map_array_sub_ = create_subscription<lidarslam_msgs::msg::MapArray>(
      modified_map_array_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
      std::bind(&ScanMatcherComponent::modifiedMapArrayCallback, this, std::placeholders::_1));
    
    // Load initial map if provided
    if (!initial_map_pcd_path_.empty()) {
      loadInitialMapFromPCD(initial_map_pcd_path_);
    }
  }
}

void ScanMatcherComponent::receiveCloud(
  const pcl::PointCloud<pcl::PointXYZI>::ConstPtr & cloud_ptr,
  const rclcpp::Time stamp)
{
  if (mapping_flag_ && mapping_future_.valid()) {
    auto status = mapping_future_.wait_for(0s);
    if (status == std::future_status::ready) {
      if (is_map_updated_ == true) {
        pcl::PointCloud<pcl::PointXYZI>::Ptr targeted_cloud_ptr(new pcl::PointCloud<pcl::PointXYZI>(
            targeted_cloud_));
        if (registration_method_ == "NDT") {
          registration_->setInputTarget(targeted_cloud_ptr);
        } else {
          pcl::PointCloud<pcl::PointXYZI>::Ptr filtered_targeted_cloud_ptr(
            new pcl::PointCloud<pcl::PointXYZI>());
          pcl::VoxelGrid<pcl::PointXYZI> voxel_grid;
          voxel_grid.setLeafSize(vg_size_for_input_, vg_size_for_input_, vg_size_for_input_);
          voxel_grid.setInputCloud(targeted_cloud_ptr);
          voxel_grid.filter(*filtered_targeted_cloud_ptr);
          registration_->setInputTarget(filtered_targeted_cloud_ptr);
        }
        is_map_updated_ = false;
      }
      mapping_flag_ = false;
      mapping_thread_.detach();
    }
  }

  pcl::PointCloud<pcl::PointXYZI>::Ptr filtered_cloud_ptr(new pcl::PointCloud<pcl::PointXYZI>());
  pcl::VoxelGrid<pcl::PointXYZI> voxel_grid;
  voxel_grid.setLeafSize(vg_size_for_input_, vg_size_for_input_, vg_size_for_input_);
  voxel_grid.setInputCloud(cloud_ptr);
  voxel_grid.filter(*filtered_cloud_ptr);
  registration_->setInputSource(filtered_cloud_ptr);

  Eigen::Matrix4f sim_trans = getTransformation(current_pose_stamped_.pose);

  if (use_odom_) {
    geometry_msgs::msg::TransformStamped odom_trans;
    try {
      odom_trans = tfbuffer_.lookupTransform(
        odom_frame_id_, robot_frame_id_, tf2_ros::fromMsg(
          stamp));
    } catch (tf2::TransformException & e) {
      RCLCPP_ERROR(this->get_logger(), "%s", e.what());
    }
    Eigen::Affine3d odom_affine = tf2::transformToEigen(odom_trans);
    Eigen::Matrix4f odom_mat = odom_affine.matrix().cast<float>();
    if (previous_odom_mat_ != Eigen::Matrix4f::Identity()) {
      sim_trans = sim_trans * previous_odom_mat_.inverse() * odom_mat;
    }
    previous_odom_mat_ = odom_mat;
  }

  pcl::PointCloud<pcl::PointXYZI>::Ptr output_cloud(new pcl::PointCloud<pcl::PointXYZI>);
  rclcpp::Clock system_clock;
  rclcpp::Time time_align_start = system_clock.now();
  registration_->align(*output_cloud, sim_trans);
  last_num_filtered_points_ = output_cloud->size();
  rclcpp::Time time_align_end = system_clock.now();

  Eigen::Matrix4f final_transformation = registration_->getFinalTransformation();

  // Validation: Check convergence
  if (enable_convergence_check_ && !registration_->hasConverged()) {
    RCLCPP_WARN(get_logger(), "Registration did not converge! Using previous pose.");
    return;
  }

  // Validation: Check fitness score
  double fitness_score = registration_->getFitnessScore();
  if (enable_fitness_score_validation_ && fitness_score > fitness_score_threshold_) {
    RCLCPP_WARN(get_logger(), "Fitness score %.4f exceeds threshold %.4f! Using previous pose.", 
                fitness_score, fitness_score_threshold_);
    return;
  }

  // Apply 2D constraint if enabled (for mobile robots)
  if (enable_2d_mode_) {
    final_transformation = projectTo2D(final_transformation);
  }

  // Check if robot is stationary (to prevent drift when not moving)
  bool is_stationary = false;
  if (enable_stationary_check_ && has_previous_transformation_) {
    is_stationary = isStationary(final_transformation, previous_final_transformation_);
    if (is_stationary) {
      if (debug_flag_) {
        std::cout << "Robot is stationary, using previous pose to prevent drift." << std::endl;
      }
      // Use previous transformation instead of new one to prevent drift
      final_transformation = previous_final_transformation_;
    }
  }

  // Store current transformation for next stationary check
  // (update even when stationary to prevent accumulation)
  if (!is_stationary) {
    previous_final_transformation_ = final_transformation;
  }
  has_previous_transformation_ = true;

  publishMapAndPose(cloud_ptr, final_transformation, stamp);

  if (!debug_flag_) {return;}

  tf2::Quaternion quat_tf;
  double roll, pitch, yaw;
  tf2::fromMsg(current_pose_stamped_.pose.orientation, quat_tf);
  tf2::Matrix3x3(quat_tf).getRPY(roll, pitch, yaw);

  std::cout << "---------------------------------------------------------" << std::endl;
  std::cout << "nanoseconds: " << stamp.nanoseconds() << std::endl;
  std::cout << "trans: " << trans_ << std::endl;
  std::cout << "align time:" << time_align_end.seconds() - time_align_start.seconds() << "s" <<
    std::endl;
  std::cout << "number of filtered cloud points: " << filtered_cloud_ptr->size() << std::endl;
  std::cout << "initial transformation:" << std::endl;
  std::cout << sim_trans << std::endl;
  std::cout << "has converged: " << registration_->hasConverged() << std::endl;
  std::cout << "fitness score: " << registration_->getFitnessScore() << std::endl;
  std::cout << "final transformation:" << std::endl;
  std::cout << final_transformation << std::endl;
  std::cout << "rpy" << std::endl;
  std::cout << "roll:" << roll * 180 / M_PI << "," <<
    "pitch:" << pitch * 180 / M_PI << "," <<
    "yaw:" << yaw * 180 / M_PI << std::endl;
  int num_submaps = map_array_msg_.submaps.size();
  std::cout << "num_submaps:" << num_submaps << std::endl;
  std::cout << "moving distance:" << latest_distance_ << std::endl;
  std::cout << "---------------------------------------------------------" << std::endl;
}

void ScanMatcherComponent::publishMapAndPose(
  const pcl::PointCloud<pcl::PointXYZI>::ConstPtr & cloud_ptr,
  const Eigen::Matrix4f final_transformation, const rclcpp::Time stamp)
{

  Eigen::Vector3d position = final_transformation.block<3, 1>(0, 3).cast<double>();

  Eigen::Matrix3d rot_mat = final_transformation.block<3, 3>(0, 0).cast<double>();
  Eigen::Quaterniond quat_eig(rot_mat);
  geometry_msgs::msg::Quaternion quat_msg = tf2::toMsg(quat_eig);

  if(publish_tf_){
    geometry_msgs::msg::TransformStamped transform_stamped;
    transform_stamped.header.stamp = stamp;
    transform_stamped.header.frame_id = global_frame_id_;
    transform_stamped.child_frame_id = robot_frame_id_;
    transform_stamped.transform.translation.x = position.x();
    transform_stamped.transform.translation.y = position.y();
    transform_stamped.transform.translation.z = position.z();
    transform_stamped.transform.rotation = quat_msg;
    broadcaster_.sendTransform(transform_stamped);
  }

  current_pose_stamped_.header.stamp = stamp;
  current_pose_stamped_.pose.position.x = position.x();
  current_pose_stamped_.pose.position.y = position.y();
  current_pose_stamped_.pose.position.z = position.z();
  current_pose_stamped_.pose.orientation = quat_msg;
  pose_pub_->publish(current_pose_stamped_);

  if (publish_pose_with_covariance_ && pose_with_cov_pub_) {
    geometry_msgs::msg::PoseWithCovarianceStamped pwc;
    pwc.header.stamp = stamp;
    pwc.header.frame_id = global_frame_id_;
    pwc.pose.pose = current_pose_stamped_.pose;

    // Derive covariance from registration quality
    double fitness = 1.0;
    try { fitness = registration_->getFitnessScore(); } catch (...) {}
    const double n_pts = static_cast<double>(std::max<size_t>(last_num_filtered_points_, 1));

    double trans_var = cov_const_trans_;
    double rot_var = cov_const_rot_;
    if (covariance_mode_ == "Scaled") {
      trans_var = std::max(cov_min_trans_, cov_scale_trans_ * fitness / n_pts);
      rot_var = std::max(cov_min_rot_, cov_scale_rot_ * fitness / n_pts);
    } else if (covariance_mode_ == "Threshold") {
      if (fitness < cov_threshold_) {
        trans_var = cov_low_value_trans_;
        rot_var = cov_low_value_rot_;
      } else {
        trans_var = std::max(cov_min_trans_, cov_scale_trans_ * fitness);
        rot_var = std::max(cov_min_rot_, cov_scale_rot_ * fitness);
      }
    } else { // Constant
      // keep cov_const_trans_/cov_const_rot_
    }

    for (int i = 0; i < 36; ++i) {pwc.pose.covariance[i] = 0.0;}
    pwc.pose.covariance[0] = trans_var;
    pwc.pose.covariance[7] = trans_var;
    pwc.pose.covariance[14] = trans_var;
    pwc.pose.covariance[21] = rot_var;
    pwc.pose.covariance[28] = rot_var;
    pwc.pose.covariance[35] = rot_var;

    pose_with_cov_pub_->publish(pwc);
  }

  path_.poses.push_back(current_pose_stamped_);
  path_pub_->publish(path_);

  trans_ = (position - previous_position_).norm();
  if (trans_ >= trans_for_mapupdate_ && !mapping_flag_) {
    geometry_msgs::msg::PoseStamped corrent_pose_stamped;
    corrent_pose_stamped = current_pose_stamped_;
    previous_position_ = position;
    mapping_task_ =
      std::packaged_task<void()>(
      std::bind(
        &ScanMatcherComponent::updateMap, this, cloud_ptr,
        final_transformation, corrent_pose_stamped));
    mapping_future_ = mapping_task_.get_future();
    mapping_thread_ = std::thread(std::move(std::ref(mapping_task_)));
    mapping_flag_ = true;
  }
}

void ScanMatcherComponent::updateMap(
  const pcl::PointCloud<pcl::PointXYZI>::ConstPtr cloud_ptr,
  const Eigen::Matrix4f final_transformation,
  const geometry_msgs::msg::PoseStamped corrent_pose_stamped)
{
  pcl::PointCloud<pcl::PointXYZI>::Ptr filtered_cloud_ptr(new pcl::PointCloud<pcl::PointXYZI>());
  pcl::VoxelGrid<pcl::PointXYZI> voxel_grid;
  voxel_grid.setLeafSize(vg_size_for_map_, vg_size_for_map_, vg_size_for_map_);
  voxel_grid.setInputCloud(cloud_ptr);
  voxel_grid.filter(*filtered_cloud_ptr);

  pcl::PointCloud<pcl::PointXYZI>::Ptr transformed_cloud_ptr(new pcl::PointCloud<pcl::PointXYZI>());
  pcl::transformPointCloud(*filtered_cloud_ptr, *transformed_cloud_ptr, final_transformation);

  targeted_cloud_.clear();
  targeted_cloud_ += *transformed_cloud_ptr;
  int num_submaps = map_array_msg_.submaps.size();
  for (int i = 0; i < num_targeted_cloud_ - 1; i++) {
    if (num_submaps - 1 - i < 0) {continue;}
    pcl::PointCloud<pcl::PointXYZI>::Ptr tmp_ptr(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::fromROSMsg(map_array_msg_.submaps[num_submaps - 1 - i].cloud, *tmp_ptr);
    pcl::PointCloud<pcl::PointXYZI>::Ptr transformed_tmp_ptr(new pcl::PointCloud<pcl::PointXYZI>());
    Eigen::Affine3d submap_affine;
    tf2::fromMsg(map_array_msg_.submaps[num_submaps - 1 - i].pose, submap_affine);
    pcl::transformPointCloud(*tmp_ptr, *transformed_tmp_ptr, submap_affine.matrix());
    targeted_cloud_ += *transformed_tmp_ptr;
  }

  /* map array */
  sensor_msgs::msg::PointCloud2::SharedPtr cloud_msg_ptr(
    new sensor_msgs::msg::PointCloud2);
  pcl::toROSMsg(*filtered_cloud_ptr, *cloud_msg_ptr);

  lidarslam_msgs::msg::SubMap submap;
  submap.header.frame_id = global_frame_id_;
  submap.header.stamp = corrent_pose_stamped.header.stamp;
  latest_distance_ += trans_;
  submap.distance = latest_distance_;
  submap.pose = corrent_pose_stamped.pose;
  submap.cloud = *cloud_msg_ptr;
  submap.cloud.header.frame_id = global_frame_id_;
  map_array_msg_.header.stamp = corrent_pose_stamped.header.stamp;
  map_array_msg_.submaps.push_back(submap);
  
  // Trim old submaps if needed (only when prior map is enabled)
  if (use_prior_map_ && max_submaps_to_keep_ > 0) {
    trimSubmaps();
  }
  
  map_array_pub_->publish(map_array_msg_);

  is_map_updated_ = true;

  rclcpp::Time map_time = clock_.now();
  double dt = map_time.seconds() - last_map_time_.seconds();
  if (dt > map_publish_period_) {
    publishMap();
    last_map_time_ = map_time;
  }
}

Eigen::Matrix4f ScanMatcherComponent::getTransformation(const geometry_msgs::msg::Pose pose)
{
  Eigen::Affine3d affine;
  tf2::fromMsg(pose, affine);
  Eigen::Matrix4f sim_trans = affine.matrix().cast<float>();
  return sim_trans;
}

void ScanMatcherComponent::receiveImu(const sensor_msgs::msg::Imu msg)
{
  if (!use_imu_) {return;}

  double roll, pitch, yaw;
  tf2::Quaternion orientation;
  tf2::fromMsg(msg.orientation, orientation);
  tf2::Matrix3x3(orientation).getRPY(roll, pitch, yaw);
  float acc_x = static_cast<float>(msg.linear_acceleration.x) + sin(pitch) * 9.81;
  float acc_y = static_cast<float>(msg.linear_acceleration.y) - cos(pitch) * sin(roll) * 9.81;
  float acc_z = static_cast<float>(msg.linear_acceleration.z) - cos(pitch) * cos(roll) * 9.81;

  Eigen::Vector3f angular_velo{
    static_cast<float>(msg.angular_velocity.x),
    static_cast<float>(msg.angular_velocity.y),
    static_cast<float>(msg.angular_velocity.z)};
  Eigen::Vector3f acc{acc_x, acc_y, acc_z};
  Eigen::Quaternionf quat{
    static_cast<float>(msg.orientation.w),
    static_cast<float>(msg.orientation.x),
    static_cast<float>(msg.orientation.y),
    static_cast<float>(msg.orientation.z)};
  double imu_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9;

  lidar_undistortion_.getImu(angular_velo, acc, quat, imu_time);

}

Eigen::Matrix4f ScanMatcherComponent::projectTo2D(const Eigen::Matrix4f& pose_3d)
{
  // Extract translation
  Eigen::Vector3f translation = pose_3d.block<3, 1>(0, 3);
  
  // Extract rotation matrix and convert to yaw angle
  Eigen::Matrix3f rotation = pose_3d.block<3, 3>(0, 0);
  
  // Get yaw from rotation matrix (Z-axis rotation)
  float yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  
  // Create 2D transformation (only yaw rotation, FIXED Z for mobile robot)
  Eigen::Matrix4f pose_2d = Eigen::Matrix4f::Identity();
  pose_2d(0, 0) = std::cos(yaw);
  pose_2d(0, 1) = -std::sin(yaw);
  pose_2d(1, 0) = std::sin(yaw);
  pose_2d(1, 1) = std::cos(yaw);
  pose_2d(0, 3) = translation.x();
  pose_2d(1, 3) = translation.y();
  pose_2d(2, 3) = static_cast<float>(initial_pose_z_);  // FIX Z to initial value (mobile robot on flat ground)
  
  return pose_2d;
}

bool ScanMatcherComponent::isStationary(const Eigen::Matrix4f& current_trans, 
                                        const Eigen::Matrix4f& previous_trans)
{
  // Calculate translation difference
  Eigen::Vector3f current_position = current_trans.block<3, 1>(0, 3);
  Eigen::Vector3f previous_position = previous_trans.block<3, 1>(0, 3);
  double trans_diff = (current_position - previous_position).norm();
  
  // Calculate rotation difference
  Eigen::Matrix3f current_rotation = current_trans.block<3, 3>(0, 0);
  Eigen::Matrix3f previous_rotation = previous_trans.block<3, 3>(0, 0);
  Eigen::Matrix3f rotation_diff = current_rotation * previous_rotation.transpose();
  
  // Extract angle from rotation difference
  float angle_diff = std::acos(std::min(1.0f, std::max(-1.0f, 
                               (rotation_diff.trace() - 1.0f) / 2.0f)));
  
  // Check if both translation and rotation changes are below thresholds
  bool is_stationary = (trans_diff < stationary_trans_threshold_) && 
                       (std::abs(angle_diff) < stationary_rot_threshold_);
  
  if (debug_flag_ && is_stationary) {
    std::cout << "Stationary detected - trans_diff: " << trans_diff 
              << "m, angle_diff: " << angle_diff * 180.0 / M_PI << " deg" << std::endl;
  }
  
  return is_stationary;
}

void ScanMatcherComponent::publishMap()
{
  RCLCPP_INFO(get_logger(), "publish a map");

  pcl::PointCloud<pcl::PointXYZI>::Ptr map_ptr(new pcl::PointCloud<pcl::PointXYZI>);
  for (auto & submap : map_array_msg_.submaps) {
    pcl::PointCloud<pcl::PointXYZI>::Ptr submap_cloud_ptr(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::PointCloud<pcl::PointXYZI>::Ptr transformed_submap_cloud_ptr(
        new pcl::PointCloud<pcl::PointXYZI>);
    pcl::fromROSMsg(submap.cloud, *submap_cloud_ptr);
    
    Eigen::Affine3d affine;
    tf2::fromMsg(submap.pose, affine);
    pcl::transformPointCloud(
      *submap_cloud_ptr, *transformed_submap_cloud_ptr,
      affine.matrix().cast<float>());

    *map_ptr += *transformed_submap_cloud_ptr;
  }
  std::cout << "number of map　points: " << map_ptr->size() << std::endl;

  sensor_msgs::msg::PointCloud2::SharedPtr map_msg_ptr(new sensor_msgs::msg::PointCloud2);
  pcl::toROSMsg(*map_ptr, *map_msg_ptr);
  map_msg_ptr->header.frame_id = global_frame_id_;
  map_pub_->publish(*map_msg_ptr);
}

void ScanMatcherComponent::loadInitialMapFromPCD(const std::string& pcd_path)
{
  RCLCPP_INFO(get_logger(), "Loading initial map from: %s", pcd_path.c_str());
  
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>());
  if (pcl::io::loadPCDFile<pcl::PointXYZI>(pcd_path, *cloud) == -1) {
    RCLCPP_ERROR(get_logger(), "Failed to load PCD file: %s", pcd_path.c_str());
    return;
  }
  
  RCLCPP_INFO(get_logger(), "Loaded %zu points from PCD", cloud->size());
  
  // Downsample the prior map to reduce computational load
  pcl::PointCloud<pcl::PointXYZI>::Ptr downsampled_cloud(new pcl::PointCloud<pcl::PointXYZI>());
  pcl::VoxelGrid<pcl::PointXYZI> voxel_grid;
  voxel_grid.setLeafSize(vg_size_for_map_, vg_size_for_map_, vg_size_for_map_);
  voxel_grid.setInputCloud(cloud);
  voxel_grid.filter(*downsampled_cloud);
  
  RCLCPP_INFO(get_logger(), "Downsampled to %zu points (voxel size: %.3f m)", 
              downsampled_cloud->size(), vg_size_for_map_);
  
  // Create a single submap from the loaded cloud
  lidarslam_msgs::msg::SubMap submap;
  submap.header.stamp = this->now();
  submap.header.frame_id = global_frame_id_;
  submap.distance = 0.0;
  
  // Set identity pose for the initial map
  submap.pose.position.x = 0.0;
  submap.pose.position.y = 0.0;
  submap.pose.position.z = 0.0;
  submap.pose.orientation.x = 0.0;
  submap.pose.orientation.y = 0.0;
  submap.pose.orientation.z = 0.0;
  submap.pose.orientation.w = 1.0;
  
  // Convert downsampled cloud to ROS message
  sensor_msgs::msg::PointCloud2 cloud_msg;
  pcl::toROSMsg(*downsampled_cloud, cloud_msg);
  submap.cloud = cloud_msg;
  
  // Initialize map_array_msg_
  map_array_msg_.header = submap.header;
  map_array_msg_.submaps.clear();
  map_array_msg_.submaps.push_back(submap);
  
  // Set downsampled cloud as targeted cloud for registration
  registration_->setInputTarget(downsampled_cloud);
  
  RCLCPP_INFO(get_logger(), "Initial map loaded and set as registration target");
  
  // Publish the initial map immediately so it appears in RViz
  RCLCPP_INFO(get_logger(), "Publishing initial map to RViz...");
  publishMap();
  
  // Also publish map_array for graph_based_slam
  map_array_pub_->publish(map_array_msg_);
}

void ScanMatcherComponent::modifiedMapArrayCallback(const lidarslam_msgs::msg::MapArray::SharedPtr msg)
{
  RCLCPP_DEBUG(get_logger(), "Received modified map array with %zu submaps", msg->submaps.size());
  
  // Update map_array_msg_ with the optimized map from graph_based_slam
  map_array_msg_ = *msg;
  
  // Reconstruct targeted_cloud from updated submaps
  pcl::PointCloud<pcl::PointXYZI>::Ptr updated_target(new pcl::PointCloud<pcl::PointXYZI>());
  
  for (const auto& submap : msg->submaps) {
    pcl::PointCloud<pcl::PointXYZI>::Ptr submap_cloud(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::PointCloud<pcl::PointXYZI>::Ptr transformed_cloud(new pcl::PointCloud<pcl::PointXYZI>());
    
    pcl::fromROSMsg(submap.cloud, *submap_cloud);
    
    Eigen::Affine3d affine;
    tf2::fromMsg(submap.pose, affine);
    pcl::transformPointCloud(*submap_cloud, *transformed_cloud, affine.matrix().cast<float>());
    
    *updated_target += *transformed_cloud;
  }
  
  if (updated_target->size() > 0) {
    registration_->setInputTarget(updated_target);
    RCLCPP_DEBUG(get_logger(), "Updated registration target with %zu points", updated_target->size());
  }
}

void ScanMatcherComponent::trimSubmaps()
{
  if (max_submaps_to_keep_ <= 0) {
    return;  // No trimming
  }
  
  // Calculate actual limit: if prior map is loaded, keep it + (max_submaps_to_keep - 1) new submaps
  int effective_limit = max_submaps_to_keep_;
  int start_index = 0;
  
  if (use_prior_map_ && !map_array_msg_.submaps.empty()) {
    // Protect the first submap (prior map) from trimming
    effective_limit = max_submaps_to_keep_ + 1;  // +1 for the prior map
    start_index = 1;  // Start trimming from the second submap
  }
  
  if (static_cast<int>(map_array_msg_.submaps.size()) > effective_limit) {
    int to_remove = map_array_msg_.submaps.size() - effective_limit;
    // Remove oldest submaps (excluding the first one if it's a prior map)
    map_array_msg_.submaps.erase(
      map_array_msg_.submaps.begin() + start_index,
      map_array_msg_.submaps.begin() + start_index + to_remove);
    
    RCLCPP_DEBUG(get_logger(), "Trimmed %d submaps, keeping %d (prior_map protected: %s)", 
                 to_remove, static_cast<int>(map_array_msg_.submaps.size()),
                 use_prior_map_ ? "true" : "false");
  }
}

}

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(graphslam::ScanMatcherComponent)
