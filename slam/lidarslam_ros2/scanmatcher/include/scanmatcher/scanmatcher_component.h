#ifndef GS_SM_COMPONENT_H_INCLUDED
#define GS_SM_COMPONENT_H_INCLUDED

#if __cplusplus
extern "C" {
#endif

// The below macros are taken from https://gcc.gnu.org/wiki/Visibility and from
// demos/composition/include/composition/visibility_control.h at https://github.com/ros2/demos
#if defined _WIN32 || defined __CYGWIN__
  #ifdef __GNUC__
    #define GS_SM_EXPORT __attribute__ ((dllexport))
    #define GS_SM_IMPORT __attribute__ ((dllimport))
  #else
    #define GS_SM_EXPORT __declspec(dllexport)
    #define GS_SM_IMPORT __declspec(dllimport)
  #endif
  #ifdef GS_SM_BUILDING_DLL
    #define GS_SM_PUBLIC GS_SM_EXPORT
  #else
    #define GS_SM_PUBLIC GS_SM_IMPORT
  #endif
  #define GS_SM_PUBLIC_TYPE GS_SM_PUBLIC
  #define GS_SM_LOCAL
#else
  #define GS_SM_EXPORT __attribute__ ((visibility("default")))
  #define GS_SM_IMPORT
  #if __GNUC__ >= 4
    #define GS_SM_PUBLIC __attribute__ ((visibility("default")))
    #define GS_SM_LOCAL  __attribute__ ((visibility("hidden")))
  #else
    #define GS_SM_PUBLIC
    #define GS_SM_LOCAL
  #endif
  #define GS_SM_PUBLIC_TYPE
#endif

#if __cplusplus
} // extern "C"
#endif

#include <rclcpp/rclcpp.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/path.hpp>

#include <lidarslam_msgs/msg/map_array.hpp>
#include "scanmatcher/lidar_undistortion.hpp"

#include <pclomp/ndt_omp.h>
#include <pclomp/ndt_omp_impl.hpp>
#include <pclomp/voxel_grid_covariance_omp.h>
#include <pclomp/voxel_grid_covariance_omp_impl.hpp>
#include <pclomp/gicp_omp.h>
#include <pclomp/gicp_omp_impl.hpp>

#include <mutex>
#include <thread>
#include <future>

#include <pcl_conversions/pcl_conversions.h>

namespace graphslam
{
  class ScanMatcherComponent: public rclcpp::Node
  {
public:
    GS_SM_PUBLIC
    explicit ScanMatcherComponent(const rclcpp::NodeOptions & options);

private:
    rclcpp::Clock clock_;
    tf2_ros::Buffer tfbuffer_;
    tf2_ros::TransformListener listener_;
    tf2_ros::TransformBroadcaster broadcaster_;

    std::string global_frame_id_;
    std::string robot_frame_id_;
    std::string odom_frame_id_;

    boost::shared_ptr<pcl::Registration < pcl::PointXYZI, pcl::PointXYZI >> registration_;

    rclcpp::Subscription < geometry_msgs::msg::PoseStamped > ::SharedPtr initial_pose_sub_;
    rclcpp::Subscription < sensor_msgs::msg::Imu > ::SharedPtr imu_sub_;
    rclcpp::Subscription < sensor_msgs::msg::PointCloud2 > ::SharedPtr input_cloud_sub_;

    std::mutex mtx_;
    pcl::PointCloud < pcl::PointXYZI > targeted_cloud_;
    rclcpp::Time last_map_time_;
    bool mapping_flag_ {false};
    bool is_map_updated_ {false};
    std::thread mapping_thread_;
    std::packaged_task < void() > mapping_task_;
    std::future < void > mapping_future_;

    geometry_msgs::msg::PoseStamped current_pose_stamped_;
    lidarslam_msgs::msg::MapArray map_array_msg_;
    nav_msgs::msg::Path path_;
    rclcpp::Publisher < geometry_msgs::msg::PoseStamped > ::SharedPtr pose_pub_;
    rclcpp::Publisher < geometry_msgs::msg::PoseWithCovarianceStamped > ::SharedPtr pose_with_cov_pub_;
    rclcpp::Publisher < sensor_msgs::msg::PointCloud2 > ::SharedPtr map_pub_;
    rclcpp::Publisher < lidarslam_msgs::msg::MapArray > ::SharedPtr map_array_pub_;
    rclcpp::Publisher < nav_msgs::msg::Path > ::SharedPtr path_pub_;

    void initializePubSub();
    void receiveCloud(
      const pcl::PointCloud < pcl::PointXYZI > ::ConstPtr & input_cloud_ptr,
      const rclcpp::Time stamp);
    void receiveImu(const sensor_msgs::msg::Imu imu_msg);
    void publishMapAndPose(
      const pcl::PointCloud < pcl::PointXYZI > ::ConstPtr & cloud_ptr,
      const Eigen::Matrix4f final_transformation,
      const rclcpp::Time stamp
    );
    Eigen::Matrix4f getTransformation(const geometry_msgs::msg::Pose pose);
    void publishMap();
    void updateMap(
      const pcl::PointCloud < pcl::PointXYZI > ::ConstPtr cloud_ptr,
      const Eigen::Matrix4f final_transformation,
      const geometry_msgs::msg::PoseStamped corrent_pose_stamped
    );

    bool initial_pose_received_ {false};
    bool initial_cloud_received_ {false};

    // setting parameter
    std::string registration_method_;
    double trans_for_mapupdate_;
    double vg_size_for_input_;
    double vg_size_for_map_;
    bool use_min_max_filter_ {false};
    double scan_min_range_ {0.1};
    double scan_max_range_ {100.0};
    double map_publish_period_;
    int num_targeted_cloud_;

    bool set_initial_pose_ {false};
    bool publish_tf_ {true};
    bool use_odom_ {false};
    bool use_imu_ {false};
    bool debug_flag_ {false};
    bool publish_pose_with_covariance_ {true};

    // map
    Eigen::Vector3d previous_position_;
    double trans_;
    double latest_distance_ {0};

    // initial_pose
    double initial_pose_x_;
    double initial_pose_y_;
    double initial_pose_z_;
    double initial_pose_qx_;
    double initial_pose_qy_;
    double initial_pose_qz_;
    double initial_pose_qw_;

    // odom
    Eigen::Matrix4f previous_odom_mat_ {Eigen::Matrix4f::Identity()};

    // imu
    double scan_period_ {0.1};
    LidarUndistortion lidar_undistortion_;

    // topics (parameterizable)
    std::string input_cloud_topic_ {"input_cloud"};
    std::string imu_topic_ {"imu"};
    std::string initial_pose_topic_ {"initial_pose"};
    std::string pose_topic_ {"current_pose"};
    std::string pose_with_cov_topic_ {"pcl_pose"};
    std::string map_topic_ {"map"};
    std::string map_array_topic_ {"map_array"};
    std::string path_topic_ {"path"};

    // covariance scaling parameters
    double cov_scale_trans_ {1.0};
    double cov_scale_rot_ {1.0};
    double cov_min_trans_ {1e-4};
    double cov_min_rot_ {1e-4};
    // covariance mode and params
    std::string covariance_mode_ {"Scaled"}; // Scaled | Threshold | Constant
    double cov_threshold_ {0.5};
    double cov_low_value_trans_ {1e-2};
    double cov_low_value_rot_ {1e-2};
    double cov_const_trans_ {1e-2};
    double cov_const_rot_ {1e-2};

    // last filtered source points count
    size_t last_num_filtered_points_ {0};

    // 2D constraint and validation parameters
    bool enable_2d_mode_ {false};
    bool enable_fitness_score_validation_ {true};
    double fitness_score_threshold_ {2.0};
    bool enable_convergence_check_ {true};
    
    // Stationary detection parameters
    bool enable_stationary_check_ {true};
    double stationary_trans_threshold_ {0.05};  // 5cm
    double stationary_rot_threshold_ {0.05};    // ~3 degrees
    
    // Previous pose for stationary detection
    Eigen::Matrix4f previous_final_transformation_ {Eigen::Matrix4f::Identity()};
    bool has_previous_transformation_ {false};

    // Prior map support
    bool use_prior_map_ {false};
    std::string initial_map_pcd_path_ {""};
    std::string modified_map_array_topic_ {"modified_map_array"};
    int max_submaps_to_keep_ {50};
    rclcpp::Subscription<lidarslam_msgs::msg::MapArray>::SharedPtr modified_map_array_sub_;

    // Helper function for 2D pose projection
    Eigen::Matrix4f projectTo2D(const Eigen::Matrix4f& pose_3d);
    
    // Helper function to check if robot is stationary
    bool isStationary(const Eigen::Matrix4f& current_trans, const Eigen::Matrix4f& previous_trans);

    // Helper functions for prior map support
    void loadInitialMapFromPCD(const std::string& pcd_path);
    void modifiedMapArrayCallback(const lidarslam_msgs::msg::MapArray::SharedPtr msg);
    void trimSubmaps();

  };
}

#endif  //GS_SM_COMPONENT_H_INCLUDED
