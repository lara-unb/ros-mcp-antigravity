#include <array>
#include <chrono>
#include <thread>
#include <memory>
#include <vector>
#include <string>

#include <OpenNI.h>
#include <NiTE.h>

#include <opencv2/opencv.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2_ros/transform_broadcaster.h"

class Nite2Tracker : public rclcpp::Node
{
  public:
    Nite2Tracker(); // Declaracao do tipo do node
    ~Nite2Tracker();
  private:
    // Limite de usuarios simultaneos suportado pelo NiTE2/arrays de estado
    static constexpr std::size_t kMaxUsers = 10;

    openni::Device	device;

    openni::VideoStream			depthStream;
    openni::VideoStream			colorStream;
    openni::VideoStream**		  streams;

    int width;
    int height;

    nite::UserTracker userTracker;

    nite::UserId m_poseUser;
    uint64_t m_poseTime;

    std::array<bool, kMaxUsers> visible_users_{};
    std::array<nite::SkeletonState, kMaxUsers> skeleton_states_{};

    std::shared_ptr<tf2_ros::TransformBroadcaster> pose_pub;

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_image_pub;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr color_info_pub;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_pub;

    sensor_msgs::msg::CameraInfo color_info_;
    sensor_msgs::msg::CameraInfo depth_info_;

    std::thread tracking_thread;
    void publishProcess();

    void updateUserState(const nite::UserData &user, unsigned long long ts);
    static sensor_msgs::msg::CameraInfo makeCameraInfo(
        const openni::VideoStream &stream, const std::string &frame_id);
    size_t count_;
};