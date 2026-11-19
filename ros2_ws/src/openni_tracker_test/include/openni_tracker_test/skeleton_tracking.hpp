#include <chrono>
#include <thread>
#include <memory>
#include <vector>
#include <string>

#include <OpenNI.h>
#include <NiTE.h>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2_ros/transform_broadcaster.h"

class SkeletonTracking : public rclcpp::Node
{
  public:
    SkeletonTracking(); // Declaracao do tipo do node
    ~SkeletonTracking();
  private:
    std::shared_ptr<tf2_ros::TransformBroadcaster> pose_pub;
    std::thread tracking_thread;
    void skeletonPublishProcess();

    void updateUserState(const nite::UserData &user, unsigned long long ts);
    size_t count_;
};