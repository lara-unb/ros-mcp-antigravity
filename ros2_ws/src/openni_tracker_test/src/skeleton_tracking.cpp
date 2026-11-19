#include <iostream>

#include "openni_tracker_test/skeleton_tracking.hpp"

#define MAX_USERS 10
bool g_visibleUsers[MAX_USERS] = {false};
nite::SkeletonState g_skeletonStates[MAX_USERS] = {nite::SKELETON_NONE};
double confidence = 0.5;

SkeletonTracking::SkeletonTracking() : Node("skeleton_tracking"), count_(0) {
        // Declara parametro que indica topico de onde pegamos as imagens
        this->declare_parameter("camera_frame", "kinect1");
        this->declare_parameter("device", "default");

        pose_pub = std::make_unique<tf2_ros::TransformBroadcaster>(this);

        tracking_thread = std::thread(&SkeletonTracking::skeletonPublishProcess, this);
}

SkeletonTracking::~SkeletonTracking() {
    nite::NiTE::shutdown();
    return;
} 


void SkeletonTracking::updateUserState(const nite::UserData &user, unsigned long long ts) {
  if(user.isNew()) {
    printf("[%08llu] User #%d:\t%s\n", ts, user.getId(), "New");
  }
  else if (user.isVisible() && !g_visibleUsers[user.getId()]) {
    printf("[%08llu] User #%d:\t%s\n", ts, user.getId(), "Visible");
  }
  else if (!user.isVisible() && g_visibleUsers[user.getId()]) {
    printf("[%08llu] User #%d:\t%s\n", ts, user.getId(), "Out of Scene");
  }
  else if (user.isLost()) {
    printf("[%08llu] User #%d:\t%s\n", ts, user.getId(), "Lost");
  }
  
  g_visibleUsers[user.getId()] = user.isVisible();
  
  if(g_skeletonStates[user.getId()] != user.getSkeleton().getState()) {
    switch(g_skeletonStates[user.getId()] = user.getSkeleton().getState()) {
    case nite::SKELETON_NONE:
      printf("[%08llu] User #%d:\t%s\n", ts, user.getId(), "Stopped tracking");
      break;
    case nite::SKELETON_CALIBRATING:
      printf("[%08llu] User #%d:\t%s\n", ts, user.getId(), "Calibrating");
      break;
    case nite::SKELETON_TRACKED:
      printf("[%08llu] User #%d:\t%s\n", ts, user.getId(), "Tracking");
      break;
    case nite::SKELETON_CALIBRATION_ERROR_NOT_IN_POSE:
    case nite::SKELETON_CALIBRATION_ERROR_HANDS:
    case nite::SKELETON_CALIBRATION_ERROR_LEGS:
    case nite::SKELETON_CALIBRATION_ERROR_HEAD:
    case nite::SKELETON_CALIBRATION_ERROR_TORSO:
      printf("[%08llu] User #%d:\t%s\n", ts, user.getId(), "Calibration Failed");
      break;
    }
  }
}


void SkeletonTracking::skeletonPublishProcess()
{

    const std::map<nite::JointType, std::string> joints = {
      {nite::JOINT_HEAD,           "head"},
      {nite::JOINT_NECK,           "neck"}, 
      {nite::JOINT_LEFT_HAND,      "left_hand"},
      {nite::JOINT_LEFT_ELBOW,     "left_elbow"},
      {nite::JOINT_LEFT_SHOULDER,  "left_shoulder"},
      {nite::JOINT_RIGHT_HAND,     "right_hand"},
      {nite::JOINT_RIGHT_ELBOW,    "right_elbow"},
      {nite::JOINT_RIGHT_SHOULDER, "right_shoulder"},
      {nite::JOINT_RIGHT_FOOT,     "right_foot"},
      {nite::JOINT_RIGHT_KNEE,     "right_knee"},
      {nite::JOINT_RIGHT_HIP,      "right_hip"},
      {nite::JOINT_LEFT_FOOT,      "left_foot"},
      {nite::JOINT_LEFT_KNEE,      "left_knee"},
      {nite::JOINT_LEFT_HIP,       "left_hip"},
      {nite::JOINT_TORSO,          "torso"},
    };

    nite::UserTracker userTracker;
    nite::Status niteRc;
  
    nite::NiTE::initialize();

    niteRc = userTracker.create();
    if(niteRc != nite::STATUS_OK) {
        RCLCPP_ERROR(this->get_logger(), "Couldn't create user tracker");
        return;
    }
  
    RCLCPP_WARN(this->get_logger(), "Start moving around to get detected... (PSI pose may be required for skeleton calibration, depending on the configuration)");
  
    nite::UserTrackerFrameRef userTrackerFrame;

    while(rclcpp::ok()) {
        niteRc = userTracker.readFrame(&userTrackerFrame);
        if(niteRc == nite::STATUS_OK) {
            const nite::Array<nite::UserData>& users = userTrackerFrame.getUsers();
            for(int i = 0; i < users.getSize(); ++i) {
	            const nite::UserData& user = users[i];
	            updateUserState(user, userTrackerFrame.getTimestamp());
	            if(user.isNew()) {
	                RCLCPP_INFO(this->get_logger(), "Found a new user.");
	                userTracker.startSkeletonTracking(user.getId());
	            }
	            else if(user.getSkeleton().getState() == nite::SKELETON_TRACKED) {
	                RCLCPP_INFO(this->get_logger(), "Now tracking user %d", user.getId());
	                const nite::Skeleton skeleton = user.getSkeleton();
        
	                geometry_msgs::msg::TransformStamped transform;
	                transform.header.stamp = this->get_clock()->now();;
	                transform.header.frame_id = this->get_parameter("camera_frame").as_string();;
	  
                    for(const auto &jointNamePair : joints) {
                        const nite::SkeletonJoint& joint = skeleton.getJoint(jointNamePair.first);

                        if(joint.getPositionConfidence() > confidence) {
                            nite::Point3f position = joint.getPosition();
                            nite::Quaternion orientation = joint.getOrientation();
                            
                            // If the orientation isn't a unit quaternion, replace it with the identy quaternion
                            // (Should only occur for hands and feet)
                            if(orientation.x * orientation.x + 
                            orientation.y * orientation.y +
                            orientation.z * orientation.z < 0.001) {
                                orientation = nite::Quaternion(1,0,0,0);
                            }
                            
                            std::stringstream frame;
                            frame << jointNamePair.second << "_" << user.getId();
                            
                            transform.child_frame_id = frame.str();
                            transform.transform.translation.x = position.x / 1000.0;
                            transform.transform.translation.y = position.y / 1000.0;
                            transform.transform.translation.z = position.z / 1000.0;

                            transform.transform.rotation.x = orientation.x;
                            transform.transform.rotation.y = orientation.y;
                            transform.transform.rotation.z = orientation.z;
                            transform.transform.rotation.w = orientation.w;

                            pose_pub->sendTransform(transform);
                        }
                    }
                }
            }
        }
        else {
          RCLCPP_WARN(this->get_logger(),"Get next frame failed.");
        }
    }
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SkeletonTracking>());
  rclcpp::shutdown();
  return 0;
}