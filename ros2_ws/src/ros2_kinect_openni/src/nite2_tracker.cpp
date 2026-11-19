#include <cmath>
#include <stdexcept>
#include <iostream>

#include "ros2_kinect_openni/nite2_tracker.hpp"

// NOTE: these joint names have reverse sides. left->right
std::string jointNames[] = {"head", "neck", "right_shoulder", "left_shoulder", "right_elbow", 
  "left_elbow", "right_hand", "left_hand", "torso", "right_hip", "left_hip", "right_knee", "left_knee", "right_foot", "left_foot"};


Nite2Tracker::Nite2Tracker() : Node("nite2_tracker"), count_(0) {
        // Declara parametro que indica topico de onde pegamos as imagens
      this->declare_parameter("camera_frame", "k1");
      this->declare_parameter("output_image", "k1_image");
      this->declare_parameter("output_depth_image", "k1_depth_image");
      // URI OpenNI2 do dispositivo (ex.: "1d27/0601@2/2"). Vazio = ANY_DEVICE.
      // Necessario para diferenciar sensores ao rodar mais de um Kinect.
      this->declare_parameter("device_uri", "");

      pose_pub = std::make_unique<tf2_ros::TransformBroadcaster>(this);
      image_pub = this->create_publisher<sensor_msgs::msg::Image>(this->get_parameter("output_image").as_string(), 10);
      depth_image_pub = this->create_publisher<sensor_msgs::msg::Image>(this->get_parameter("output_depth_image").as_string(), 10);
      color_info_pub = this->create_publisher<sensor_msgs::msg::CameraInfo>(this->get_parameter("output_image").as_string() + "/camera_info", 10);
      depth_info_pub = this->create_publisher<sensor_msgs::msg::CameraInfo>(this->get_parameter("output_depth_image").as_string() + "/camera_info", 10);

	    openni::Status rc = openni::OpenNI::initialize();
	    if (rc != openni::STATUS_OK)
	    {
		    throw std::runtime_error(
            std::string("Failed to initialize OpenNI: ") + openni::OpenNI::getExtendedError());
	    }

	    const std::string deviceUriParam = this->get_parameter("device_uri").as_string();
	    const char* deviceUri = deviceUriParam.empty() ? openni::ANY_DEVICE : deviceUriParam.c_str();

      rc = device.open(deviceUri);
      if (rc != openni::STATUS_OK)
      {
          openni::OpenNI::shutdown();
          throw std::runtime_error(
              std::string("Failed to open device '") + deviceUriParam + "': " + openni::OpenNI::getExtendedError());
      }

	    // Start both depth and color streams

      rc = depthStream.create(device, openni::SENSOR_DEPTH);
      if (rc == openni::STATUS_OK)
      {
        openni::VideoMode depthVideoMode;
        depthVideoMode.setResolution(640, 480);
        depthVideoMode.setFps(30);
        depthVideoMode.setPixelFormat( openni::PIXEL_FORMAT_DEPTH_1_MM );
        depthStream.setVideoMode(depthVideoMode);

        rc = depthStream.start();
        if (rc != openni::STATUS_OK)
        {
          printf("SimpleViewer: Couldn't start depth stream:\n%s\n", openni::OpenNI::getExtendedError());
          depthStream.destroy();
        }
      }
      else
      {
        printf("SimpleViewer: Couldn't find depth stream:\n%s\n", openni::OpenNI::getExtendedError());
      }

      rc = colorStream.create(device, openni::SENSOR_COLOR);
      if (rc == openni::STATUS_OK)
      {
        openni::VideoMode colorVideoMode;
        colorVideoMode.setResolution(640, 480);
        colorVideoMode.setFps(30);
        colorVideoMode.setPixelFormat(openni::PIXEL_FORMAT_RGB888 );
        colorStream.setVideoMode(colorVideoMode);

        rc = colorStream.start();
        if (rc != openni::STATUS_OK)
        {
          printf("SimpleViewer: Couldn't start color stream:\n%s\n", openni::OpenNI::getExtendedError());
          colorStream.destroy();
        }
      }
      else
      {
        printf("SimpleViewer: Couldn't find color stream:\n%s\n", openni::OpenNI::getExtendedError());
      }

      if (!depthStream.isValid() || !colorStream.isValid())
      {
        device.close();
        openni::OpenNI::shutdown();
        throw std::runtime_error("No valid depth/color streams available from device");
      }

      device.setImageRegistrationMode( openni::IMAGE_REGISTRATION_DEPTH_TO_COLOR );

      RCLCPP_INFO(this->get_logger(), "OpenNI Setup complete. Setting up NiTE2");

      const std::string ref_frame_setup = this->get_parameter("camera_frame").as_string();
      color_info_ = makeCameraInfo(colorStream, ref_frame_setup);
      depth_info_ = makeCameraInfo(depthStream, ref_frame_setup);

      // Nite Startup

      nite::Status niteRc;

      niteRc = nite::NiTE::initialize();
      if (niteRc != nite::STATUS_OK)
      {
        device.close();
        openni::OpenNI::shutdown();
        throw std::runtime_error("Failed to initialize NiTE2");
      }

      niteRc = userTracker.create(&device);
      if (niteRc != nite::STATUS_OK)
      {
        nite::NiTE::shutdown();
        device.close();
        openni::OpenNI::shutdown();
        throw std::runtime_error("Failed to create NiTE2 user tracker");
      }

      userTracker.setSkeletonSmoothingFactor(0.1f);

      RCLCPP_INFO(this->get_logger(), "Finished Setup. Starting thread...");

      tracking_thread = std::thread(&Nite2Tracker::publishProcess, this);
 
}

Nite2Tracker::~Nite2Tracker() {
  if(tracking_thread.joinable()) {
    tracking_thread.join();
  }
  userTracker.destroy();
  colorStream.destroy();
  depthStream.destroy();
  device.close();
  nite::NiTE::shutdown();
  openni::OpenNI::shutdown();

  return;
} 


sensor_msgs::msg::CameraInfo Nite2Tracker::makeCameraInfo(
    const openni::VideoStream &stream, const std::string &frame_id)
{
  sensor_msgs::msg::CameraInfo info;
  const openni::VideoMode mode = stream.getVideoMode();
  const double width = mode.getResolutionX();
  const double height = mode.getResolutionY();

  // OpenNI2 nao expoe calibracao intrinseca; aproximamos a partir do FOV
  // nominal do sensor. Substitua por calibracao real quando disponivel.
  const double hfov = stream.getHorizontalFieldOfView();
  const double vfov = stream.getVerticalFieldOfView();
  const double fx = (width / 2.0) / std::tan(hfov / 2.0);
  const double fy = (height / 2.0) / std::tan(vfov / 2.0);
  const double cx = width / 2.0;
  const double cy = height / 2.0;

  info.header.frame_id = frame_id;
  info.width = static_cast<uint32_t>(width);
  info.height = static_cast<uint32_t>(height);
  info.distortion_model = "plumb_bob";
  info.d = {0.0, 0.0, 0.0, 0.0, 0.0};
  info.k = {fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0};
  info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  info.p = {fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0};
  return info;
}

void Nite2Tracker::updateUserState(const nite::UserData &user, unsigned long long ts) {
  if (static_cast<std::size_t>(user.getId()) >= kMaxUsers) {
    RCLCPP_WARN(this->get_logger(), "Ignoring user #%d: exceeds supported max of %zu users",
                user.getId(), kMaxUsers);
    return;
  }

  if(user.isNew()) {
    printf("[%08llu] User #%d:\t%s\n", ts, user.getId(), "New");
  }
  else if (user.isVisible() && !visible_users_[user.getId()]) {
    printf("[%08llu] User #%d:\t%s\n", ts, user.getId(), "Visible");
  }
  else if (!user.isVisible() && visible_users_[user.getId()]) {
    printf("[%08llu] User #%d:\t%s\n", ts, user.getId(), "Out of Scene");
  }
  else if (user.isLost()) {
    printf("[%08llu] User #%d:\t%s\n", ts, user.getId(), "Lost");
  }
  
  visible_users_[user.getId()] = user.isVisible();
  
  if(skeleton_states_[user.getId()] != user.getSkeleton().getState()) {
    switch(skeleton_states_[user.getId()] = user.getSkeleton().getState()) {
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


void Nite2Tracker::publishProcess()
{   
    RCLCPP_WARN(this->get_logger(), "Start moving around to get detected... (PSI pose may be required for skeleton calibration, depending on the configuration)");  
    const std::string camera_frame_id = this->get_parameter("camera_frame").as_string();
    while(rclcpp::ok()) {
        cv::Mat imageBGR;
        openni::VideoFrameRef		colorFrame;
        colorStream.readFrame(&colorFrame);

        openni::VideoFrameRef depthFrame;
        depthStream.readFrame(&depthFrame);
        if (depthFrame.isValid())
        {
          cv::Mat depthMat(depthFrame.getHeight(), depthFrame.getWidth(), CV_16UC1,
                            (void *) depthFrame.getData());

          std_msgs::msg::Header depth_header;
          depth_header.stamp = this->get_clock()->now();
          depth_header.frame_id = camera_frame_id;

          sensor_msgs::msg::Image::SharedPtr depth_msg =
              cv_bridge::CvImage(depth_header, "16UC1", depthMat).toImageMsg();
          depth_image_pub->publish(*depth_msg);

          depth_info_.header = depth_header;
          depth_info_pub->publish(depth_info_);
        }

        if(colorFrame.isValid()){

        cv::Mat imageRGB(colorFrame.getHeight(), colorFrame.getWidth(), CV_8UC3, (void *) colorFrame.getData());

        cv::cvtColor(imageRGB, imageBGR, cv::COLOR_RGB2BGR);

        nite::UserTrackerFrameRef  userFrame;
        userTracker.readFrame( &userFrame);

        const nite::Array<nite::UserData>& users = userFrame.getUsers();
        for(int i = 0; i < users.getSize(); ++i) {
          const nite::UserData& user = users[i];
          updateUserState(user, userFrame.getTimestamp());
          if(user.isNew()) {
              RCLCPP_INFO(this->get_logger(), "Found a new user.");
              userTracker.startSkeletonTracking(user.getId());
          }
          else if(user.getSkeleton().getState() == nite::SKELETON_TRACKED) {
              RCLCPP_INFO(this->get_logger(), "Now tracking user %d", user.getId());
              const nite::Skeleton skeleton = user.getSkeleton();

              geometry_msgs::msg::TransformStamped transform;
              std::string ref_frame = this->get_parameter("camera_frame").as_string();
              transform.header.stamp = this->get_clock()->now();;
              transform.header.frame_id = ref_frame;

              nite::SkeletonJoint aJoints[15];
              aJoints[0] = skeleton.getJoint(nite::JOINT_HEAD);
              aJoints[1] = skeleton.getJoint( nite::JOINT_NECK );
              aJoints[2] = skeleton.getJoint( nite::JOINT_LEFT_SHOULDER );
              aJoints[3] = skeleton.getJoint( nite::JOINT_RIGHT_SHOULDER );
              aJoints[4] = skeleton.getJoint( nite::JOINT_LEFT_ELBOW );
              aJoints[5] = skeleton.getJoint( nite::JOINT_RIGHT_ELBOW );
              aJoints[6] = skeleton.getJoint( nite::JOINT_LEFT_HAND );
              aJoints[7] = skeleton.getJoint( nite::JOINT_RIGHT_HAND );
              aJoints[8] = skeleton.getJoint( nite::JOINT_TORSO );
              aJoints[9] = skeleton.getJoint( nite::JOINT_LEFT_HIP );
              aJoints[10] = skeleton.getJoint( nite::JOINT_RIGHT_HIP );
              aJoints[11] = skeleton.getJoint( nite::JOINT_LEFT_KNEE );
              aJoints[12] = skeleton.getJoint( nite::JOINT_RIGHT_KNEE );
              aJoints[13] = skeleton.getJoint( nite::JOINT_LEFT_FOOT );
              aJoints[14] = skeleton.getJoint( nite::JOINT_RIGHT_FOOT );

              cv::Point2f aPoint[15];
              for( int s = 0; s < 15; ++s )
              {
                if(aJoints[s].getPositionConfidence() > 0.5) {
                  nite::Point3f position = aJoints[s].getPosition();
                  nite::Quaternion orientation = aJoints[s].getOrientation();

                  userTracker.convertJointCoordinatesToDepth( 
                          position.x, position.y, position.z,
                          &(aPoint[s].x), &(aPoint[s].y) );

                  if(orientation.x * orientation.x + 
                      orientation.y * orientation.y +
                      orientation.z * orientation.z < 0.001) {
                      orientation = nite::Quaternion(1,0,0,0);
                  }
                      
                  std::stringstream frame;
                  frame << ref_frame << "_" << jointNames[s] << "_" << user.getId();
                  
                  transform.child_frame_id = frame.str();
                  // O NiTE usa x/y/z = direita/cima/frente (sistema espelhado); inverter x
                  // gera um sistema destro (x esquerda), compativel com a tf estatica de calibracao.
                  transform.transform.translation.x = -position.x / 1000.0;
                  transform.transform.translation.y = position.y / 1000.0;
                  transform.transform.translation.z = position.z / 1000.0;

                  transform.transform.rotation.x = orientation.x;
                  transform.transform.rotation.y = orientation.y;
                  transform.transform.rotation.z = orientation.z;
                  transform.transform.rotation.w = orientation.w;

                  pose_pub->sendTransform(transform);

                  userTracker.convertJointCoordinatesToDepth( 
                                          position.x, position.y, position.z,
                                          &(aPoint[s].x), &(aPoint[s].y));

                }
                else {
                  aPoint[s].x = -1;
                  aPoint[s].y = -1;
                }
              }
        
              if((aPoint[0].x > 0) && (aPoint[1].x > 0)) {
                cv::line(imageBGR, aPoint[0], aPoint[1], cv::Scalar(255, 0, 0), 3);
              }
              if((aPoint[1].x > 0) && (aPoint[2].x > 0)){
                cv::line(imageBGR, aPoint[1], aPoint[2], cv::Scalar(255, 0, 0), 3);
              }
              if((aPoint[3].x > 0) && (aPoint[1].x > 0)) {
                cv::line(imageBGR, aPoint[1], aPoint[3], cv::Scalar(255, 0, 0), 3);
              }
              if((aPoint[2].x > 0) && (aPoint[4].x > 0)) {
                cv::line(imageBGR, aPoint[2], aPoint[4], cv::Scalar(255, 0, 0), 3);
              }
              if((aPoint[3].x > 0) && (aPoint[5].x > 0)) {
                cv::line(imageBGR, aPoint[3], aPoint[5], cv::Scalar(255, 0, 0), 3);
              }
              if((aPoint[4].x > 0) && (aPoint[6].x > 0)){
                cv::line(imageBGR, aPoint[4], aPoint[6], cv::Scalar(255, 0, 0), 3);
              }
              if((aPoint[5].x > 0) && (aPoint[7].x > 0)) {
                cv::line(imageBGR, aPoint[5], aPoint[7], cv::Scalar(255, 0, 0), 3);
              }
              if((aPoint[1].x > 0) && (aPoint[8].x > 0)) {
                cv::line(imageBGR, aPoint[1], aPoint[8], cv::Scalar(255, 0, 0), 3);
              }
              if((aPoint[8].x > 0) && (aPoint[9].x > 0)) {  
                cv::line(imageBGR, aPoint[8], aPoint[9], cv::Scalar(255, 0, 0), 3);
              }
              if((aPoint[8].x > 0) && (aPoint[10].x > 0)) {
                cv::line(imageBGR, aPoint[8], aPoint[10], cv::Scalar(255, 0, 0), 3);
              }
              if((aPoint[9].x > 0) && (aPoint[11].x > 0)) {
                cv::line(imageBGR, aPoint[9], aPoint[11], cv::Scalar(255, 0, 0), 3);
              }
              if((aPoint[10].x > 0) && (aPoint[12].x > 0)) {
                cv::line(imageBGR, aPoint[10], aPoint[12], cv::Scalar(255, 0, 0), 3);
              }
              if((aPoint[11].x > 0) && (aPoint[13].x > 0)) {
                cv::line(imageBGR, aPoint[11], aPoint[13], cv::Scalar(255, 0, 0), 3);
              }
              if((aPoint[12].x > 0) && (aPoint[14].x > 0)) {
                cv::line(imageBGR, aPoint[12], aPoint[14], cv::Scalar(255, 0, 0), 3);
              }
        
              for( int s = 0; s < 15; ++s )
                  {
                    if(aJoints[s].getPositionConfidence() > 0.5 )
                      cv:: circle(imageBGR, aPoint[s], 3, cv::Scalar(0, 0, 255), 2 );
                    else
                      cv:: circle(imageBGR, aPoint[s], 3, cv::Scalar(0, 255, 0), 2 );
                  }
              }
              
            
            }
            
            std_msgs::msg::Header color_header;
            color_header.stamp = this->get_clock()->now();
            color_header.frame_id = camera_frame_id;

            sensor_msgs::msg::Image::SharedPtr msg_ =
                cv_bridge::CvImage(color_header, "bgr8", imageBGR).toImageMsg();
            image_pub->publish(*msg_);

            color_info_.header = color_header;
            color_info_pub->publish(color_info_);
          }
          else {
            RCLCPP_ERROR(this->get_logger(), "Failed to get valid color frame");
          }
    }
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<Nite2Tracker>());
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("nite2_tracker"), "Falha ao iniciar nite2_tracker: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}