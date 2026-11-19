cmake_minimum_required(VERSION 3.8)
project(ros2_kinect_openni)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS aruco)
find_package(cv_bridge REQUIRED)

set(OPENNI_DRIVERS_INCLUDE_DIR "/usr/local/include/OpenNI2")
set(NITE_INCLUDE_DIR "/usr/local/include/NiTE-Linux-x64-2.2")
set(OPENNI_LIBRARY_DIR "/usr/local/lib")

find_library(OPENNI_LIBS OpenNI2 NiTE2 HINTS ${OPENNI_LIBRARY_DIR})

include_directories(include
                    ${OPENNI_DRIVERS_INCLUDE_DIR}
                    ${NITE_INCLUDE_DIR}
                    ${sensor_msgs_INCLUDE_DIRS}
                    ${cv_bridge_INCLUDE_DIRS}
                    ${OpenCV_INCLUDE_DIRS})

link_directories(${OPENNI_LIBRARY_DIR})

add_executable(nite2_tracker src/nite2_tracker.cpp)
ament_target_dependencies(nite2_tracker rclcpp rclcpp_components geometry_msgs tf2 tf2_ros OpenCV cv_bridge)
target_include_directories(nite2_tracker PRIVATE ${OPENNI_DRIVERS_INCLUDE_DIR} ${NITE_INCLUDE_DIR})
target_link_libraries(nite2_tracker NiTE2 OpenNI2)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(TARGETS nite2_tracker DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch/
        DESTINATION share/${PROJECT_NAME}/launch)

ament_package()
