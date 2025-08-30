cmake_minimum_required(VERSION 3.8)
project(sc)

set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD 14)
SET(CMAKE_BUILD_TYPE "Release")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

find_package(PCL REQUIRED)
find_package(pcl_conversions REQUIRED)

find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${rclcpp_INCLUDE_DIRS}
  ${geometry_msgs_INCLUDE_DIRS}
)

set(dependencies
    rclcpp
    std_msgs
    geometry_msgs
    sensor_msgs 
    pcl_conversions
    OpenCV
    cv_bridge
    tf2_ros
)

add_executable(sc_locator src/sc_locator.cpp src/Scancontext.cpp)
ament_target_dependencies(sc_locator ${dependencies})

add_executable(sc_eva src/sc_eva.cpp src/Scancontext.cpp)
ament_target_dependencies(sc_eva ${dependencies})

target_link_libraries(sc_locator
  ${PCL_LIBRARIES}
  ${GTSAM_LIBRARIES}
  ${visualization_msgs_LIBRARIES}
  ${CERES_LIBRARIES}
)

target_link_libraries(sc_eva
  ${PCL_LIBRARIES}
  ${GTSAM_LIBRARIES}
  ${visualization_msgs_LIBRARIES}
  ${CERES_LIBRARIES}
)

install(TARGETS sc_locator DESTINATION lib/${PROJECT_NAME})
install(TARGETS sc_eva DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()



