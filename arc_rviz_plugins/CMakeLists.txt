cmake_minimum_required(VERSION 3.8)
project(arc_rviz_plugins)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(compressed_depth_image_transport REQUIRED)
# Jazzy 4.0.x installs codec headers/libraries without CMake target exports.
find_path(COMPRESSED_DEPTH_INCLUDE_DIR
  NAMES compressed_depth_image_transport/codec.hpp compressed_depth_image_transport/codec.h
  HINTS "${compressed_depth_image_transport_DIR}/../../../include" REQUIRED)
find_library(COMPRESSED_DEPTH_LIBRARY compressed_depth_image_transport
  HINTS "${compressed_depth_image_transport_DIR}/../../../lib" REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(image_geometry REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_ogre_vendor REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(sensor_msgs REQUIRED)

if(TARGET Qt6::Widgets OR "$ENV{ROS_DISTRO}" STREQUAL "lyrical")
  find_package(Qt6 REQUIRED COMPONENTS Widgets)
  set(QT_PACKAGE Qt6)
  set(QT_WIDGETS_TARGET Qt6::Widgets)
  qt6_wrap_cpp(display_moc_files
    src/camera_info_display.h
    src/depth_view_display.h
    src/tf_trajectory_display.h
    src/transform_gizmo_display.h
    src/transform_gizmo_tool.h
  )
else()
  find_package(Qt5 REQUIRED COMPONENTS Widgets)
  set(QT_PACKAGE Qt5)
  set(QT_WIDGETS_TARGET Qt5::Widgets)
  qt5_wrap_cpp(display_moc_files
    src/camera_info_display.h
    src/depth_view_display.h
    src/tf_trajectory_display.h
    src/transform_gizmo_display.h
    src/transform_gizmo_tool.h
  )
endif()

get_filename_component(OGRE_INCLUDE_PARENT_DIR "${OGRE_INCLUDE_DIRS}" DIRECTORY)

add_library(${PROJECT_NAME}_display_plugins SHARED
  src/camera_info_display.cpp
  src/depth_view_display.cpp
  src/tf_trajectory_display.cpp
  src/transform_gizmo_visual.cpp
  src/transform_gizmo_display.cpp
  src/transform_gizmo_tool.cpp
  ${display_moc_files}
)
target_include_directories(${PROJECT_NAME}_display_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  ${OGRE_INCLUDE_DIRS}
  ${OGRE_INCLUDE_PARENT_DIR}
)
target_link_libraries(${PROJECT_NAME}_display_plugins PUBLIC
  ${QT_WIDGETS_TARGET}
  cv_bridge::cv_bridge
  ${geometry_msgs_TARGETS}
  image_geometry::image_geometry
  pluginlib::pluginlib
  rclcpp::rclcpp
  rviz_common::rviz_common
  rviz_ogre_vendor::OgreMain
  rviz_rendering::rviz_rendering
  ${sensor_msgs_TARGETS}
)

pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

install(TARGETS ${PROJECT_NAME}_display_plugins
  EXPORT ${PROJECT_NAME}_display_plugins
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY src/ DESTINATION include/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.h"
)
install(DIRECTORY icons
  DESTINATION share/${PROJECT_NAME}
)
ament_export_targets(${PROJECT_NAME}_display_plugins HAS_LIBRARY_TARGET)
ament_export_dependencies(cv_bridge geometry_msgs image_geometry pluginlib rclcpp rviz_common rviz_ogre_vendor rviz_rendering sensor_msgs ${QT_PACKAGE})

add_library(depth_view_processor STATIC src/depth_view_processor.cpp)
set_target_properties(depth_view_processor PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(depth_view_processor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  ${OpenCV_INCLUDE_DIRS} ${COMPRESSED_DEPTH_INCLUDE_DIR})
target_link_libraries(depth_view_processor PUBLIC
  ${OpenCV_LIBS}
  ${sensor_msgs_TARGETS}
  cv_bridge::cv_bridge
  image_geometry::image_geometry)

target_link_libraries(${PROJECT_NAME}_display_plugins PRIVATE depth_view_processor transform_gizmo_core)

add_library(transform_gizmo_core STATIC src/transform_gizmo_core.cpp)
set_target_properties(transform_gizmo_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(transform_gizmo_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  add_executable(depth_view_benchmark test/depth_view_benchmark.cpp)
  target_link_libraries(depth_view_benchmark depth_view_processor)
  ament_add_gtest(depth_view_processor_test test/depth_view_processor_test.cpp)
  target_link_libraries(depth_view_processor_test depth_view_processor ${COMPRESSED_DEPTH_LIBRARY})
  ament_add_gtest(transform_gizmo_core_test test/transform_gizmo_core_test.cpp)
  target_link_libraries(transform_gizmo_core_test transform_gizmo_core)
  ament_add_gtest(transform_gizmo_integration_test test/transform_gizmo_integration_test.cpp TIMEOUT 90)
  target_include_directories(transform_gizmo_integration_test PRIVATE ${OGRE_INCLUDE_DIRS} ${OGRE_INCLUDE_PARENT_DIR})
  target_link_libraries(transform_gizmo_integration_test
    ${PROJECT_NAME}_display_plugins
    rclcpp::rclcpp
    rviz_common::rviz_common
    rviz_rendering::rviz_rendering
    ${QT_WIDGETS_TARGET}
    rviz_ogre_vendor::OgreMain
    ${geometry_msgs_TARGETS})
  ament_add_gtest(depth_view_integration_test test/depth_view_integration_test.cpp TIMEOUT 90)
  target_include_directories(depth_view_integration_test PRIVATE ${COMPRESSED_DEPTH_INCLUDE_DIR} ${OGRE_INCLUDE_DIRS} ${OGRE_INCLUDE_PARENT_DIR})
  target_link_libraries(depth_view_integration_test
    rclcpp::rclcpp
    rviz_common::rviz_common
    rviz_rendering::rviz_rendering
    ${QT_WIDGETS_TARGET}
    rviz_ogre_vendor::OgreMain
    depth_view_processor
    ${COMPRESSED_DEPTH_LIBRARY})
endif()
ament_package()
