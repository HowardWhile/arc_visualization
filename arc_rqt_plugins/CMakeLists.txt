cmake_minimum_required(VERSION 3.8)
project(arc_rqt_plugins)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Werror=conversion -Werror=unused-but-set-variable -Werror=return-type -Werror=shadow)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(compressed_depth_image_transport REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rqt_gui_cpp REQUIRED)

if(TARGET Qt6::Widgets OR "$ENV{ROS_DISTRO}" STREQUAL "lyrical")
  find_package(Qt6 REQUIRED COMPONENTS Widgets)
  set(QT_GUI_TARGET Qt6::Gui)
  set(QT_WIDGETS_TARGET Qt6::Widgets)
  set(QT_TEST_PACKAGE Qt6)
  set(QT_TEST_TARGET Qt6::Test)
else()
  find_package(Qt5 REQUIRED COMPONENTS Widgets)
  set(QT_GUI_TARGET Qt5::Gui)
  set(QT_WIDGETS_TARGET Qt5::Widgets)
  set(QT_TEST_PACKAGE Qt5)
  set(QT_TEST_TARGET Qt5::Test)
endif()

find_path(COMPRESSED_DEPTH_INCLUDE_DIR
  NAMES compressed_depth_image_transport/codec.hpp compressed_depth_image_transport/codec.h
  HINTS "${compressed_depth_image_transport_DIR}/../../../include" REQUIRED)
find_library(COMPRESSED_DEPTH_LIBRARY compressed_depth_image_transport
  HINTS "${compressed_depth_image_transport_DIR}/../../../lib" REQUIRED)

add_library(image_processor src/lib/image_processor.cpp)
set_target_properties(image_processor PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(image_processor PUBLIC src src/lib ${OpenCV_INCLUDE_DIRS} ${COMPRESSED_DEPTH_INCLUDE_DIR})
target_link_libraries(image_processor
  ${QT_GUI_TARGET}
  ${OpenCV_LIBS}
  ${COMPRESSED_DEPTH_LIBRARY}
  cv_bridge::cv_bridge
  ${sensor_msgs_TARGETS})

add_library(arc_image_view_plugin SHARED
  src/arc_image_view_node.cpp
  src/lib/arc_image_view/benchmark_overlay.cpp
  src/lib/arc_image_view/frame_pipeline.cpp
  src/lib/arc_image_view/image_canvas.cpp
  src/lib/arc_image_view/image_subscriber.cpp
  src/lib/arc_image_view/legend_widget.cpp)
target_link_libraries(arc_image_view_plugin
  image_processor
  ${QT_WIDGETS_TARGET}
  pluginlib::pluginlib
  rclcpp::rclcpp
  rqt_gui_cpp::rqt_gui_cpp
  ${sensor_msgs_TARGETS})

pluginlib_export_plugin_description_file(rqt_gui plugin.xml)
install(TARGETS arc_image_view_plugin LIBRARY DESTINATION lib)
install(PROGRAMS scripts/arc_image_view DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(${QT_TEST_PACKAGE} REQUIRED COMPONENTS Test)
  ament_add_gtest(image_processor_test test/image_processor_test.cpp)
  target_link_libraries(image_processor_test image_processor)
  ament_add_gtest(image_view_integration_test test/image_view_integration_test.cpp TIMEOUT 90)
  set_target_properties(image_view_integration_test PROPERTIES AUTOMOC ON)
  target_link_libraries(image_view_integration_test
    arc_image_view_plugin
    image_processor
    ${QT_WIDGETS_TARGET}
    ${QT_TEST_TARGET}
    rclcpp::rclcpp
    rqt_gui_cpp::rqt_gui_cpp
    ${sensor_msgs_TARGETS}
    cv_bridge::cv_bridge)
  set_tests_properties(image_view_integration_test PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen;ROS_LOG_DIR=/tmp/arc_image_ros_logs")
endif()

ament_package()
