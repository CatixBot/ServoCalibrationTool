cmake_minimum_required(VERSION 3.15)

project(servo_calibration_tool)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(catix_messages REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

qt5_wrap_cpp(QT_MOC_HEADERS src/ServoCalibrationToolWindow.h)
qt5_wrap_ui(QT_UI_HEADERS src/servocalibrationtoolwindow.ui)

add_executable(servo_calibration_tool
  src/main.cpp
  src/ServoCalibrationTool.cpp
  src/ServoCalibrationToolWindow.cpp
  ${QT_MOC_HEADERS}
  ${QT_UI_HEADERS})
target_compile_features(servo_calibration_tool PRIVATE cxx_std_17)
target_include_directories(servo_calibration_tool PRIVATE src ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(servo_calibration_tool Qt5::Widgets)
ament_target_dependencies(servo_calibration_tool rclcpp std_msgs std_srvs catix_messages)

install(TARGETS servo_calibration_tool DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(calibration_window
    test/test_calibration_window.cpp
    src/ServoCalibrationTool.cpp
    src/ServoCalibrationToolWindow.cpp
    ${QT_MOC_HEADERS}
    ${QT_UI_HEADERS})
  target_include_directories(calibration_window PRIVATE src ${CMAKE_CURRENT_BINARY_DIR})
  target_compile_features(calibration_window PRIVATE cxx_std_17)
  target_link_libraries(calibration_window Qt5::Widgets)
  ament_target_dependencies(calibration_window rclcpp std_msgs std_srvs catix_messages)
  set_tests_properties(calibration_window PROPERTIES ENVIRONMENT
    "QT_QPA_PLATFORM=offscreen;ROS_DOMAIN_ID=214;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
endif()

ament_package()
