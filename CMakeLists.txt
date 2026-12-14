cmake_minimum_required(VERSION 3.15)

project(servo_calibration_tool)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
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
ament_target_dependencies(servo_calibration_tool rclcpp std_msgs catix_messages)

install(TARGETS servo_calibration_tool DESTINATION lib/${PROJECT_NAME})
ament_package()
