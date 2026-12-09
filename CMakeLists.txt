cmake_minimum_required(VERSION 3.16)
project(difec_ron)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(mrs_msgs REQUIRED)
find_package(mrs_lib REQUIRED)

add_executable(formation_control
  src/formation_config.cpp
  src/formation_control.cpp
  src/formation_visualization.cpp)
target_compile_features(formation_control PRIVATE cxx_std_17)
target_link_libraries(formation_control Eigen3::Eigen)
ament_target_dependencies(formation_control rclcpp tf2_eigen tf2_ros visualization_msgs mrs_msgs mrs_lib)

install(TARGETS formation_control DESTINATION lib/${PROJECT_NAME})
install(FILES config/formation.csv DESTINATION share/${PROJECT_NAME}/config)
install(PROGRAMS scripts/rviz_formation_tf.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config/mrs_simulation DESTINATION share/${PROJECT_NAME}/config)
install(FILES launch/formation_control.launch.py launch/mrs_simulation.launch.py
  launch/formation_view.launch.py
  DESTINATION share/${PROJECT_NAME}/launch)
ament_package()
