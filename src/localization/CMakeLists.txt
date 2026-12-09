cmake_minimum_required(VERSION 3.8)
project(localization)

find_package(ament_cmake REQUIRED)

install(FILES config/bridge.yaml DESTINATION share/${PROJECT_NAME}/config)
install(PROGRAMS scripts/gz_pose_tf.py DESTINATION lib/${PROJECT_NAME})

ament_package()
