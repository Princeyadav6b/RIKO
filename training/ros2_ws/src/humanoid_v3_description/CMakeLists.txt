cmake_minimum_required(VERSION 3.16)
project(humanoid_v3_description NONE)
find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf launch rviz DESTINATION share/${PROJECT_NAME})
# mesh ek hi jagah rehti hai: humanoid_v3_training/robot/meshes
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../../../robot/meshes DESTINATION share/${PROJECT_NAME})
ament_package()
