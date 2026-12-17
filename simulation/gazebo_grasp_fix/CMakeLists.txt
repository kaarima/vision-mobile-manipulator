cmake_minimum_required(VERSION 3.8)
project(gazebo_grasp_fix)

find_package(ament_cmake REQUIRED)
find_package(gazebo REQUIRED)

add_library(gazebo_grasp_fix SHARED src/grasp_fix.cpp)
target_include_directories(gazebo_grasp_fix PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_directories(gazebo_grasp_fix PRIVATE ${GAZEBO_LIBRARY_DIRS})
target_link_libraries(gazebo_grasp_fix ${GAZEBO_LIBRARIES})

install(TARGETS gazebo_grasp_fix DESTINATION lib)
install(FILES package.xml DESTINATION share/${PROJECT_NAME})
ament_package()
