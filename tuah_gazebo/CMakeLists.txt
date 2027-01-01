cmake_minimum_required(VERSION 3.10)
project(tuah_gazebo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(DIRECTORY worlds/
  DESTINATION share/${PROJECT_NAME}/worlds/)

install(DIRECTORY models/
  DESTINATION share/${PROJECT_NAME}/models/)

install(PROGRAMS scripts/gps_to_odom.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config maps
  DESTINATION share/${PROJECT_NAME})
 
ament_package()
