cmake_minimum_required(VERSION 3.18)
project(speed_filter LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(hdmap_core CONFIG REQUIRED)

add_executable(speed_filter_node src/speed_filter_node.cpp)
target_compile_features(speed_filter_node PRIVATE cxx_std_17)
target_link_libraries(speed_filter_node hdmap::core)
ament_target_dependencies(speed_filter_node rclcpp interfaces std_msgs)

install(TARGETS speed_filter_node RUNTIME DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME speed_filter_test COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/speed_filter_test.py
    $<TARGET_FILE:speed_filter_node> ${CMAKE_CURRENT_SOURCE_DIR}/../../map/hdmap.bin)
  set_tests_properties(speed_filter_test PROPERTIES TIMEOUT 40)
endif()
ament_package()
