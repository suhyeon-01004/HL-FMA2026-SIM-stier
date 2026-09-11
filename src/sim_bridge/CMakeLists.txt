cmake_minimum_required(VERSION 3.8)
project(sim_bridge)
find_package(ament_cmake REQUIRED)
install(PROGRAMS sim_bridge_node.py DESTINATION lib/${PROJECT_NAME} RENAME sim_bridge_node)
install(FILES ../../config/runtime.yaml ../../config/vehicle.yaml ../../config/object_offsets.yaml
    DESTINATION share/${PROJECT_NAME}/config)
if(BUILD_TESTING)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    enable_testing()
    add_test(NAME sim_bridge_test COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/test/sim_bridge_test.py
        ${CMAKE_CURRENT_SOURCE_DIR}/sim_bridge_node.py)
endif()
ament_package()
