cmake_minimum_required(VERSION 3.10)
project(convex_free_space)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
    roscpp sensor_msgs nav_msgs std_msgs std_srvs visualization_msgs
    pcl_ros pcl_conversions geometry_msgs message_generation message_filters tf2_ros rosbag
)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(yaml-cpp REQUIRED)

add_message_files(FILES StaticGrid.msg)
generate_messages(DEPENDENCIES std_msgs geometry_msgs)
catkin_package(
    INCLUDE_DIRS include
    LIBRARIES convex_cover
    CATKIN_DEPENDS roscpp sensor_msgs nav_msgs std_msgs std_srvs
                   visualization_msgs geometry_msgs message_runtime
)

# FIRI is a header-only module under include/firi, with its upstream license.
add_library(convex_firi INTERFACE)
target_include_directories(convex_firi INTERFACE include ${EIGEN3_INCLUDE_DIRS})

# No ROS dependency: voxel geometry, sampling, inflation, and union accounting.
add_library(convex_cover
    src/core/cover.cpp
    src/core/boundary_certificate.cpp
    src/core/region_shortcut.cpp
    src/core/geometry.cpp
    src/core/profile.cpp
    src/core/seed_sampler.cpp
    src/core/region_inflation.cpp
    src/core/halfspace_geometry.cpp
    src/core/coverage_tracker.cpp
)
target_link_libraries(convex_cover PUBLIC convex_firi)

set(COVER_ROS_SOURCES
    src/nodes/convex_cover_main.cpp
    src/ros/cover_node.cpp
    src/ros/cover_metrics.cpp
    src/ros/cover_visualization.cpp
)
function(configure_cover_ros_node target)
    target_include_directories(${target} PRIVATE ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
    target_link_libraries(${target} PRIVATE convex_cover ${catkin_LIBRARIES} ${PCL_LIBRARIES})
    add_dependencies(${target} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
endfunction()

add_executable(convex_cover_node ${COVER_ROS_SOURCES})
configure_cover_ros_node(convex_cover_node)

add_executable(kr_map_node src/nodes/kr_map_node.cpp)
target_include_directories(kr_map_node PRIVATE ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
target_include_directories(kr_map_node SYSTEM PRIVATE third_party/kr_param_map/include)
target_compile_options(kr_map_node PRIVATE -Wno-unused-parameter -Wno-sign-compare)
target_link_libraries(kr_map_node PRIVATE ${catkin_LIBRARIES} ${PCL_LIBRARIES})
add_dependencies(kr_map_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

option(BUILD_ROG_ADAPTER "Build ROG mapping and legacy ROG input adapters" ON)
if(BUILD_ROG_ADAPTER)
    add_subdirectory(map_manager)
    add_executable(convex_cover_rog_node ${COVER_ROS_SOURCES})
    configure_cover_ros_node(convex_cover_rog_node)
    target_compile_definitions(convex_cover_rog_node PRIVATE CONVEX_ENABLE_ROG)
    target_link_libraries(convex_cover_rog_node PRIVATE convex_rog_backend)
    install(TARGETS convex_cover_rog_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
endif()

add_executable(cover_replay src/nodes/cover_replay.cpp)
target_include_directories(cover_replay PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(cover_replay PRIVATE convex_cover ${catkin_LIBRARIES})
add_dependencies(cover_replay ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(cover_self_test tests/cover_self_test.cpp)
target_link_libraries(cover_self_test PRIVATE convex_cover)
add_executable(cover_fingerprint tests/cover_fingerprint.cpp)
target_link_libraries(cover_fingerprint PRIVATE convex_cover)
if(CATKIN_ENABLE_TESTING)
    add_test(NAME cover_self_test COMMAND cover_self_test)
    add_test(NAME cover_fingerprint
             COMMAND ${CMAKE_COMMAND}
                     -DEXECUTABLE=$<TARGET_FILE:cover_fingerprint>
                     -DEXPECTED=${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/cover_fingerprint.txt
                     -DOUTPUT=${CMAKE_CURRENT_BINARY_DIR}/cover_fingerprint.actual.txt
                     -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/check_fingerprint.cmake)
endif()

install(TARGETS convex_cover kr_map_node convex_cover_node cover_replay
        ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/ DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION})
install(DIRECTORY config launch rviz DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
