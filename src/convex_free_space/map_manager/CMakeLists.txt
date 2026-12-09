# Own the ROG dependency and its ROS snapshot adapter in one explicit module.
set(BUNDLED_ROG_MAP_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/rog_map")
# Migrate build trees created before the directory reorganization.
if(DEFINED ROG_MAP_ROOT AND ROG_MAP_ROOT MATCHES "/third_party/rog_map$"
   AND NOT EXISTS "${ROG_MAP_ROOT}/include/rog_map/rog_map.h")
    set(ROG_MAP_ROOT "${BUNDLED_ROG_MAP_ROOT}" CACHE PATH "ROG-Map source" FORCE)
endif()
set(ROG_MAP_ROOT "${BUNDLED_ROG_MAP_ROOT}" CACHE PATH "ROG-Map source")
if(NOT EXISTS "${ROG_MAP_ROOT}/include/rog_map/rog_map.h")
    message(FATAL_ERROR "ROG_MAP_ROOT must contain include/rog_map/rog_map.h")
endif()

set(ROG_SOURCES
    ${ROG_MAP_ROOT}/src/rog_map/counter_map.cpp
    ${ROG_MAP_ROOT}/src/rog_map/esdf_map.cpp
    ${ROG_MAP_ROOT}/src/rog_map/inf_map.cpp
    ${ROG_MAP_ROOT}/src/rog_map/prob_map.cpp
    ${ROG_MAP_ROOT}/src/rog_map/rog_map.cpp
    ${ROG_MAP_ROOT}/src/rog_map/sliding_map.cpp
    ${ROG_MAP_ROOT}/src/map_manager/boundary_map.cpp
    ${ROG_MAP_ROOT}/include/rog_map/rog_map_core/raycaster.cpp
)
add_library(convex_rog_backend STATIC ${ROG_SOURCES})
target_include_directories(convex_rog_backend PUBLIC include)
target_include_directories(convex_rog_backend SYSTEM PUBLIC
    ${ROG_MAP_ROOT}/include ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
target_compile_definitions(convex_rog_backend PUBLIC
    USE_ROS1 ORIGIN_AT_CORNER FMT_HEADER_ONLY ROOT_DIR="${PROJECT_SOURCE_DIR}/")
target_compile_options(convex_rog_backend PRIVATE -w)
target_link_libraries(convex_rog_backend PUBLIC ${catkin_LIBRARIES} ${PCL_LIBRARIES} yaml-cpp)

add_executable(rog_snapshot_node src/rog_snapshot_node.cpp)
target_link_libraries(rog_snapshot_node PRIVATE convex_rog_backend)
add_dependencies(rog_snapshot_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
install(TARGETS rog_snapshot_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
