cmake_minimum_required(VERSION 3.8)
project(courier_description)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Generate both assets from one layout on every build.
add_custom_target(warehouse_assets ALL
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_world.py
          --output-dir ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "Generating warehouse world, occupancy map and stations"
  VERBATIM
)

install(
  DIRECTORY urdf config launch worlds rviz maps behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/save_exploration_map.py
  scripts/follow_route.py
  scripts/test_blocked_route.py
  scripts/demo_obstacle.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(generated_map
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_generated_map.py
  )
  ament_add_test(delivery_results
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_delivery_results.py
  )
endif()

ament_package()
