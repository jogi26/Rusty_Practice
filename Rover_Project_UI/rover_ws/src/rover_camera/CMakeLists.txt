# Thin wrapper so that `colcon build` runs Cargo and installs the program
# where `ros2 run` and launch files look for it.
cmake_minimum_required(VERSION 3.22)
project(rover_camera NONE)

find_package(ament_cmake REQUIRED)
find_program(CARGO cargo REQUIRED)

set(CARGO_OUT ${CMAKE_CURRENT_BINARY_DIR}/cargo)

add_custom_target(${PROJECT_NAME}_cargo ALL
  COMMAND ${CARGO} build --release --target-dir ${CARGO_OUT}
  # Cargo only reads .cargo/config.toml from the folder it runs in.
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  USES_TERMINAL
)

install(PROGRAMS ${CARGO_OUT}/release/${PROJECT_NAME} DESTINATION lib/${PROJECT_NAME})

ament_package()
