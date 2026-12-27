# PC build of the Rev B firmware: both firmwares' portable cores, their tests
# and the workcell simulator. The boards are built in STM32CubeIDE (see
# cell-firmware/port/stm32h7/README.md and joint-firmware/port/stm32g4/README.md).
cmake_minimum_required(VERSION 3.16)
project(protean8_revb CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic -Werror)

add_library(joint_core STATIC
  joint-firmware/core/joint_drive.cpp
  joint-firmware/core/params.cpp
  joint-firmware/core/biss.cpp
  joint-firmware/core/drv8353.cpp
)
target_include_directories(joint_core PUBLIC joint-firmware/core common)

add_library(cell_core STATIC
  cell-firmware/core/arm_controller.cpp
  cell-firmware/core/joint_can_drives.cpp
  cell-firmware/core/protocol.cpp
)
target_include_directories(cell_core PUBLIC cell-firmware/core common)

add_executable(joint_tests joint-firmware/tests/test_joint.cpp)
target_link_libraries(joint_tests joint_core)

add_executable(cell_tests cell-firmware/tests/test_cell.cpp)
target_link_libraries(cell_tests cell_core joint_core)

add_executable(cell_sim sim/cell_sim.cpp)
target_link_libraries(cell_sim cell_core joint_core)

add_executable(j2_bench sim/j2_bench.cpp)
target_link_libraries(j2_bench joint_core)

enable_testing()
add_test(NAME joint_tests COMMAND joint_tests)
add_test(NAME cell_tests COMMAND cell_tests)
