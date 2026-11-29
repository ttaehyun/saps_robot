cmake_minimum_required(VERSION 3.8)
project(vl53l8cx_ft232h C CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -O2)
endif()

find_package(ament_cmake REQUIRED)

include_directories(include)

# Build shared library libvl53l8cx_py.so from ST ULD API + Python ctypes wrapper
add_library(vl53l8cx_py SHARED
  c_src/vl53l8cx_wrapper.c
  c_src/vl53l8cx_api.c
)

target_include_directories(vl53l8cx_py PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Keep freshly built .so inside scripts/ as well for direct execution compatibility
add_custom_command(TARGET vl53l8cx_py POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:vl53l8cx_py> ${CMAKE_CURRENT_SOURCE_DIR}/scripts/libvl53l8cx_py.so
)

install(TARGETS vl53l8cx_py
  LIBRARY DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/vl53l8cx_ft232h.py
  scripts/vl53l8cx_node.py
  scripts/test_ft232h_ranging.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
