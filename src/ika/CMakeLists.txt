cmake_minimum_required(VERSION 3.8)
project(ika)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(gazebo_ros REQUIRED)

# =========================
# INSTALL KISMI (ÖNEMLİ)
# =========================

# launch dosyaları
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# urdf / description
install(
  DIRECTORY description
  DESTINATION share/${PROJECT_NAME}
)

# world ve modeller (ileride lazım olacak)
install(
  DIRECTORY worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY models
  DESTINATION share/${PROJECT_NAME}
)

# config dosyaları (SLAM ve Nav2 parametreleri için)
install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)
# =========================

install(
  DIRECTORY rviz
  DESTINATION share/${PROJECT_NAME}
)

# Occupancy maps for map_server (race localization)
install(
  DIRECTORY maps
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  src/kup_hareket.py
  src/safe_stop_node.py
  src/stop_sign_node.py
  src/lifecycle_starter_node.py
  src/proximity_guard_node.py
  src/opponent_scan_node.py
  src/race_manager_node.py
  src/kamera_mesafe.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

