cmake_minimum_required(VERSION 3.14)
project(adaptive_dwa_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config worlds maps urdf rviz
  DESTINATION share/${PROJECT_NAME}
)

# Explicit permissions: colcon --symlink-install links to the source file, so an
# install rule that only sets the executable bit on the copy is not enough.
set(_helper_scripts
  scripts/odom_tf_broadcaster.py
  scripts/moving_obstacle.py
  scripts/initial_pose_publisher.py
  scripts/clock_filter.py
)
install(PROGRAMS ${_helper_scripts}
  DESTINATION lib/${PROJECT_NAME}
  PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE
              GROUP_READ GROUP_EXECUTE
              WORLD_READ WORLD_EXECUTE
)

ament_package()
