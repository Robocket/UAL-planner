cmake_minimum_required(VERSION 3.8)
project(pointcloud_voxels)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
find_package(pybind11 REQUIRED)
ament_python_install_package(${PROJECT_NAME})

pybind11_add_module(_ego_native
  native/ego_bindings.cpp
  vendor/ego_planner/src/bspline_optimizer.cpp
  vendor/ego_planner/src/uniform_bspline.cpp
)
target_compile_features(_ego_native PRIVATE cxx_std_17)
target_compile_options(_ego_native PRIVATE -O2)
target_include_directories(_ego_native PRIVATE
  native/include vendor/ego_planner/include)
target_link_libraries(_ego_native PRIVATE Eigen3::Eigen)
# ament's symlink package directory also contains the compiled extension.
install(TARGETS _ego_native LIBRARY DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}")
install(FILES vendor/ego_planner/LICENSE vendor/ego_planner/NOTICE.md
  DESTINATION share/${PROJECT_NAME}/ego_planner)

install(PROGRAMS
  scripts/mask_voxels_node
  scripts/path_planner_node
  DESTINATION lib/${PROJECT_NAME}
)

# Package-owned launch files; shared device profiles and RViz assets stay at root.
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
foreach(asset_dir config rviz)
  install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../${asset_dir}/"
    DESTINATION share/${PROJECT_NAME}/${asset_dir}
    PATTERN "__pycache__" EXCLUDE
  )
endforeach()

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_voxel_core ../../tests/test_pointcloud_voxels.py)
  ament_add_pytest_test(test_detector_core ../../tests/test_detector_core.py)
  ament_add_pytest_test(test_voxel_transport ../../tests/test_voxel_transport.py)
  ament_add_pytest_test(test_world_voxels ../../tests/test_world_voxels.py)
  ament_add_pytest_test(test_planning ../../tests/test_planning.py)
  ament_add_pytest_test(test_ego_planning ../../tests/test_ego_planning.py)
  ament_add_pytest_test(test_pointcloud_bbox ../../tests/test_pointcloud_bbox.py)
  ament_add_pytest_test(test_voxel_ros ../../tests/test_ros_voxel_node.py
    TIMEOUT 90
    ENV UAL_RUN_ROS_TESTS=1 ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  )
  ament_add_pytest_test(test_ros_path_planner ../../tests/test_ros_path_planner.py
    TIMEOUT 90
    ENV UAL_RUN_ROS_TESTS=1 ROS_DOMAIN_ID=75 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  )
endif()

ament_package()
