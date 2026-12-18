# Build only the mono8 CUDA kernels. Keep the ROS process on its native OpenCV ABI.
find_package(CUDAToolkit REQUIRED)
set(flow "${CMAKE_CURRENT_LIST_DIR}")
set(tracker "${BACKEND}/vins/src/featureTracker")
set(generated "${CMAKE_CURRENT_BINARY_DIR}/mono_cuda.cpp")
list(REMOVE_ITEM sources "${tracker}/feature_tracker.cpp")
add_custom_command(OUTPUT "${generated}"
  COMMAND patch --batch -o "${generated}" "${tracker}/feature_tracker.cpp" "${flow}/mono.patch"
  DEPENDS "${tracker}/feature_tracker.cpp" "${flow}/mono.patch" VERBATIM)
set(obj "${CMAKE_CURRENT_BINARY_DIR}/cuda_flow.o")
add_custom_command(OUTPUT "${obj}"
  COMMAND "${CUDAToolkit_NVCC_EXECUTABLE}" -arch=native -O3 -std=c++17 -Xcompiler=-fPIC
          "-I${VIO_CUDA_SRC}" "-I${VIO_CUDA_SRC}/opencv-4.13.0/modules/core/include"
          "-I${VIO_CUDA_SRC}/opencv_contrib-4.13.0/modules/cudev/include"
          "-I${OpenCV_INCLUDE_DIRS}" -c "${flow}/cuda_flow.cu" -o "${obj}"
  DEPENDS "${flow}/cuda_flow.cu" "${flow}/cuda_flow.hpp"
          "${VIO_CUDA_SRC}/lk.inc" "${VIO_CUDA_SRC}/down.inc" VERBATIM)
list(APPEND sources "${generated}" "${obj}")
include_directories("${tracker}" "${flow}")
list(APPEND OpenCV_LIBS CUDA::cudart)
