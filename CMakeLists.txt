cmake_minimum_required(VERSION 3.16)
project(orb_slam3_fw LANGUAGES C CXX)
# A plain `colcon build` sets no CMAKE_BUILD_TYPE, which builds tracking / local mapping at -O0
# (~100x slower: slam_job ran at ~1 Hz). Default to Release; pass -DCMAKE_BUILD_TYPE=Debug to override.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(fw REQUIRED)
# essential dependencies 
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs)
find_package(tf2_msgs REQUIRED)
find_package(mcap_vendor REQUIRED)  # euroc_mcap_driver reads .mcap files
find_package(Eigen3 REQUIRED)

# libs/nls: sparse non-linear least squares (Levenberg-Marquardt + Schur complement), Eigen only and fw-free.
# Linked into the blocks (ba_solver); PIC because the blocks are a shared library.
add_library(nls STATIC libs/nls/problem.cpp)
target_include_directories(nls PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(nls PUBLIC Eigen3::Eigen)
set_target_properties(nls PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE)
  target_compile_options(nls PRIVATE -O2)
endif()
#   build/orb_slam3_fw/nls_test   libs/nls on synthetic problems (SE3 update, curve fit, BA Schur vs plain, Huber,
#                                 solve() in steps)
add_executable(nls_test tests/nls/nls_test.cpp)
target_link_libraries(nls_test nls)
if(BUILD_TESTING)
  add_test(NAME nls_test COMMAND nls_test)
endif()

# Builds every block under drivers/, algorithms/, types/, params/ and filesystem/plugins/ and writes the package's manifest.
# Blocks using ROS 2 message types: fw_add_blocks(LIBRARIES fw::ros ${sensor_msgs_TARGETS}) after
# find_package(sensor_msgs REQUIRED). _TARGETS brings the headers too; _LIBRARIES does not.
fw_add_blocks(LIBRARIES
  nls
  fw::ros
  fw::image
  Eigen3::Eigen
  ${orb_msgs_target}
  ${std_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${tf2_msgs_TARGETS}
  mcap_vendor::mcap
  opencv_imgcodecs
)

# fw_add_blocks globs every .cpp under algorithms/, hidden folders too: leave those out (e.g. a kept
# reference implementation such as algorithms/orb_matcher/.reference, whose tests have their own main()).
get_target_property(FW_BLOCK_SOURCES ${FW_BLOCKS_TARGET} SOURCES)
list(FILTER FW_BLOCK_SOURCES EXCLUDE REGEX "/\\.[^/]+/")
set_property(TARGET ${FW_BLOCKS_TARGET} PROPERTY SOURCES ${FW_BLOCK_SOURCES})

# orb_matcher's hot loops (Hamming, sub-pixel sampling) are ~40x slower unoptimized; a plain
# `colcon build` sets no CMAKE_BUILD_TYPE, so optimize its sources in that case.
if(NOT CMAKE_BUILD_TYPE)
  file(GLOB_RECURSE ORB_MATCHER_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/algorithms/orb_matcher/*.cpp)
  list(FILTER ORB_MATCHER_SOURCES EXCLUDE REGEX "/\\.[^/]+/")
  set_source_files_properties(${ORB_MATCHER_SOURCES} PROPERTIES COMPILE_OPTIONS "-O2")
endif()

# orb_matcher library (algorithms/orb_matcher without the block) for its tests (not installed):
#   build/orb_slam3_fw/orb_matcher_kb8_test        KB8 model, rig, calib::StereoImuRig -> rig (radtan fit)
#   build/orb_slam3_fw/orb_matcher_epipolar_test   matcher on synthetic scenes vs ORB-SLAM3 fisheye [--trials N]
#   build/orb_slam3_fw/orb_matcher_subpixel_test   sub-pixel refinement on rendered planes [--trials N]
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
add_library(orb_matcher_core STATIC
  types/camera/kannala_brandt.cpp types/camera/stereo_rig.cpp types/camera/rig_from_calib.cpp
  algorithms/orb_matcher/stereo_matcher.cpp
  algorithms/orb_matcher/core/bearing.cpp algorithms/orb_matcher/core/subpixel.cpp)
target_include_directories(orb_matcher_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(orb_matcher_core PUBLIC Eigen3::Eigen opencv_core fw::core)
if(NOT CMAKE_BUILD_TYPE)
  target_compile_options(orb_matcher_core PUBLIC -O2)   # the tests measure time
endif()
foreach(t kb8 epipolar subpixel)
  set(src ${t}_test)
  if(t STREQUAL "epipolar" OR t STREQUAL "subpixel")
    set(src ${t}_synth_test)
  endif()
  add_executable(orb_matcher_${t}_test tests/orb_matcher/${src}.cpp)
  target_link_libraries(orb_matcher_${t}_test orb_matcher_core opencv_imgproc)
endforeach()
if(BUILD_TESTING)
  add_test(NAME orb_matcher_kb8_test COMMAND orb_matcher_kb8_test)
  add_test(NAME orb_matcher_epipolar_test COMMAND orb_matcher_epipolar_test --trials 50)
  add_test(NAME orb_matcher_subpixel_test COMMAND orb_matcher_subpixel_test --trials 10)
endif()

# ORB vocabulary (the orb_vocabulary:// plugin): orb_vocabulary/ORBvoc.bin is not in git; it is extracted from
# ORBvoc.bin.tar.gz when missing. tools/orb_vocabulary made that file from ORB-SLAM3's ORBvoc.txt (the tool is not
# installed: build/orb_slam3_fw/orb_vocabulary TEXT BINARY).
set(ORB_VOCABULARY_DIR ${CMAKE_CURRENT_SOURCE_DIR}/orb_vocabulary)
set(ORB_VOCABULARY_BIN ${ORB_VOCABULARY_DIR}/ORBvoc.bin)
if(NOT EXISTS ${ORB_VOCABULARY_BIN} AND EXISTS ${ORB_VOCABULARY_BIN}.tar.gz)
  message(STATUS "extracting ${ORB_VOCABULARY_BIN}")
  execute_process(COMMAND ${CMAKE_COMMAND} -E tar xzf ${ORB_VOCABULARY_BIN}.tar.gz
                  WORKING_DIRECTORY ${ORB_VOCABULARY_DIR} RESULT_VARIABLE voc_result)
  if(NOT voc_result EQUAL 0)
    message(FATAL_ERROR "cannot extract ${ORB_VOCABULARY_BIN}.tar.gz")
  endif()
endif()
# Installed with the package: a graph of another project that places this package's SLAM sub-graph reads
# orb_vocabulary://ORBvoc.bin from share/orb_slam3_fw/orb_vocabulary/ (fw: an installed sub-graph's files are its
# package's, after the placing project's runtime folder)
install(FILES ${ORB_VOCABULARY_BIN} DESTINATION share/${PROJECT_NAME}/orb_vocabulary)
add_executable(orb_vocabulary tools/orb_vocabulary/orb_vocabulary.cpp types/map/vocabulary.cpp)
target_include_directories(orb_vocabulary PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(orb_vocabulary opencv_core fw::core)

# types/ tests (not installed): build/orb_slam3_fw/types_<name>_test
#   so3             types/geometry/so3.hpp: exp/log vs AngleAxis, Jacobians vs numerical, ORB-SLAM3 formulas
#   preintegration  types/imu/preintegrated + imu_preintegration's interval vs tests/fixtures/orb_slam3/preintegration
#   vocabulary      types/map/vocabulary vs tests/fixtures/orb_slam3/bow (DBoW2 on ORBvoc)
#   se3             types/geometry/se3.hpp vs Eigen (Sophus's operations)
#   atlas           types/map/atlas_ops on synthetic keyframes (covisibility, spanning tree, culling, replace)
#   tracking_frame  types/tracking: Frame from a stereo message, poses, the tracking types' registration
set(types_so3_test_SOURCES)
set(types_se3_test_SOURCES)
set(types_atlas_test_SOURCES types/map/atlas_ops.cpp types/map/bow_index.cpp types/map/vocabulary.cpp
    types/imu/preintegrated.cpp types/camera/kannala_brandt.cpp types/camera/stereo_rig.cpp)
set(types_tracking_frame_test_SOURCES types/tracking/frame.cpp types/map/vocabulary.cpp types/imu/preintegrated.cpp)
set(types_preintegration_test_SOURCES types/imu/preintegrated.cpp)
set(types_vocabulary_test_SOURCES types/map/vocabulary.cpp)
foreach(t so3 se3 preintegration vocabulary atlas tracking_frame)
  add_executable(types_${t}_test tests/types/${t}_test.cpp ${types_${t}_test_SOURCES})
  target_include_directories(types_${t}_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_compile_definitions(types_${t}_test PRIVATE ORB_SLAM3_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/orb_slam3"
                                                     ORB_VOCABULARY_BIN="${ORB_VOCABULARY_BIN}")
  target_link_libraries(types_${t}_test Eigen3::Eigen opencv_core fw::core)
  if(BUILD_TESTING)
    add_test(NAME types_${t}_test COMMAND types_${t}_test)
  endif()
endforeach()

# orb_tracking tests (not installed): build/orb_slam3_fw/orb_tracking_<name>_test
#   pose_optimizer  shared/pose_optimizer vs tests/fixtures/orb_slam3/pose_optimization (Optimizer::PoseOptimization)
set(ORB_TRACKING_TEST_TYPES types/tracking/frame.cpp types/map/vocabulary.cpp types/imu/preintegrated.cpp
    types/camera/kannala_brandt.cpp types/camera/stereo_rig.cpp)
#   search_by_bow   shared/search_by_bow and rotation_histogram on hand-made keyframe / frame pairs
#   pose_inertial   track_local_map/pose_inertial_optimizer vs tests/fixtures/orb_slam3/pose_inertial
#   mlpnp           relocalize/mlpnp_solver vs tests/fixtures/orb_slam3/mlpnp
#   odom            shared/odom: the continuous odom frame through rigid and non-rigid map changes
#   stereo_initialization  the leaf: when the map starts (init_min_accel, at rest and moving) and what it reports
set(orb_tracking_pose_optimizer_test_SOURCES algorithms/orb_tracking/shared/pose_optimizer.cpp)
set(orb_tracking_search_by_bow_test_SOURCES algorithms/orb_tracking/shared/search_by_bow.cpp)
set(orb_tracking_pose_inertial_test_SOURCES algorithms/orb_tracking/track_local_map/pose_inertial_optimizer.cpp)
set(orb_tracking_mlpnp_test_SOURCES algorithms/orb_tracking/relocalize/mlpnp_solver.cpp)
set(orb_tracking_odom_test_SOURCES algorithms/orb_tracking/shared/odom.cpp
    algorithms/orb_tracking/shared/pose_optimizer.cpp)
set(orb_tracking_stereo_initialization_test_SOURCES algorithms/orb_tracking/shared/tracking_ops.cpp
    types/tracking/atlas_edits.cpp types/map/atlas_ops.cpp types/map/bow_index.cpp)
foreach(t pose_optimizer search_by_bow pose_inertial mlpnp odom stereo_initialization)
  add_executable(orb_tracking_${t}_test tests/orb_tracking/${t}_test.cpp ${orb_tracking_${t}_test_SOURCES}
                 ${ORB_TRACKING_TEST_TYPES})
  target_include_directories(orb_tracking_${t}_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_compile_definitions(orb_tracking_${t}_test PRIVATE
                             ORB_SLAM3_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/orb_slam3"
                             ORB_VOCABULARY_BIN="${ORB_VOCABULARY_BIN}")
  target_link_libraries(orb_tracking_${t}_test Eigen3::Eigen opencv_core fw::core)
  if(BUILD_TESTING)
    add_test(NAME orb_tracking_${t}_test COMMAND orb_tracking_${t}_test)
  endif()
endforeach()

# orb_local_mapping tests (not installed): build/orb_slam3_fw/orb_local_mapping_<name>_test
#   map_point_culling  map_point_culling/culling on synthetic points (bookkeeping)
#   new_map_points     create_new_map_points/triangulation vs tests/fixtures/orb_slam3/new_map_points
#   fuse               search_in_neighbors/fuse vs tests/fixtures/orb_slam3/fuse
#   keyframe_culling   keyframe_culling/culling on synthetic keyframes (bookkeeping)
#   local_ba           local_bundle_adjustment/local_ba + ba_solver's local kind vs tests/fixtures/orb_slam3/local_ba
#   imu_init           initialize_imu/imu_init + ba_solver's inertial kinds vs tests/fixtures/orb_slam3/imu_init
#   local_inertial_ba  local_bundle_adjustment/local_ba + ba_solver's local_inertial kind vs
#                      tests/fixtures/orb_slam3/local_inertial_ba
set(ORB_LOCAL_MAPPING_TEST_TYPES types/map/atlas_ops.cpp types/map/bow_index.cpp types/map/vocabulary.cpp
    types/imu/preintegrated.cpp types/camera/kannala_brandt.cpp types/camera/stereo_rig.cpp)
set(orb_local_mapping_map_point_culling_test_SOURCES algorithms/orb_local_mapping/map_point_culling/culling.cpp)
set(orb_local_mapping_new_map_points_test_SOURCES algorithms/orb_local_mapping/create_new_map_points/triangulation.cpp)
set(orb_local_mapping_fuse_test_SOURCES algorithms/orb_local_mapping/search_in_neighbors/fuse.cpp)
set(orb_local_mapping_keyframe_culling_test_SOURCES algorithms/orb_local_mapping/keyframe_culling/culling.cpp)
set(orb_local_mapping_local_ba_test_SOURCES algorithms/orb_local_mapping/local_bundle_adjustment/local_ba.cpp
    algorithms/ba_solver/local_ba.cpp)
set(orb_local_mapping_imu_init_test_SOURCES algorithms/orb_local_mapping/initialize_imu/imu_init.cpp
    algorithms/orb_local_mapping/shared/global_ba.cpp
    algorithms/orb_local_mapping/shared/process_keyframe.cpp algorithms/ba_solver/inertial.cpp
    algorithms/ba_solver/inertial_residuals.cpp)
set(orb_local_mapping_local_inertial_ba_test_SOURCES algorithms/orb_local_mapping/local_bundle_adjustment/local_ba.cpp
    algorithms/ba_solver/local_inertial.cpp algorithms/ba_solver/inertial_residuals.cpp)
foreach(t map_point_culling new_map_points fuse keyframe_culling local_ba imu_init local_inertial_ba)
  add_executable(orb_local_mapping_${t}_test tests/orb_local_mapping/${t}_test.cpp
                 ${orb_local_mapping_${t}_test_SOURCES} ${ORB_LOCAL_MAPPING_TEST_TYPES})
  target_include_directories(orb_local_mapping_${t}_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_compile_definitions(orb_local_mapping_${t}_test PRIVATE
                             ORB_SLAM3_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/orb_slam3")
  target_link_libraries(orb_local_mapping_${t}_test nls Eigen3::Eigen opencv_core fw::core)
  if(BUILD_TESTING)
    add_test(NAME orb_local_mapping_${t}_test COMMAND orb_local_mapping_${t}_test)
  endif()
endforeach()

# orb_loop_closing tests (not installed): build/orb_slam3_fw/orb_loop_closing_<name>_test
#   place_recognition  keyframe_candidates, keyframe_matching, relative_pose_ransac, optimize_relative_pose,
#                      place_recognition vs tests/fixtures/orb_slam3/loop
#   correct_loop       correct_loop/correction + ba_solver's pose graph kinds vs tests/fixtures/orb_slam3/loop/correct*;
#                      then global_ba + ba_solver's global kind vs loop/gba
#   merge              merge_maps/merge + ba_solver's inertial_init and merge_inertial kinds vs loop/merge_inertial*
set(orb_loop_closing_correct_loop_test_SOURCES algorithms/orb_loop_closing/correct_loop/correction.cpp
    algorithms/ba_solver/pose_graph.cpp algorithms/orb_loop_closing/global_ba/global_ba_ops.cpp
    algorithms/orb_local_mapping/shared/global_ba.cpp algorithms/ba_solver/global_ba.cpp)
set(orb_loop_closing_place_recognition_test_SOURCES
    algorithms/orb_loop_closing/keyframe_candidates/keyframe_candidates.cpp
    algorithms/orb_loop_closing/keyframe_matching/keyframe_matching.cpp
    algorithms/orb_loop_closing/relative_pose_ransac/relative_pose_ransac.cpp
    algorithms/orb_loop_closing/optimize_relative_pose/optimize_relative_pose.cpp
    algorithms/orb_loop_closing/place_recognition/place_recognition.cpp)
set(orb_loop_closing_merge_test_SOURCES algorithms/orb_loop_closing/merge_maps/merge.cpp
    algorithms/orb_loop_closing/correct_loop/correction.cpp
    algorithms/orb_local_mapping/local_bundle_adjustment/local_ba.cpp
    algorithms/orb_local_mapping/shared/global_ba.cpp algorithms/ba_solver/inertial.cpp
    algorithms/ba_solver/inertial_residuals.cpp algorithms/ba_solver/merge_inertial.cpp)
foreach(t place_recognition correct_loop merge)
  add_executable(orb_loop_closing_${t}_test tests/orb_loop_closing/${t}_test.cpp
                 ${orb_loop_closing_${t}_test_SOURCES} ${ORB_LOCAL_MAPPING_TEST_TYPES})
  target_include_directories(orb_loop_closing_${t}_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_compile_definitions(orb_loop_closing_${t}_test PRIVATE
                             ORB_SLAM3_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/orb_slam3")
  target_link_libraries(orb_loop_closing_${t}_test nls Eigen3::Eigen opencv_core fw::core)
  if(BUILD_TESTING)
    add_test(NAME orb_loop_closing_${t}_test COMMAND orb_loop_closing_${t}_test)
  endif()
endforeach()

# orb_extractor: no fused multiply-add, so the Harris responses and BRIEF rotations round exactly as
# the GPU version's `precise` arithmetic (same keypoints and descriptors).
set_source_files_properties(algorithms/orb_extractor/orb_cpu.cpp PROPERTIES COMPILE_OPTIONS "-ffp-contract=off")

# orb_extractor GPU backend (Vulkan compute, algorithms/orb_extractor/vk): built when Vulkan and
# glslangValidator are found (the dev container has both), else the block runs on the CPU only.
# Each shader is compiled to a header (gen/spv_<name>.h) embedding the SPIR-V words; SPIR-V is GPU
# independent, so a host glslangValidator also serves a cross build.
find_package(Vulkan QUIET)
find_program(GLSLANG glslangValidator)
option(ORB_EXTRACTOR_VULKAN "Build the orb_extractor GPU (Vulkan) backend when Vulkan is found" ON)
if(ORB_EXTRACTOR_VULKAN AND Vulkan_FOUND AND GLSLANG)
  set(ORB_SHADER_DIR ${CMAKE_CURRENT_SOURCE_DIR}/algorithms/orb_extractor/vk/shaders)
  set(ORB_GEN_DIR ${CMAKE_CURRENT_BINARY_DIR}/orb_extractor_gen)
  file(MAKE_DIRECTORY ${ORB_GEN_DIR})
  set(ORB_SHADERS blur cell_list describe fast fast_cells fast_full fast_mark grid_rank grid_scan grid_scatter
                  grid_top harris nms post_nms rank_thresh reset resize resize_any select select_tie thresh)
  set(ORB_SPV_HEADERS)
  foreach(s ${ORB_SHADERS})
    set(out ${ORB_GEN_DIR}/spv_${s}.h)
    add_custom_command(
      OUTPUT ${out}
      COMMAND ${GLSLANG} -V --target-env vulkan1.1 -I${ORB_SHADER_DIR} --vn spv_${s} -o ${out} ${ORB_SHADER_DIR}/${s}.comp
      DEPENDS ${ORB_SHADER_DIR}/${s}.comp ${ORB_SHADER_DIR}/common.glsl
      COMMENT "SPIR-V ${s}.comp")
    list(APPEND ORB_SPV_HEADERS ${out})
  endforeach()
  # orb_matcher's sub-pixel refinement on the GPU (algorithms/orb_matcher/gpu), same device as the extractor
  set(ORB_MATCHER_SHADER_DIR ${CMAKE_CURRENT_SOURCE_DIR}/algorithms/orb_matcher/gpu/shaders)
  foreach(s subpixel)
    set(out ${ORB_GEN_DIR}/spv_${s}.h)
    add_custom_command(
      OUTPUT ${out}
      COMMAND ${GLSLANG} -V --target-env vulkan1.1 --vn spv_${s} -o ${out} ${ORB_MATCHER_SHADER_DIR}/${s}.comp
      DEPENDS ${ORB_MATCHER_SHADER_DIR}/${s}.comp
      COMMENT "SPIR-V ${s}.comp")
    list(APPEND ORB_SPV_HEADERS ${out})
  endforeach()
  add_custom_target(orb_extractor_shaders DEPENDS ${ORB_SPV_HEADERS})
  # Vulkan create-info structs are written {VK_STRUCTURE_TYPE_...}: the other members zero on purpose
  set_source_files_properties(algorithms/orb_extractor/vk/orb_vk.cpp algorithms/orb_extractor/vk/orb_vk_slam.cpp
                              types/gpu/context.cpp algorithms/orb_matcher/gpu/subpixel_vk.cpp
                              PROPERTIES COMPILE_OPTIONS "-Wno-missing-field-initializers")
  add_dependencies(${FW_BLOCKS_TARGET} orb_extractor_shaders)
  target_include_directories(${FW_BLOCKS_TARGET} PRIVATE ${ORB_GEN_DIR})
  target_compile_definitions(${FW_BLOCKS_TARGET} PRIVATE ORB_HAVE_VULKAN=1)
  target_link_libraries(${FW_BLOCKS_TARGET} PRIVATE Vulkan::Vulkan)
  # types/gpu/*.cpp (the gpu/Device resource) are built into the types library (fw manifest v2), not the blocks
  target_compile_definitions(${FW_TYPES_TARGET} PRIVATE ORB_HAVE_VULKAN=1)
  target_link_libraries(${FW_TYPES_TARGET} PRIVATE Vulkan::Vulkan)
  message(STATUS "orb_extractor: Vulkan backend on (${Vulkan_LIBRARY}, ${GLSLANG})")

  # GPU vs CPU backend check, bit for bit (not installed): build/orb_slam3_fw/orb_gpu_vs_cpu [image.pgm ...]
  add_executable(orb_gpu_vs_cpu tests/orb_gpu_vs_cpu.cpp algorithms/orb_extractor/orb_cpu.cpp
                                algorithms/orb_extractor/vk/orb_vk.cpp algorithms/orb_extractor/vk/orb_vk_slam.cpp
                                types/gpu/context.cpp)
  add_dependencies(orb_gpu_vs_cpu orb_extractor_shaders)
  target_include_directories(orb_gpu_vs_cpu PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${ORB_GEN_DIR} ${OpenCV_INCLUDE_DIRS})
  target_compile_definitions(orb_gpu_vs_cpu PRIVATE ORB_HAVE_VULKAN=1)
  target_link_libraries(orb_gpu_vs_cpu Vulkan::Vulkan ${OpenCV_LIBS})

  # orb_matcher sub-pixel refinement, GPU (shader) vs CPU (SubpixelRefiner) on the same searches, and the
  # extractor's GPU pyramid handover (not installed): build/orb_slam3_fw/orb_matcher_subpixel_gpu_test
  add_executable(orb_matcher_subpixel_gpu_test tests/orb_matcher/subpixel_gpu_test.cpp algorithms/orb_extractor/orb_cpu.cpp
                 algorithms/orb_matcher/gpu/subpixel_vk.cpp types/gpu/context.cpp
                 algorithms/orb_extractor/vk/orb_vk.cpp algorithms/orb_extractor/vk/orb_vk_slam.cpp)
  add_dependencies(orb_matcher_subpixel_gpu_test orb_extractor_shaders)
  target_include_directories(orb_matcher_subpixel_gpu_test PRIVATE ${ORB_GEN_DIR})
  target_compile_definitions(orb_matcher_subpixel_gpu_test PRIVATE ORB_HAVE_VULKAN=1)
  target_link_libraries(orb_matcher_subpixel_gpu_test orb_matcher_core Vulkan::Vulkan opencv_imgproc)
  if(BUILD_TESTING)
    add_test(NAME orb_matcher_subpixel_gpu_test COMMAND orb_matcher_subpixel_gpu_test)
    # A real GPU: CI machines have none, and fw's project_ci.sh leaves the label gpu out (--gpu runs it)
    set_tests_properties(orb_matcher_subpixel_gpu_test PROPERTIES LABELS gpu)
  endif()
else()
  message(STATUS "orb_extractor: Vulkan or glslangValidator not found, CPU backend only")
endif()

ament_package()
