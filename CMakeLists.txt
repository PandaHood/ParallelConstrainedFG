cmake_minimum_required(VERSION 3.14)
project(ParallelConstrainedFG CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Match GTSAM's Release build type to avoid ABI mismatches
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Point to local GTSAM build
set(GTSAM_DIR ${CMAKE_SOURCE_DIR}/gtsam/build)
set(GTSAM_SOURCE_DIR ${CMAKE_SOURCE_DIR}/gtsam)

# GTSAM include paths
# IMPORTANT: Use system Eigen to match GTSAM's GTSAM_USE_SYSTEM_EIGEN=ON setting.
# Using the bundled Eigen causes ABI/layout mismatches and heap corruption.
include_directories(
  ${GTSAM_SOURCE_DIR}
  /usr/include/eigen3
  ${GTSAM_DIR}                          # for generated config.h
  ${GTSAM_DIR}/gtsam                    # for generated config.h in subdir
)

# Link to built GTSAM library
link_directories(${GTSAM_DIR}/gtsam)

# Set RPATH to find our local GTSAM build at runtime
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
set(CMAKE_BUILD_RPATH "${GTSAM_DIR}/gtsam")

# Find threading support
find_package(Threads REQUIRED)

# Find Boost (GTSAM dependency) - use system Boost to match GTSAM's build
set(BOOST_ROOT "/usr")
set(Boost_NO_BOOST_CMAKE ON)
find_package(Boost REQUIRED)
include_directories(${Boost_INCLUDE_DIRS})

# Find TBB (GTSAM dependency)
find_package(TBB REQUIRED)


# Our library
add_library(pcfg STATIC
  src/BiasedPriorFactor.h
  src/PartitionedProblem.h
  src/PartitionedProblem.cpp
  src/OverlappingWindowPartitioner.h
  src/OverlappingWindowPartitioner.cpp
  src/ConsensusADMMSolver.h
  src/ConsensusADMMSolver.cpp
  src/CartpoleDynamics.h
  src/CartpoleDynamics.cpp
)
target_link_libraries(pcfg gtsam TBB::tbb Threads::Threads)
target_include_directories(pcfg PUBLIC ${CMAKE_SOURCE_DIR}/src)

# Examples
add_executable(cartpole_mpc examples/cartpole_mpc.cpp)
target_link_libraries(cartpole_mpc pcfg gtsam)

add_executable(experiment_horizon_scaling examples/experiment_horizon_scaling.cpp)
target_link_libraries(experiment_horizon_scaling pcfg gtsam)

add_executable(experiment_partition_sweep examples/experiment_partition_sweep.cpp)
target_link_libraries(experiment_partition_sweep pcfg gtsam)

add_executable(experiment_boundary_convergence examples/experiment_boundary_convergence.cpp)
target_link_libraries(experiment_boundary_convergence pcfg gtsam)

# Tests
enable_testing()
add_executable(test_partitioner tests/test_partitioner.cpp)
target_link_libraries(test_partitioner pcfg gtsam)
add_test(NAME test_partitioner COMMAND test_partitioner)

add_executable(test_consensus_admm tests/test_consensus_admm.cpp)
target_link_libraries(test_consensus_admm pcfg gtsam)
add_test(NAME test_consensus_admm COMMAND test_consensus_admm)

add_executable(test_minimal tests/test_minimal.cpp)
target_link_libraries(test_minimal pcfg gtsam)
add_test(NAME test_minimal COMMAND test_minimal)
