# Install script for directory: /home/nikolas/gtsam/gtsam/base

# Set the install prefix
if(NOT DEFINED CMAKE_INSTALL_PREFIX)
  set(CMAKE_INSTALL_PREFIX "/usr/local")
endif()
string(REGEX REPLACE "/$" "" CMAKE_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")

# Set the install configuration name.
if(NOT DEFINED CMAKE_INSTALL_CONFIG_NAME)
  if(BUILD_TYPE)
    string(REGEX REPLACE "^[^A-Za-z0-9_]+" ""
           CMAKE_INSTALL_CONFIG_NAME "${BUILD_TYPE}")
  else()
    set(CMAKE_INSTALL_CONFIG_NAME "Release")
  endif()
  message(STATUS "Install configuration: \"${CMAKE_INSTALL_CONFIG_NAME}\"")
endif()

# Set the component getting installed.
if(NOT CMAKE_INSTALL_COMPONENT)
  if(COMPONENT)
    message(STATUS "Install component: \"${COMPONENT}\"")
    set(CMAKE_INSTALL_COMPONENT "${COMPONENT}")
  else()
    set(CMAKE_INSTALL_COMPONENT)
  endif()
endif()

# Install shared libraries without execute permission?
if(NOT DEFINED CMAKE_INSTALL_SO_NO_EXE)
  set(CMAKE_INSTALL_SO_NO_EXE "1")
endif()

# Is this installation the result of a crosscompile?
if(NOT DEFINED CMAKE_CROSSCOMPILING)
  set(CMAKE_CROSSCOMPILING "FALSE")
endif()

# Set default install directory permissions.
if(NOT DEFINED CMAKE_OBJDUMP)
  set(CMAKE_OBJDUMP "/usr/bin/objdump")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/gtsam/base" TYPE FILE FILES
    "/home/nikolas/gtsam/gtsam/base/ConcurrentMap.h"
    "/home/nikolas/gtsam/gtsam/base/DSFMap.h"
    "/home/nikolas/gtsam/gtsam/base/DSFVector.h"
    "/home/nikolas/gtsam/gtsam/base/FastDefaultAllocator.h"
    "/home/nikolas/gtsam/gtsam/base/FastList.h"
    "/home/nikolas/gtsam/gtsam/base/FastMap.h"
    "/home/nikolas/gtsam/gtsam/base/FastSet.h"
    "/home/nikolas/gtsam/gtsam/base/FastVector.h"
    "/home/nikolas/gtsam/gtsam/base/GenericValue.h"
    "/home/nikolas/gtsam/gtsam/base/Group.h"
    "/home/nikolas/gtsam/gtsam/base/Lie.h"
    "/home/nikolas/gtsam/gtsam/base/Manifold.h"
    "/home/nikolas/gtsam/gtsam/base/Matrix.h"
    "/home/nikolas/gtsam/gtsam/base/MatrixLieGroup.h"
    "/home/nikolas/gtsam/gtsam/base/MatrixSerialization.h"
    "/home/nikolas/gtsam/gtsam/base/OptionalJacobian.h"
    "/home/nikolas/gtsam/gtsam/base/ProductLieGroup.h"
    "/home/nikolas/gtsam/gtsam/base/SymmetricBlockMatrix.h"
    "/home/nikolas/gtsam/gtsam/base/Testable.h"
    "/home/nikolas/gtsam/gtsam/base/TestableAssertions.h"
    "/home/nikolas/gtsam/gtsam/base/ThreadsafeException.h"
    "/home/nikolas/gtsam/gtsam/base/Value.h"
    "/home/nikolas/gtsam/gtsam/base/Vector.h"
    "/home/nikolas/gtsam/gtsam/base/VectorSerialization.h"
    "/home/nikolas/gtsam/gtsam/base/VectorSpace.h"
    "/home/nikolas/gtsam/gtsam/base/VerticalBlockMatrix.h"
    "/home/nikolas/gtsam/gtsam/base/WeightedSampler.h"
    "/home/nikolas/gtsam/gtsam/base/chartTesting.h"
    "/home/nikolas/gtsam/gtsam/base/cholesky.h"
    "/home/nikolas/gtsam/gtsam/base/concepts.h"
    "/home/nikolas/gtsam/gtsam/base/debug.h"
    "/home/nikolas/gtsam/gtsam/base/kruskal-inl.h"
    "/home/nikolas/gtsam/gtsam/base/kruskal.h"
    "/home/nikolas/gtsam/gtsam/base/lieProxies.h"
    "/home/nikolas/gtsam/gtsam/base/make_shared.h"
    "/home/nikolas/gtsam/gtsam/base/numericalDerivative.h"
    "/home/nikolas/gtsam/gtsam/base/serialization.h"
    "/home/nikolas/gtsam/gtsam/base/serializationTestHelpers.h"
    "/home/nikolas/gtsam/gtsam/base/std_optional_serialization.h"
    "/home/nikolas/gtsam/gtsam/base/testLie.h"
    "/home/nikolas/gtsam/gtsam/base/timing.h"
    "/home/nikolas/gtsam/gtsam/base/treeTraversal-inst.h"
    "/home/nikolas/gtsam/gtsam/base/types.h"
    "/home/nikolas/gtsam/gtsam/base/utilities.h"
    )
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/gtsam/base/treeTraversal" TYPE FILE FILES
    "/home/nikolas/gtsam/gtsam/base/treeTraversal/parallelTraversalTasks.h"
    "/home/nikolas/gtsam/gtsam/base/treeTraversal/statistics.h"
    )
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("/home/nikolas/gtsam/build/gtsam/base/tests/cmake_install.cmake")
endif()

