# Install script for directory: /home/nikolas/gtsam/gtsam/slam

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
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/gtsam/slam" TYPE FILE FILES
    "/home/nikolas/gtsam/gtsam/slam/AntiFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/BearingFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/BearingRangeFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/BetweenFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/BoundingConstraint.h"
    "/home/nikolas/gtsam/gtsam/slam/EssentialMatrixConstraint.h"
    "/home/nikolas/gtsam/gtsam/slam/EssentialMatrixFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/FrobeniusFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/GeneralSFMFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/InitializePose.h"
    "/home/nikolas/gtsam/gtsam/slam/InitializePose3.h"
    "/home/nikolas/gtsam/gtsam/slam/JacobianFactorQ.h"
    "/home/nikolas/gtsam/gtsam/slam/JacobianFactorQR.h"
    "/home/nikolas/gtsam/gtsam/slam/JacobianFactorSVD.h"
    "/home/nikolas/gtsam/gtsam/slam/KarcherMeanFactor-inl.h"
    "/home/nikolas/gtsam/gtsam/slam/KarcherMeanFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/OrientedPlane3Factor.h"
    "/home/nikolas/gtsam/gtsam/slam/PlanarProjectionFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/PoseRotationPrior.h"
    "/home/nikolas/gtsam/gtsam/slam/PoseTranslationPrior.h"
    "/home/nikolas/gtsam/gtsam/slam/PriorFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/ProjectionFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/RangeFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/ReferenceFrameFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/RegularImplicitSchurFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/RotateFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/SmartFactorBase.h"
    "/home/nikolas/gtsam/gtsam/slam/SmartFactorParams.h"
    "/home/nikolas/gtsam/gtsam/slam/SmartProjectionFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/SmartProjectionPoseFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/SmartProjectionRigFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/StereoFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/TriangulationFactor.h"
    "/home/nikolas/gtsam/gtsam/slam/dataset.h"
    "/home/nikolas/gtsam/gtsam/slam/expressions.h"
    "/home/nikolas/gtsam/gtsam/slam/lago.h"
    )
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("/home/nikolas/gtsam/build/gtsam/slam/tests/cmake_install.cmake")
endif()

