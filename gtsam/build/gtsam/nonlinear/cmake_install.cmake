# Install script for directory: /home/nikolas/gtsam/gtsam/nonlinear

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
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/gtsam/nonlinear" TYPE FILE FILES
    "/home/nikolas/gtsam/gtsam/nonlinear/AdaptAutoDiff.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/BatchFixedLagSmoother.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/BayesTreeMarginalizationHelper.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/ConcentratedGaussian.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/CustomFactor.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/DoglegOptimizer.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/DoglegOptimizerImpl.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/Expression-inl.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/Expression.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/ExpressionFactor.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/ExpressionFactorGraph.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/ExtendedKalmanFilter-inl.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/ExtendedKalmanFilter.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/ExtendedPriorFactor.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/FixedLagSmoother.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/FunctorizedFactor.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/GaussNewtonOptimizer.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/GncOptimizer.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/GncParams.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/GraphvizFormatting.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/ISAM2-impl.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/ISAM2.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/ISAM2Clique.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/ISAM2Params.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/ISAM2Result.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/ISAM2UpdateParams.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/IncrementalFixedLagSmoother.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/LevenbergMarquardtOptimizer.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/LevenbergMarquardtParams.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/LinearContainerFactor.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/Marginals.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/NonlinearConjugateGradientOptimizer.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/NonlinearEquality.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/NonlinearFactor.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/NonlinearFactorGraph.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/NonlinearISAM.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/NonlinearOptimizer.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/NonlinearOptimizerParams.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/PriorFactor.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/Symbol.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/Values-inl.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/Values.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/WhiteNoiseFactor.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/expressionTesting.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/expressions.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/factorTesting.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/nonlinearExceptions.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/utilities.h"
    )
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/gtsam/nonlinear/internal" TYPE FILE FILES
    "/home/nikolas/gtsam/gtsam/nonlinear/internal/CallRecord.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/internal/ChiSquaredInverse.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/internal/ExecutionTrace.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/internal/ExpressionNode.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/internal/JacobianMap.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/internal/LevenbergMarquardtState.h"
    "/home/nikolas/gtsam/gtsam/nonlinear/internal/NonlinearOptimizerState.h"
    )
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for the subdirectory.
  include("/home/nikolas/gtsam/build/gtsam/nonlinear/tests/cmake_install.cmake")
endif()

