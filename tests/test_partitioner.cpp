/**
 * @file    test_partitioner.cpp
 * @brief   Tests for overlapping window partitioner.
 * @author  Nikolas Sanderson
 */

#include "OverlappingWindowPartitioner.h"
#include "CartpoleDynamics.h"

#include <gtsam/inference/Symbol.h>

#include <cassert>
#include <iostream>

using namespace pcfg;
using namespace gtsam;

void testPartitionStructure() {
  std::cout << "Test: Partition Structure... ";

  CartpoleParams params;
  Vector4 x0;
  x0 << 0, 0, M_PI, 0;
  Vector4 x_goal = Vector4::Zero();
  Matrix44 Q = Matrix44::Identity();
  Matrix44 Qf = Matrix44::Identity() * 10;

  auto pp = partitionCartpoleMPC(100, 4, x0, x_goal, params, Q, 0.01, Qf);

  // Should have 4 partitions and 3 boundaries
  assert(pp.numPartitions() == 4);
  assert(pp.numBoundaries() == 3);

  // Each boundary should have 2 shared keys (two overlapping states)
  for (size_t b = 0; b < pp.numBoundaries(); b++) {
    assert(pp.boundary(b).sharedKeys.size() == 2);
  }

  // Verify that shared keys exist in both adjacent partitions
  for (size_t b = 0; b < pp.numBoundaries(); b++) {
    const auto& boundary = pp.boundary(b);
    const auto& partP = pp.partition(boundary.partitionP);
    const auto& partQ = pp.partition(boundary.partitionQ);
    for (Key key : boundary.sharedKeys) {
      assert(partP.initialValues.exists(key));
      assert(partQ.initialValues.exists(key));
    }
  }

  std::cout << "PASSED" << std::endl;
}

void testDualStateInitialization() {
  std::cout << "Test: Dual State Initialization... ";

  CartpoleParams params;
  Vector4 x0;
  x0 << 0, 0, M_PI, 0;
  Vector4 x_goal = Vector4::Zero();
  Matrix44 Q = Matrix44::Identity();
  Matrix44 Qf = Matrix44::Identity() * 10;

  auto pp = partitionCartpoleMPC(100, 4, x0, x_goal, params, Q, 0.01, Qf);
  auto dualStates = pp.initializeDualState();

  assert(dualStates.size() == pp.numBoundaries());

  for (size_t b = 0; b < dualStates.size(); b++) {
    const auto& ds = dualStates[b];
    // Lambda should be initialized to zero
    for (const auto& [key, lambda] : ds.lambda) {
      assert(lambda.norm() < 1e-10);
    }
    // Beta should be 1.0
    assert(std::abs(ds.beta - 1.0) < 1e-10);
    // Edge variables should exist for all shared keys
    for (Key key : pp.boundary(b).sharedKeys) {
      assert(ds.edgeVariables.exists(key));
    }
  }

  std::cout << "PASSED" << std::endl;
}

void testOverlapCoverage() {
  std::cout << "Test: Overlap Coverage... ";

  CartpoleParams params;
  Vector4 x0;
  x0 << 0, 0, M_PI, 0;
  Vector4 x_goal = Vector4::Zero();
  Matrix44 Q = Matrix44::Identity();
  Matrix44 Qf = Matrix44::Identity() * 10;

  size_t T = 200;
  size_t P = 4;
  auto pp = partitionCartpoleMPC(T, P, x0, x_goal, params, Q, 0.01, Qf);

  // Verify all state keys from 0 to T are covered by at least one partition
  for (size_t t = 0; t <= T; t++) {
    bool found = false;
    for (size_t p = 0; p < P; p++) {
      if (pp.partition(p).initialValues.exists(stateKey(t))) {
        found = true;
        break;
      }
    }
    assert(found && "State key not covered by any partition");
  }

  // Verify all control keys from 0 to T-1 are covered
  for (size_t t = 0; t < T; t++) {
    bool found = false;
    for (size_t p = 0; p < P; p++) {
      if (pp.partition(p).initialValues.exists(controlKey(t))) {
        found = true;
        break;
      }
    }
    assert(found && "Control key not covered by any partition");
  }

  std::cout << "PASSED" << std::endl;
}

int main() {
  std::cout << "=== Partitioner Tests ===" << std::endl;
  testPartitionStructure();
  testDualStateInitialization();
  testOverlapCoverage();
  std::cout << "All tests passed!" << std::endl;
  return 0;
}
