/**
 * @file    OverlappingWindowPartitioner.cpp
 * @author  Nikolas Sanderson
 */

#include "OverlappingWindowPartitioner.h"

#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/slam/PriorFactor.h>

#include <algorithm>
#include <cassert>

namespace pcfg {

using gtsam::Key, gtsam::Values, gtsam::Vector1, gtsam::Vector4;
using gtsam::NonlinearFactorGraph;
using gtsam::NonlinearEqualityConstraints;
using gtsam::NonlinearInequalityConstraints;

PartitionedProblem partitionCartpoleMPC(
    size_t T, size_t P,
    const Vector4& x0, const Vector4& x_goal,
    const CartpoleParams& params,
    const gtsam::Matrix44& Q, double R,
    const gtsam::Matrix44& Qf) {
  assert(P >= 1 && "Need at least one partition");
  assert(T >= P && "Horizon must be >= number of partitions");

  PartitionedProblem pp;

  // Compute partition boundaries (cut points).
  // With P partitions, we have P-1 internal boundaries.
  // Each partition covers a window of time steps.
  // Window size (without overlap): T / P steps per partition.
  size_t windowSize = T / P;

  // Cut points: t*_1, t*_2, ..., t*_{P-1}
  // Partition p covers steps [start_p, end_p] where:
  //   - Partition 0: [0, t*_1 + 1]
  //   - Partition p (middle): [t*_p - 1, t*_{p+1} + 1]
  //   - Partition P-1: [t*_{P-1} - 1, T]
  // This gives overlap of 2 shared states at each boundary.

  std::vector<size_t> cutPoints;
  for (size_t p = 1; p < P; p++) {
    cutPoints.push_back(p * windowSize);
  }

  // Compute each partition's time range
  struct Range {
    size_t start, end;  // inclusive step indices
  };
  std::vector<Range> ranges(P);

  for (size_t p = 0; p < P; p++) {
    if (p == 0) {
      ranges[p].start = 0;
      ranges[p].end = (P > 1) ? cutPoints[0] + 1 : T;
    } else if (p == P - 1) {
      ranges[p].start = cutPoints[p - 1] - 1;
      ranges[p].end = T;
    } else {
      ranges[p].start = cutPoints[p - 1] - 1;
      ranges[p].end = cutPoints[p] + 1;
    }
  }

  // Noise models
  auto state_noise = gtsam::noiseModel::Gaussian::SqrtInformation(
      Q.llt().matrixL().transpose());
  auto control_noise = gtsam::noiseModel::Isotropic::Sigma(1, 1.0 / std::sqrt(R));
  auto terminal_noise = gtsam::noiseModel::Gaussian::SqrtInformation(
      Qf.llt().matrixL().transpose());

  // Build each partition
  for (size_t p = 0; p < P; p++) {
    Partition part;
    part.index = p;
    part.startStep = ranges[p].start;
    part.endStep = ranges[p].end;

    NonlinearFactorGraph costs;
    NonlinearEqualityConstraints eqConstraints;
    NonlinearInequalityConstraints ineqConstraints;
    Values initValues;

    size_t tStart = ranges[p].start;
    size_t tEnd = ranges[p].end;

    // Initial state constraint (only in first partition)
    if (p == 0) {
      auto init_noise = gtsam::noiseModel::Constrained::All(4);
      eqConstraints.emplace_shared<gtsam::ZeroCostConstraint>(
          std::make_shared<gtsam::PriorFactor<Vector4>>(
              stateKey(0), x0, init_noise));
    }

    // Stage costs, dynamics constraints, and control bounds
    for (size_t t = tStart; t < tEnd; t++) {
      // State tracking cost
      costs.emplace_shared<gtsam::PriorFactor<Vector4>>(
          stateKey(t), x_goal, state_noise);

      // Control cost (double, not Vector1)
      costs.emplace_shared<gtsam::PriorFactor<double>>(
          controlKey(t), 0.0, control_noise);

      // Dynamics constraint: x_{t+1} = f(x_t, u_t)
      // Every dynamics factor is interior to one partition
      eqConstraints.push_back(makeDynamicsConstraint(
          stateKey(t), controlKey(t), stateKey(t + 1), params));

      // Control bounds (soft penalty in cost)
      auto bound_noise = gtsam::noiseModel::Isotropic::Sigma(1, 0.1);
      costs.emplace_shared<ControlBoundPenaltyFactor>(
          controlKey(t), params.u_max, bound_noise);
    }

    // Terminal cost (only in last partition, at step T)
    if (p == P - 1) {
      costs.emplace_shared<gtsam::PriorFactor<Vector4>>(
          stateKey(T), x_goal, terminal_noise);
    }
    // Also add state tracking cost for the last state in this partition's range
    costs.emplace_shared<gtsam::PriorFactor<Vector4>>(
        stateKey(tEnd), x_goal, state_noise);

    // Initial values for all variables in this partition
    for (size_t t = tStart; t <= tEnd; t++) {
      double alpha = static_cast<double>(t) / T;
      Vector4 x_init = (1.0 - alpha) * x0 + alpha * x_goal;
      initValues.insert(stateKey(t), x_init);
    }
    for (size_t t = tStart; t < tEnd; t++) {
      initValues.insert(controlKey(t), 0.0);
    }

    // Determine shared keys with neighbors
    // Share both boundary states AND boundary controls to ensure
    // dynamics consistency at partition boundaries.
    if (p > 0) {
      part.neighbors.insert(p - 1);
      size_t cutIdx = p - 1;
      size_t tCut = cutPoints[cutIdx];
      part.sharedKeys.insert(stateKey(tCut));
      part.sharedKeys.insert(stateKey(tCut + 1));
      // Share controls in the overlap region
      if (tCut > 0) part.sharedKeys.insert(controlKey(tCut - 1));
      part.sharedKeys.insert(controlKey(tCut));
    }
    if (p < P - 1) {
      part.neighbors.insert(p + 1);
      size_t cutIdx = p;
      size_t tCut = cutPoints[cutIdx];
      part.sharedKeys.insert(stateKey(tCut));
      part.sharedKeys.insert(stateKey(tCut + 1));
      // Share controls in the overlap region
      if (tCut > 0) part.sharedKeys.insert(controlKey(tCut - 1));
      part.sharedKeys.insert(controlKey(tCut));
    }

    part.problem = gtsam::ConstrainedOptProblem(costs, eqConstraints,
                                                 ineqConstraints);
    part.initialValues = initValues;
    pp.addPartition(part);
  }

  // Build boundaries — include both shared states and controls
  for (size_t b = 0; b < cutPoints.size(); b++) {
    size_t tCut = cutPoints[b];
    std::vector<Key> sharedKeys = {stateKey(tCut), stateKey(tCut + 1)};
    if (tCut > 0) sharedKeys.push_back(controlKey(tCut - 1));
    sharedKeys.push_back(controlKey(tCut));
    pp.addBoundary(Boundary(b, b + 1, sharedKeys));
  }

  return pp;
}

}  // namespace pcfg
