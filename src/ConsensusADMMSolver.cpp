/**
 * @file    ConsensusADMMSolver.cpp
 * @brief   Implementation of Algorithm 1: Parallelizable Constrained
 *          Factor Graph Optimization.
 * @author  Nikolas Sanderson
 */

#include "ConsensusADMMSolver.h"

#include <gtsam/constrained/AugmentedLagrangianOptimizer.h>
#include <gtsam/constrained/ConstrainedOptProblem.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/base/GenericValue.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <thread>
#include <mutex>

namespace pcfg {

using gtsam::Key, gtsam::Values, gtsam::Vector, gtsam::Vector4, gtsam::Vector1;
using gtsam::NonlinearFactorGraph;

/* ************************************************************************* */
ConsensusADMMSolver::ConsensusADMMSolver(
    const PartitionedProblem& problem, const ConsensusADMMParams& params)
    : problem_(problem), params_(params) {}

/* ************************************************************************* */
gtsam::Values ConsensusADMMSolver::solve() {
  progress_.clear();

  const size_t P = problem_.numPartitions();

  // Step 1: Initialize dual state for all boundaries (Alg. 1, line 1)
  auto dualStates = problem_.initializeDualState();

  // Initialize partition values from initial values
  std::vector<Values> partitionValues(P);
  for (size_t p = 0; p < P; p++) {
    partitionValues[p] = problem_.partition(p).initialValues;
  }

  if (params_.verbose) {
    std::cout << std::setw(6) << "ADMM"
              << " | " << std::setw(12) << "Boundary"
              << " | " << std::setw(12) << "MaxViolation"
              << " | " << std::setw(12) << "TotalCost"
              << std::endl;
    std::cout << std::string(50, '-') << std::endl;
  }

  // Step 2: Outer ADMM loop (Alg. 1, line 2)
  for (size_t k = 0; k < params_.maxADMMIterations; k++) {

    // Step 3: Solve each partition in parallel (Alg. 1, lines 3-9)
    if (params_.parallel && P > 1) {
      std::vector<std::thread> threads(P);
      std::mutex mtx;
      for (size_t p = 0; p < P; p++) {
        threads[p] = std::thread([&, p]() {
          Values result = solvePartition(p, dualStates, partitionValues[p]);
          std::lock_guard<std::mutex> lock(mtx);
          partitionValues[p] = result;
        });
      }
      for (auto& t : threads) t.join();
    } else {
      for (size_t p = 0; p < P; p++) {
        partitionValues[p] = solvePartition(p, dualStates, partitionValues[p]);
      }
    }

    // Step 10: Synchronize — communicate shared variable values
    // Step 11: Update edge variables z_{(p,q),s} (Alg. 1, line 11)
    updateEdgeVariables(dualStates, partitionValues);

    // Step 12: Update dual variables lambda_{(p,q),s} (Alg. 1, line 12)
    updateDualVariables(dualStates, partitionValues);

    // Step 13: Increase penalty beta (Alg. 1, line 13)
    for (auto& ds : dualStates) {
      ds.beta *= params_.betaIncreaseFactor;
    }

    // Compute diagnostics
    ADMMIterationInfo info;
    info.iteration = k;
    info.maxBoundaryDisagreement = computeBoundaryDisagreement(partitionValues);
    info.totalCost = 0;
    info.maxConstraintViolation = 0;
    info.partitionCosts.resize(P);
    info.partitionEqViolations.resize(P);
    info.partitionIneqViolations.resize(P);

    for (size_t p = 0; p < P; p++) {
      auto [cost, eqVio, ineqVio] =
          problem_.partition(p).problem.evaluate(partitionValues[p]);
      info.partitionCosts[p] = cost;
      info.partitionEqViolations[p] = eqVio;
      info.partitionIneqViolations[p] = ineqVio;
      info.totalCost += cost;
      double vio = std::sqrt(eqVio * eqVio + ineqVio * ineqVio);
      info.maxConstraintViolation = std::max(info.maxConstraintViolation, vio);
    }

    progress_.push_back(info);

    if (params_.verbose) {
      std::cout << std::setw(6) << k
                << " | " << std::setw(12) << std::setprecision(6) << info.maxBoundaryDisagreement
                << " | " << std::setw(12) << std::setprecision(6) << info.maxConstraintViolation
                << " | " << std::setw(12) << std::setprecision(6) << info.totalCost
                << std::endl;
    }

    if (callback_) callback_(info);

    // Check convergence
    if (info.maxBoundaryDisagreement < params_.boundaryTolerance &&
        info.maxConstraintViolation < params_.constraintTolerance) {
      if (params_.verbose) {
        std::cout << "Converged at ADMM iteration " << k << std::endl;
      }
      break;
    }
  }

  return assembleFullSolution(partitionValues);
}

/* ************************************************************************* */
Values ConsensusADMMSolver::solvePartition(
    size_t p,
    const std::vector<BoundaryDualState>& dualStates,
    const Values& warmStart) const {
  const auto& part = problem_.partition(p);

  // Build augmented cost graph: original costs + biased priors for boundaries
  NonlinearFactorGraph augmentedCosts = part.problem.costs();

  // Add biased prior factors for each boundary this partition participates in
  for (size_t b = 0; b < problem_.numBoundaries(); b++) {
    const auto& boundary = problem_.boundary(b);
    const auto& ds = dualStates[b];

    // Check if this partition is part of this boundary
    if (boundary.partitionP != p && boundary.partitionQ != p) continue;

    // Sign of dual variable depends on which side of the boundary:
    // partition P uses +lambda, partition Q uses -lambda
    double sign = (boundary.partitionP == p) ? 1.0 : -1.0;

    for (Key key : boundary.sharedKeys) {
      if (!part.initialValues.exists(key)) continue;

      size_t dim = problem_.sharedKeyDim(key);
      Vector lambda = sign * ds.lambda.at(key);
      double beta = ds.beta;

      // Add biased prior factor (Eq. 7), dispatching on variable type
      if (dim == 4) {
        const Vector4& z = ds.edgeVariables.at<Vector4>(key);
        augmentedCosts.emplace_shared<BiasedPriorFactor<Vector4>>(
            key, z, lambda, beta, dim);
      } else if (dim == 1) {
        const double& z = ds.edgeVariables.at<double>(key);
        augmentedCosts.emplace_shared<BiasedPriorFactor<double>>(
            key, z, lambda, beta, dim);
      }
    }
  }

  // Construct the full constrained problem with augmented costs
  gtsam::ConstrainedOptProblem augmentedProblem(
      augmentedCosts, part.problem.eConstraints(), part.problem.iConstraints());

  // Configure AL-ILS parameters
  auto alParams = std::make_shared<gtsam::AugmentedLagrangianParams>();
  alParams->maxIterations = params_.maxALIterations;
  alParams->initialMuEq = params_.initialMuEq;
  alParams->initialMuIneq = params_.initialMuIneq;
  alParams->lm_params.maxIterations = params_.maxGNIterations;
  alParams->absoluteViolationTolerance = params_.constraintTolerance;
  alParams->verbose = false;

  // Solve with AL-ILS (Alg. 1, lines 5-9)
  // Warm-start from previous solution for faster convergence
  gtsam::AugmentedLagrangianOptimizer optimizer(
      augmentedProblem, warmStart, alParams);

  return optimizer.optimize();
}

/* ************************************************************************* */
double ConsensusADMMSolver::computeBoundaryDisagreement(
    const std::vector<Values>& partitionValues) const {
  double maxDisagreement = 0;

  for (const auto& boundary : problem_.boundaries()) {
    const auto& valsP = partitionValues[boundary.partitionP];
    const auto& valsQ = partitionValues[boundary.partitionQ];

    for (Key key : boundary.sharedKeys) {
      if (!valsP.exists(key) || !valsQ.exists(key)) continue;

      size_t dim = problem_.sharedKeyDim(key);
      double disagreement = 0;
      if (dim == 4) {
        Vector4 diff = valsP.at<Vector4>(key) - valsQ.at<Vector4>(key);
        disagreement = diff.lpNorm<Eigen::Infinity>();
      } else if (dim == 1) {
        disagreement = std::abs(valsP.at<double>(key) - valsQ.at<double>(key));
      }
      maxDisagreement = std::max(maxDisagreement, disagreement);
    }
  }

  return maxDisagreement;
}

/* ************************************************************************* */
void ConsensusADMMSolver::updateEdgeVariables(
    std::vector<BoundaryDualState>& dualStates,
    const std::vector<Values>& partitionValues) const {
  for (size_t b = 0; b < problem_.numBoundaries(); b++) {
    const auto& boundary = problem_.boundary(b);
    auto& ds = dualStates[b];

    const auto& valsP = partitionValues[boundary.partitionP];
    const auto& valsQ = partitionValues[boundary.partitionQ];

    for (Key key : boundary.sharedKeys) {
      if (!valsP.exists(key) || !valsQ.exists(key)) continue;

      size_t dim = problem_.sharedKeyDim(key);
      if (dim == 4) {
        Vector4 avg = (valsP.at<Vector4>(key) + valsQ.at<Vector4>(key)) / 2.0;
        ds.edgeVariables.update(key, avg);
      } else if (dim == 1) {
        double avg = (valsP.at<double>(key) + valsQ.at<double>(key)) / 2.0;
        ds.edgeVariables.update(key, avg);
      }
    }
  }
}

/* ************************************************************************* */
void ConsensusADMMSolver::updateDualVariables(
    std::vector<BoundaryDualState>& dualStates,
    const std::vector<Values>& partitionValues) const {
  // Dual variable update (Alg. 1, line 12):
  // lambda_{(p,q),s} += beta * q_s(theta_sp^{k+1}, theta_sq^{k+1})
  for (size_t b = 0; b < problem_.numBoundaries(); b++) {
    const auto& boundary = problem_.boundary(b);
    auto& ds = dualStates[b];

    const auto& valsP = partitionValues[boundary.partitionP];
    const auto& valsQ = partitionValues[boundary.partitionQ];

    for (Key key : boundary.sharedKeys) {
      if (!valsP.exists(key) || !valsQ.exists(key)) continue;

      size_t dim = problem_.sharedKeyDim(key);
      if (dim == 4) {
        Vector4 diff = valsP.at<Vector4>(key) - valsQ.at<Vector4>(key);
        ds.lambda[key] += (ds.beta / 2.0) * Vector(diff);
      } else if (dim == 1) {
        double diff = valsP.at<double>(key) - valsQ.at<double>(key);
        ds.lambda[key] += (ds.beta / 2.0) * Vector1(diff);
      }
    }
  }
}

/* ************************************************************************* */
Values ConsensusADMMSolver::assembleFullSolution(
    const std::vector<Values>& partitionValues) const {
  Values result;

  // Gather all keys with their source partitions
  std::map<Key, std::vector<size_t>> keyToPartitions;

  for (size_t p = 0; p < problem_.numPartitions(); p++) {
    for (const auto& kv : partitionValues[p]) {
      keyToPartitions[kv.key].push_back(p);
    }
  }

  for (const auto& [key, partIndices] : keyToPartitions) {
    if (partIndices.size() == 1) {
      // Unique to one partition — insert directly
      result.insert(key, partitionValues[partIndices[0]].at(key));
    } else {
      // Shared: determine dimension and average
      size_t dim = partitionValues[partIndices[0]].at(key).dim();
      if (dim == 4) {
        // State variable
        Vector4 sum = partitionValues[partIndices[0]].at<Vector4>(key);
        for (size_t i = 1; i < partIndices.size(); i++) {
          sum += partitionValues[partIndices[i]].at<Vector4>(key);
        }
        sum /= static_cast<double>(partIndices.size());
        result.insert(key, sum);
      } else if (dim == 1) {
        // Control variable (stored as double)
        double sum = partitionValues[partIndices[0]].at<double>(key);
        for (size_t i = 1; i < partIndices.size(); i++) {
          sum += partitionValues[partIndices[i]].at<double>(key);
        }
        sum /= static_cast<double>(partIndices.size());
        result.insert(key, sum);
      } else {
        // Fallback: just use first partition's value
        result.insert(key, partitionValues[partIndices[0]].at(key));
      }
    }
  }

  return result;
}

}  // namespace pcfg
