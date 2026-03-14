/**
 * @file    ConsensusADMMSolver.h
 * @brief   Two-level solver for parallelizable constrained factor graph
 *          optimization. Outer loop: edge-based Consensus ADMM. Inner loop:
 *          AL-ILS via GTSAM's AugmentedLagrangianOptimizer. Implements
 *          Algorithm 1 from the paper.
 * @author  Nikolas Sanderson
 */

#pragma once

#include "PartitionedProblem.h"
#include "BiasedPriorFactor.h"

#include <gtsam/constrained/AugmentedLagrangianOptimizer.h>
#include <gtsam/nonlinear/Values.h>

#include <functional>
#include <vector>

namespace pcfg {

/**
 * Parameters for the Consensus ADMM solver.
 */
struct ConsensusADMMParams {
  // Outer ADMM loop
  size_t maxADMMIterations = 50;
  double boundaryTolerance = 1e-3;       // convergence tolerance on boundary disagreement
  double constraintTolerance = 1e-3;     // convergence tolerance on constraint violation
  double initialBeta = 1.0;              // initial ADMM penalty parameter
  double betaIncreaseFactor = 1.2;       // alpha in beta_{k+1} = alpha * beta_k

  // Inner AL-ILS solve
  size_t maxALIterations = 20;           // max outer iterations of AL per ADMM step
  size_t maxGNIterations = 30;           // max Gauss-Newton (LM) iterations per AL step
  double initialMuEq = 100.0;           // start with high penalty for tight constraint enforcement
  double initialMuIneq = 1.0;

  // Parallelism
  bool parallel = true;                  // run partition solves in parallel

  // Logging
  bool verbose = false;
};

/**
 * Per-iteration diagnostics for the ADMM solver.
 */
struct ADMMIterationInfo {
  size_t iteration;
  double maxBoundaryDisagreement;   // max ||q_s(theta_sp, theta_sq)||_inf
  double maxConstraintViolation;    // max physical constraint violation
  double totalCost;                 // sum of partition costs
  std::vector<double> partitionCosts;
  std::vector<double> partitionEqViolations;
  std::vector<double> partitionIneqViolations;
};

/**
 * Consensus ADMM solver for partitioned constrained factor graphs.
 */
class ConsensusADMMSolver {
 public:
  using IterationCallback = std::function<void(const ADMMIterationInfo&)>;

  ConsensusADMMSolver(const PartitionedProblem& problem,
                      const ConsensusADMMParams& params = ConsensusADMMParams());

  /**
   * Run the solver. Returns the assembled full trajectory as Values.
   */
  gtsam::Values solve();

  /**
   * Return per-ADMM-iteration diagnostics (available after solve()).
   */
  const std::vector<ADMMIterationInfo>& progress() const { return progress_; }

  /**
   * Set a callback to be invoked after each ADMM iteration.
   */
  void setIterationCallback(IterationCallback cb) { callback_ = cb; }

 private:
  /**
   * Solve a single partition's constrained subproblem (inner AL-ILS),
   * including biased prior factors for boundary consensus.
   */
  gtsam::Values solvePartition(
      size_t p,
      const std::vector<BoundaryDualState>& dualStates,
      const gtsam::Values& warmStart) const;

  /**
   * Compute boundary disagreement: ||theta_sp - theta_sq|| for shared keys.
   */
  double computeBoundaryDisagreement(
      const std::vector<gtsam::Values>& partitionValues) const;

  /**
   * Update edge variables z_{(p,q),s} by averaging the two partitions' values.
   */
  void updateEdgeVariables(
      std::vector<BoundaryDualState>& dualStates,
      const std::vector<gtsam::Values>& partitionValues) const;

  /**
   * Update dual variables lambda_{(p,q),s}.
   */
  void updateDualVariables(
      std::vector<BoundaryDualState>& dualStates,
      const std::vector<gtsam::Values>& partitionValues) const;

  /**
   * Assemble a single Values object from all partition solutions,
   * using partition p's value for keys interior to p and averaging
   * at boundaries.
   */
  gtsam::Values assembleFullSolution(
      const std::vector<gtsam::Values>& partitionValues) const;

  PartitionedProblem problem_;
  ConsensusADMMParams params_;
  std::vector<ADMMIterationInfo> progress_;
  IterationCallback callback_;
};

}  // namespace pcfg
