/**
 * @file    OverlappingWindowPartitioner.h
 * @brief   Partitions a trajectory optimization problem into overlapping
 *          time windows for parallel ADMM solving. Implements Section II-B.
 *
 *          Each partition covers [t*_p - 1, t*_{p+1}] and the next covers
 *          [t*_p, t*_{p+2}], so that shared states x_{t*_p} and x_{t*_{p+1}}
 *          appear in both partitions. Every dynamics constraint is thus
 *          interior to exactly one partition.
 *
 * @author  Nikolas Sanderson
 */

#pragma once

#include "PartitionedProblem.h"
#include "CartpoleDynamics.h"

#include <gtsam/constrained/ConstrainedOptProblem.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

namespace pcfg {

/**
 * Partition a trajectory MPC problem into overlapping windows.
 *
 * @param T          Total horizon length
 * @param P          Number of partitions
 * @param x0         Initial state
 * @param x_goal     Goal state
 * @param params     Dynamics parameters
 * @param Q          State cost weight
 * @param R          Control cost weight
 * @param Qf         Terminal cost weight
 * @return           PartitionedProblem ready for ConsensusADMMSolver
 */
PartitionedProblem partitionCartpoleMPC(
    size_t T, size_t P,
    const gtsam::Vector4& x0, const gtsam::Vector4& x_goal,
    const CartpoleParams& params,
    const gtsam::Matrix44& Q, double R,
    const gtsam::Matrix44& Qf);

}  // namespace pcfg
