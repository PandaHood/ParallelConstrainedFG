/**
 * @file    PartitionedProblem.h
 * @brief   Data structures for a partitioned constrained factor graph.
 *          Each partition holds a local ConstrainedOptProblem plus metadata
 *          about shared boundary variables with neighboring partitions.
 * @author  Nikolas Sanderson
 */

#pragma once

#include <gtsam/constrained/ConstrainedOptProblem.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/inference/Key.h>

#include <vector>
#include <map>
#include <set>
#include <utility>

namespace pcfg {

/**
 * A boundary between two partitions, defined by a pair of partition indices
 * and the set of shared variable keys.
 */
struct Boundary {
  size_t partitionP;   // first partition index
  size_t partitionQ;   // second partition index
  std::vector<gtsam::Key> sharedKeys;  // keys shared at this boundary

  Boundary() = default;
  Boundary(size_t p, size_t q, const std::vector<gtsam::Key>& keys)
      : partitionP(p), partitionQ(q), sharedKeys(keys) {}
};

/**
 * ADMM dual state for a single boundary edge.
 * Stores per-boundary: edge variables z, dual variables lambda, penalty beta.
 */
struct BoundaryDualState {
  // Edge variables z_{(p,q),s} for each shared key
  gtsam::Values edgeVariables;

  // Dual variables lambda_{(p,q),s} for each shared key
  std::map<gtsam::Key, gtsam::Vector> lambda;

  // Penalty parameter beta_{(p,q)}
  double beta = 1.0;
};

/**
 * A single partition in the partitioned problem.
 */
struct Partition {
  size_t index;

  // The local constrained optimization problem
  gtsam::ConstrainedOptProblem problem;

  // Initial values for variables in this partition
  gtsam::Values initialValues;

  // Time step range [startStep, endStep] (inclusive)
  size_t startStep = 0;
  size_t endStep = 0;

  // Neighbor partition indices
  std::set<size_t> neighbors;

  // Keys that are shared with other partitions
  std::set<gtsam::Key> sharedKeys;
};

/**
 * Complete description of a partitioned constrained factor graph problem.
 */
class PartitionedProblem {
 public:
  PartitionedProblem() = default;

  // Access
  size_t numPartitions() const { return partitions_.size(); }
  size_t numBoundaries() const { return boundaries_.size(); }

  const Partition& partition(size_t p) const { return partitions_.at(p); }
  Partition& partition(size_t p) { return partitions_.at(p); }

  const Boundary& boundary(size_t b) const { return boundaries_.at(b); }
  const std::vector<Boundary>& boundaries() const { return boundaries_; }
  const std::vector<Partition>& partitions() const { return partitions_; }

  // Building
  void addPartition(const Partition& p) { partitions_.push_back(p); }
  void addBoundary(const Boundary& b) { boundaries_.push_back(b); }

  /**
   * Initialize ADMM dual state for all boundaries from the initial values.
   */
  std::vector<BoundaryDualState> initializeDualState() const;

  /**
   * Get the dimension of a shared key by looking it up in partition values.
   */
  size_t sharedKeyDim(gtsam::Key key) const;

 private:
  std::vector<Partition> partitions_;
  std::vector<Boundary> boundaries_;
};

}  // namespace pcfg
