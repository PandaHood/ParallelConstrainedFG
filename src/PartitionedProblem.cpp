/**
 * @file    PartitionedProblem.cpp
 * @author  Nikolas Sanderson
 */

#include "PartitionedProblem.h"

namespace pcfg {

std::vector<BoundaryDualState> PartitionedProblem::initializeDualState() const {
  std::vector<BoundaryDualState> states(boundaries_.size());

  for (size_t b = 0; b < boundaries_.size(); b++) {
    const auto& boundary = boundaries_[b];
    auto& state = states[b];
    state.beta = 1.0;

    // Initialize edge variables from partition P's initial values
    const auto& partP = partitions_[boundary.partitionP];
    for (gtsam::Key key : boundary.sharedKeys) {
      if (partP.initialValues.exists(key)) {
        state.edgeVariables.insert(key, partP.initialValues.at(key));
      }
      // Initialize dual variables to zero
      size_t dim = sharedKeyDim(key);
      state.lambda[key] = gtsam::Vector::Zero(dim);
    }
  }

  return states;
}

size_t PartitionedProblem::sharedKeyDim(gtsam::Key key) const {
  for (const auto& part : partitions_) {
    if (part.initialValues.exists(key)) {
      return part.initialValues.at(key).dim();
    }
  }
  throw std::runtime_error("Key not found in any partition: " +
                           gtsam::DefaultKeyFormatter(key));
}

}  // namespace pcfg
