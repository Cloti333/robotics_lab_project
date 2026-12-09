// Shared helpers to build a KDL chain (and joint limits) from a URDF string.
#pragma once

#include <string>
#include <vector>

#include <kdl/chain.hpp>
#include <kdl/frames.hpp>
#include <kdl/jntarray.hpp>

namespace kuka_control
{

struct JointLimits
{
  std::string name;
  double lower{-1e9};
  double upper{1e9};
  double velocity{1e9};
  double effort{1e9};
};

/// Extract the chain base_link -> tip_link and the limits of its movable joints.
/// Returns false and fills `error` on failure.
bool build_chain(
  const std::string & urdf_xml, const std::string & base_link, const std::string & tip_link,
  KDL::Chain & chain, std::vector<JointLimits> & limits, std::string & error);

/// Names of the movable joints of a chain, in order from base to tip.
std::vector<std::string> chain_joint_names(const KDL::Chain & chain);

}  // namespace kuka_control
