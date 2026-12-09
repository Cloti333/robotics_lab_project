#include "kuka_control/kdl_model.hpp"

#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf/model.h>

namespace kuka_control
{

bool build_chain(
  const std::string & urdf_xml, const std::string & base_link, const std::string & tip_link,
  KDL::Chain & chain, std::vector<JointLimits> & limits, std::string & error)
{
  urdf::Model model;
  if (!model.initString(urdf_xml)) {
    error = "could not parse the URDF";
    return false;
  }
  KDL::Tree tree;
  if (!kdl_parser::treeFromUrdfModel(model, tree)) {
    error = "could not build a KDL tree from the URDF";
    return false;
  }
  chain = KDL::Chain();
  if (!tree.getChain(base_link, tip_link, chain)) {
    error = "no KDL chain between '" + base_link + "' and '" + tip_link + "'";
    return false;
  }

  limits.clear();
  for (const auto & name : chain_joint_names(chain)) {
    JointLimits lim;
    lim.name = name;
    auto joint = model.getJoint(name);
    if (joint && joint->limits) {
      if (joint->type != urdf::Joint::CONTINUOUS) {
        lim.lower = joint->limits->lower;
        lim.upper = joint->limits->upper;
      }
      if (joint->limits->velocity > 0.0) {lim.velocity = joint->limits->velocity;}
      if (joint->limits->effort > 0.0) {lim.effort = joint->limits->effort;}
    }
    limits.push_back(lim);
  }
  return true;
}

std::vector<std::string> chain_joint_names(const KDL::Chain & chain)
{
  std::vector<std::string> names;
  for (unsigned int i = 0; i < chain.getNrOfSegments(); ++i) {
    const auto & joint = chain.getSegment(i).getJoint();
    if (joint.getType() != KDL::Joint::None) {
      names.push_back(joint.getName());
    }
  }
  return names;
}

}  // namespace kuka_control
