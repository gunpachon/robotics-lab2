#include "lab02/kdl_helper.hpp"

#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include <kdl/jntarray.hpp>
#include <kdl/jacobian.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf/model.h>

namespace lab02
{

KdlHelper::KdlHelper(const std::string & urdf_xml)
: rng_(std::random_device{}())
{
  if (!kdl_parser::treeFromString(urdf_xml, tree_)) {
    throw std::runtime_error("Cannot parse the URDF into a KDL tree");
  }
  urdf::Model model;
  if (!model.initString(urdf_xml)) {
    throw std::runtime_error("Cannot parse the URDF model");
  }
  root_frame_ = GetTreeElementSegment(tree_.getRootSegment()->second).getName();

  const unsigned int n = tree_.getNrOfJoints();
  joint_names_.resize(n);
  // Default range for continuous joints (no limits in the URDF)
  lower_ = Eigen::VectorXd::Constant(n, -M_PI);
  upper_ = Eigen::VectorXd::Constant(n, M_PI);

  for (const auto & [name, element] : tree_.getSegments()) {
    const KDL::Joint & joint = GetTreeElementSegment(element).getJoint();
    if (joint.getType() == KDL::Joint::None) {
      continue;
    }
    const unsigned int idx = GetTreeElementQNr(element);
    joint_names_[idx] = joint.getName();
    const auto urdf_joint = model.getJoint(joint.getName());
    if (urdf_joint && urdf_joint->limits && urdf_joint->type != urdf::Joint::CONTINUOUS) {
      lower_[idx] = urdf_joint->limits->lower;
      upper_[idx] = urdf_joint->limits->upper;
    }
  }

  fk_solver_ = std::make_unique<KDL::TreeFkSolverPos_recursive>(tree_);
  jac_solver_ = std::make_unique<KDL::TreeJntToJacSolver>(tree_);
}

Eigen::Isometry3d KdlHelper::fk(const Eigen::VectorXd & q, const std::string & frame)
{
  KDL::JntArray q_kdl(numJoints());
  q_kdl.data = q;
  KDL::Frame pose;
  if (fk_solver_->JntToCart(q_kdl, pose, frame) < 0) {
    throw std::runtime_error("FK solver failed for frame '" + frame + "'");
  }

  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() << pose.p.x(), pose.p.y(), pose.p.z();
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      T.linear()(r, c) = pose.M(r, c);
    }
  }
  return T;
}

Eigen::MatrixXd KdlHelper::jacobian(const Eigen::VectorXd & q, const std::string & frame)
{
  KDL::JntArray q_kdl(numJoints());
  q_kdl.data = q;
  KDL::Jacobian jac(numJoints());
  if (jac_solver_->JntToJac(q_kdl, jac, frame) < 0) {
    throw std::runtime_error("Jacobian solver failed for frame '" + frame + "'");
  }
  // KDL::Jacobian already stores its values in an Eigen 6 x n matrix
  return jac.data;
}

Eigen::VectorXd KdlHelper::randomConfig()
{
  Eigen::VectorXd q(numJoints());
  for (unsigned int i = 0; i < numJoints(); ++i) {
    q[i] = std::uniform_real_distribution<double>(lower_[i], upper_[i])(rng_);
  }
  return q;
}

std::string readFile(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("Cannot open file: '" + path + "'");
  }
  std::stringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

}  // namespace lab02
