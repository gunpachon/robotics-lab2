#pragma once

#include <memory>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <kdl/tree.hpp>
#include <kdl/treefksolverpos_recursive.hpp>
#include <kdl/treejnttojacsolver.hpp>

namespace lab02
{

// Wraps a KDL tree built from a URDF string. All joint vectors q are indexed
// like the KDL tree: q[i] belongs to jointNames()[i].
class KdlHelper
{
public:
  explicit KdlHelper(const std::string & urdf_xml);

  unsigned int numJoints() const {return tree_.getNrOfJoints();}
  const std::string & rootFrame() const {return root_frame_;}
  const std::vector<std::string> & jointNames() const {return joint_names_;}
  const Eigen::VectorXd & lowerLimits() const {return lower_;}
  const Eigen::VectorXd & upperLimits() const {return upper_;}

  // Pose of `frame` expressed in the root frame of the tree
  Eigen::Isometry3d fk(const Eigen::VectorXd & q, const std::string & frame);

  // 6 x n Jacobian of `frame`: rows are [vx vy vz wx wy wz], expressed in the
  // root frame, with the origin of `frame` as reference point
  Eigen::MatrixXd jacobian(const Eigen::VectorXd & q, const std::string & frame);

  // Uniformly random configuration within the joint limits
  Eigen::VectorXd randomConfig();

private:
  KDL::Tree tree_;
  std::string root_frame_;
  std::unique_ptr<KDL::TreeFkSolverPos_recursive> fk_solver_;
  std::unique_ptr<KDL::TreeJntToJacSolver> jac_solver_;
  std::vector<std::string> joint_names_;
  Eigen::VectorXd lower_;
  Eigen::VectorXd upper_;
  std::mt19937 rng_;
};

// Reads a whole file (e.g. the URDF written by the launch file) into a string
std::string readFile(const std::string & path);

}  // namespace lab02
