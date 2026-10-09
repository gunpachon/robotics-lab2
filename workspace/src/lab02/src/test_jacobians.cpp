#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>

#include "lab02/kdl_helper.hpp"

// Prints the end-effector pose and Jacobian for a set of test configurations.
// TODO(part 3): compare these against the analytical Jacobian.
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("test_jacobians");

  const std::string urdf_file = node->declare_parameter<std::string>("urdf_file", "");
  const std::string ee_frame = node->declare_parameter<std::string>("ee_frame", "tool_link");

  lab02::KdlHelper kdl(lab02::readFile(urdf_file));
  const unsigned int n = kdl.numJoints();

  std::ostringstream info;
  info << "KDL tree root '" << kdl.rootFrame() << "', " << n << " joints:";
  for (unsigned int i = 0; i < n; ++i) {
    info << "\n  q[" << i << "] = " << kdl.jointNames()[i]
         << "  [" << kdl.lowerLimits()[i] << ", " << kdl.upperLimits()[i] << "]";
  }
  RCLCPP_INFO(node->get_logger(), "%s", info.str().c_str());

  // Test configurations: all zeros, then each joint at +pi/2 on its own, then a random one
  std::vector<Eigen::VectorXd> configs;
  configs.push_back(Eigen::VectorXd::Zero(n));
  for (unsigned int i = 0; i < n; ++i) {
    Eigen::VectorXd q = Eigen::VectorXd::Zero(n);
    q[i] = M_PI / 2.0;
    configs.push_back(q);
  }
  configs.push_back(kdl.randomConfig());

  const Eigen::IOFormat fmt(4, 0, ", ", "\n", "    [", "]");
  for (const auto & q : configs) {
    const Eigen::Isometry3d T = kdl.fk(q, ee_frame);
    const Eigen::MatrixXd J = kdl.jacobian(q, ee_frame);

    std::ostringstream out;
    out << "\nq = " << q.transpose().format(Eigen::IOFormat(4, 0, ", ", "", "", "", "[", "]"))
        << "\n  " << ee_frame << " position in " << kdl.rootFrame() << ": "
        << T.translation().transpose()
        << "\n  J (rows: vx vy vz wx wy wz, in " << kdl.rootFrame() << "):\n"
        << J.format(fmt);
    RCLCPP_INFO(node->get_logger(), "%s", out.str().c_str());
  }

  rclcpp::shutdown();
  return 0;
}
