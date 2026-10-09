#include <algorithm>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>

#include "lab02/kdl_helper.hpp"

namespace
{
constexpr double kL1 = 0.9;
constexpr double kL2 = 1.0;

Eigen::Vector3d rrbotPosition(const Eigen::VectorXd & q)
{
  const double q12 = q[0] + q[1];
  return {kL1 * std::sin(q[0]) + kL2 * std::sin(q12), 0.2,
    1.95 + kL1 * std::cos(q[0]) + kL2 * std::cos(q12)};
}

Eigen::MatrixXd rrbotJacobian(const Eigen::VectorXd & q)
{
  const double c1 = std::cos(q[0]), s1 = std::sin(q[0]);
  const double c12 = std::cos(q[0] + q[1]), s12 = std::sin(q[0] + q[1]);

  Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, 2);
  J(0, 0) = kL1 * c1 + kL2 * c12;
  J(0, 1) = kL2 * c12;
  J(2, 0) = -kL1 * s1 - kL2 * s12;
  J(2, 1) = -kL2 * s12;
  J(4, 0) = 1.0;
  J(4, 1) = 1.0;
  return J;
}

Eigen::MatrixXd changeBase(const Eigen::MatrixXd & J, const Eigen::Matrix3d & R)
{
  Eigen::MatrixXd out(6, J.cols());
  out.topRows(3) = R * J.topRows(3);
  out.bottomRows(3) = R * J.bottomRows(3);
  return out;
}

}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("test_jacobians");

  const std::string urdf_file = node->declare_parameter<std::string>("urdf_file", "");
  const std::string ee_frame = node->declare_parameter<std::string>("ee_frame", "tool_link");

  lab02::KdlHelper kdl(lab02::readFile(urdf_file));
  const unsigned int n = kdl.numJoints();
  const bool compare = n == 2 && ee_frame == "tool_link";

  std::ostringstream info;
  info << "KDL tree root '" << kdl.rootFrame() << "', " << n << " joints:";
  for (unsigned int i = 0; i < n; ++i) {
    info << "\n  q[" << i << "] = " << kdl.jointNames()[i]
         << "  [" << kdl.lowerLimits()[i] << ", " << kdl.upperLimits()[i] << "]";
  }
  RCLCPP_INFO(node->get_logger(), "%s", info.str().c_str());

  std::vector<Eigen::VectorXd> configs;
  configs.push_back(Eigen::VectorXd::Zero(n));
  for (unsigned int i = 0; i < n; ++i) {
    Eigen::VectorXd q = Eigen::VectorXd::Zero(n);
    q[i] = M_PI / 2.0;
    configs.push_back(q);
  }
  if (compare) {
    configs.push_back((Eigen::VectorXd(2) << M_PI / 4.0, -M_PI / 4.0).finished());
    configs.push_back((Eigen::VectorXd(2) << -M_PI / 3.0, M_PI / 2.0).finished());
    configs.push_back((Eigen::VectorXd(2) << M_PI / 2.0, 3.0).finished());
  }
  for (int i = 0; i < 3; ++i) {
    configs.push_back(kdl.randomConfig());
  }

  const Eigen::IOFormat mat_fmt(4, 0, ", ", "\n", "    [", "]");
  const Eigen::IOFormat vec_fmt(4, 0, ", ", "", "", "", "[", "]");
  double worst_error = 0.0;

  for (const auto & q : configs) {
    const Eigen::Isometry3d T = kdl.fk(q, ee_frame);
    const Eigen::MatrixXd J = kdl.jacobian(q, ee_frame);
    const Eigen::MatrixXd J_tool = changeBase(J, T.linear().transpose());

    std::ostringstream out;
    out << "\nq = " << q.transpose().format(vec_fmt)
        << "\n  " << ee_frame << " position in " << kdl.rootFrame() << ": "
        << T.translation().transpose().format(vec_fmt)
        << "\n  J from KDL (rows: vx vy vz wx wy wz, expressed in " << kdl.rootFrame() << "):\n"
        << J.format(mat_fmt)
        << "\n  J expressed in " << ee_frame << " (changed base):\n"
        << J_tool.format(mat_fmt);

    if (compare) {
      const Eigen::MatrixXd J_analytic = rrbotJacobian(q);
      const double pos_error = (T.translation() - rrbotPosition(q)).norm();
      const double jac_error = (J - J_analytic).cwiseAbs().maxCoeff();
      worst_error = std::max({worst_error, pos_error, jac_error});
      out << "\n  J analytical:\n" << J_analytic.format(mat_fmt)
          << "\n  position error = " << pos_error << ", max |J_kdl - J_analytic| = " << jac_error;
    }
    RCLCPP_INFO(node->get_logger(), "%s", out.str().c_str());
  }

  if (compare) {
    if (worst_error < 1e-9) {
      RCLCPP_INFO(node->get_logger(),
        "PASS: KDL matches the analytical model for all %zu configurations (max error %.2e)",
        configs.size(), worst_error);
    } else {
      RCLCPP_ERROR(node->get_logger(),
        "FAIL: KDL differs from the analytical model (max error %.2e)", worst_error);
    }
  }

  rclcpp::shutdown();
  return 0;
}
