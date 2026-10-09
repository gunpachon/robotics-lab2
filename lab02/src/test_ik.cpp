#include <algorithm>
#include <chrono>
#include <fstream>
#include <memory>
#include <string>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "lab02/kdl_helper.hpp"
#include "lab02/srv/solve_ik.hpp"

class TestIk : public rclcpp::Node
{
public:
  TestIk()
  : Node("test_ik")
  {
    const std::string urdf_file = declare_parameter<std::string>("urdf_file", "");
    default_ee_frame_ = declare_parameter<std::string>("ee_frame", "tool_link");
    lambda_ = declare_parameter<double>("lambda", 0.1);
    use_damping_ = declare_parameter<bool>("use_damping", true);
    damping_ = declare_parameter<double>("damping", 0.01);
    max_iterations_ = declare_parameter<int>("max_iterations", 500);
    pos_threshold_ = declare_parameter<double>("pos_threshold", 1e-3);
    orient_threshold_ = declare_parameter<double>("orient_threshold", 1e-2);
    clamp_to_limits_ = declare_parameter<bool>("clamp_to_limits", true);
    step_delay_ms_ = declare_parameter<int>("step_delay_ms", 20);
    csv_file_ = declare_parameter<std::string>("csv_file", "");

    kdl_ = std::make_unique<lab02::KdlHelper>(lab02::readFile(urdf_file));

    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("ik_joint_states", 10);
    service_ = create_service<lab02::srv::SolveIK>(
      "solve_ik",
      [this](
        const std::shared_ptr<lab02::srv::SolveIK::Request> request,
        std::shared_ptr<lab02::srv::SolveIK::Response> response) {
        handleRequest(*request, *response);
      });

    publishJointState(kdl_->randomConfig());
    RCLCPP_INFO(get_logger(), "IK solver ready: %u joints, root frame '%s'",
      kdl_->numJoints(), kdl_->rootFrame().c_str());
  }

private:
  struct Result
  {
    Eigen::VectorXd q;
    bool converged = false;
    int iterations = 0;
    double pos_error = 0.0;
    double orient_error = 0.0;
  };

  void handleRequest(
    const lab02::srv::SolveIK::Request & request,
    lab02::srv::SolveIK::Response & response)
  {
    const std::string ee_frame = request.ee_frame.empty() ? default_ee_frame_ : request.ee_frame;

    const auto & p = request.target_pose.position;
    const auto & o = request.target_pose.orientation;
    Eigen::Isometry3d T_goal = Eigen::Isometry3d::Identity();
    T_goal.translation() << p.x, p.y, p.z;
    T_goal.linear() = Eigen::Quaterniond(o.w, o.x, o.y, o.z).normalized().toRotationMatrix();

    Result result;
    try {
      result = solve(ee_frame, T_goal);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "%s", e.what());
      response.success = false;
      return;
    }

    response.success = result.converged;
    response.iterations = result.iterations;
    response.position_error = result.pos_error;
    response.orientation_error = result.orient_error;
    response.joint_state = toJointState(result.q);

    RCLCPP_INFO(get_logger(),
      "%s after %d iterations: position error %.6f m, orientation error %.6f rad",
      result.converged ? "Converged" : "Did NOT converge", result.iterations,
      result.pos_error, result.orient_error);
  }

  Result solve(const std::string & ee_frame, const Eigen::Isometry3d & T_goal)
  {
    const unsigned int n = kdl_->numJoints();
    std::ofstream csv;
    if (!csv_file_.empty()) {
      csv.open(csv_file_);
      csv << "iteration,pos_error,orient_error\n";
    }

    Result result;
    result.q = kdl_->randomConfig();

    for (result.iterations = 0; result.iterations < max_iterations_; ++result.iterations) {
      const Eigen::Isometry3d T_current = kdl_->fk(result.q, ee_frame);

      const Eigen::Vector3d pos_error = T_goal.translation() - T_current.translation();
      const Eigen::AngleAxisd rot_error(T_goal.linear() * T_current.linear().transpose());
      const Eigen::Vector3d orient_error = rot_error.angle() * rot_error.axis();

      result.pos_error = pos_error.norm();
      result.orient_error = orient_error.norm();
      if (csv.is_open()) {
        csv << result.iterations << "," << result.pos_error << "," << result.orient_error << "\n";
      }

      if (result.pos_error < pos_threshold_ && result.orient_error < orient_threshold_) {
        result.converged = true;
        break;
      }

      Eigen::VectorXd v(6);
      v << pos_error, orient_error;

      const Eigen::MatrixXd J = kdl_->jacobian(result.q, ee_frame);
      Eigen::MatrixXd J_pinv;
      if (use_damping_) {
        const Eigen::MatrixXd I = Eigen::MatrixXd::Identity(n, n);
        J_pinv = (J.transpose() * J + damping_ * damping_ * I).ldlt().solve(J.transpose());
      } else {
        J_pinv = J.completeOrthogonalDecomposition().pseudoInverse();
      }

      result.q += lambda_ * J_pinv * v;
      if (clamp_to_limits_) {
        result.q = result.q.cwiseMax(kdl_->lowerLimits()).cwiseMin(kdl_->upperLimits());
      }

      publishJointState(result.q);
      rclcpp::sleep_for(std::chrono::milliseconds(step_delay_ms_));
    }

    publishJointState(result.q);
    return result;
  }

  sensor_msgs::msg::JointState toJointState(const Eigen::VectorXd & q)
  {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = now();
    msg.name = kdl_->jointNames();
    msg.position.assign(q.data(), q.data() + q.size());
    return msg;
  }

  void publishJointState(const Eigen::VectorXd & q)
  {
    joint_pub_->publish(toJointState(q));
  }

  std::unique_ptr<lab02::KdlHelper> kdl_;
  std::string default_ee_frame_;
  double lambda_;
  bool use_damping_;
  double damping_;
  int max_iterations_;
  double pos_threshold_;
  double orient_threshold_;
  bool clamp_to_limits_;
  int step_delay_ms_;
  std::string csv_file_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Service<lab02::srv::SolveIK>::SharedPtr service_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TestIk>());
  rclcpp::shutdown();
  return 0;
}
