#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <Eigen/Dense>
#include <fstream>
#include <memory>
#include <algorithm>

#include "lab02/kdl_helper.hpp"
#include "lab02/srv/solve_ik.hpp"

class IKNode : public rclcpp::Node {
public:
  IKNode() : Node("test_ik") {
    // Declare parameters
    this->declare_parameter<double>("lambda", 0.1);
    this->declare_parameter<double>("mu", 0.01);
    this->declare_parameter<bool>("use_damping", true);
    this->declare_parameter<int>("max_iterations", 200);
    this->declare_parameter<double>("pos_threshold", 0.001);   // 1 mm
    this->declare_parameter<double>("orient_threshold", 0.01); // ~0.57 deg
    this->declare_parameter<std::string>("ee_frame", "tool_link");
    this->declare_parameter<std::string>("base_frame", "world");
    this->declare_parameter<std::string>("robot_description", "");
    this->declare_parameter<std::string>("urdf_file", "");

    // Publisher for intermediate RViz states
    joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);

    // Advertise ROS 2 Service (Lab 2 Part 4 requirement)
    ik_service_ = this->create_service<lab02::srv::SolveIK>(
      "/solve_ik",
      std::bind(&IKNode::handle_ik_request, this, std::placeholders::_1, std::placeholders::_2));

    // Initialize KdlHelper from URDF string or URDF file path
    std::string urdf_xml = this->get_parameter("robot_description").as_string();
    std::string urdf_file = this->get_parameter("urdf_file").as_string();

    try {
      if (!urdf_xml.empty()) {
        kdl_helper_ = std::make_unique<lab02::KdlHelper>(urdf_xml);
      } else if (!urdf_file.empty()) {
        std::string file_content = lab02::readFile(urdf_file);
        kdl_helper_ = std::make_unique<lab02::KdlHelper>(file_content);
      } else {
        RCLCPP_WARN(this->get_logger(), "Neither 'robot_description' nor 'urdf_file' parameter set yet.");
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR(this->get_logger(), "Failed to initialize KdlHelper: %s", e.what());
    }

    RCLCPP_INFO(this->get_logger(), "IK Node initialized. Ready to solve IK requests.");
  }

  // Core Numerical IK Solver
  bool solve_ik(const Eigen::Vector3d& target_pos, const Eigen::Quaterniond& target_rot, 
                Eigen::VectorXd& q_out, const std::string& ee_frame_override = "",
                const std::string& csv_filename = "") {
    
    if (!ensure_helper_ready()) {
      return false;
    }

    std::string ee_frame = ee_frame_override.empty() ? 
                           this->get_parameter("ee_frame").as_string() : ee_frame_override;

    double lambda = this->get_parameter("lambda").as_double();
    double mu = this->get_parameter("mu").as_double();
    bool use_damping = this->get_parameter("use_damping").as_bool();
    int max_iters = this->get_parameter("max_iterations").as_int();
    double pos_thresh = this->get_parameter("pos_threshold").as_double();
    double orient_thresh = this->get_parameter("orient_threshold").as_double();

    // 1. Random initial guess q0 within joint limits via KdlHelper
    Eigen::VectorXd q = kdl_helper_->randomConfig();

    std::ofstream csv_file;
    if (!csv_filename.empty()) {
      csv_file.open(csv_filename);
      csv_file << "iteration,pos_error,orient_error\n";
    }

    bool converged = false;
    int iter = 0;
    double final_pos_err = 0.0;
    double final_orient_err = 0.0;
    const unsigned int num_joints = kdl_helper_->numJoints();

    for (iter = 0; iter < max_iters; ++iter) {
      // 2. Forward Kinematics via KdlHelper
      Eigen::Isometry3d current_pose = kdl_helper_->fk(q, ee_frame);
      Eigen::Vector3d current_pos = current_pose.translation();
      Eigen::Quaterniond current_rot(current_pose.rotation());
      current_rot.normalize();

      // 3. Compute Pose Error (expressed in World/Root Frame)
      Eigen::Vector3d pos_err = target_pos - current_pos;
      
      // Orientation error matrix: R_err = R_target * R_current^T
      Eigen::Quaterniond rot_err = target_rot * current_rot.inverse();
      Eigen::AngleAxisd angle_axis(rot_err);
      Eigen::Vector3d orient_err = angle_axis.angle() * angle_axis.axis();

      final_pos_err = pos_err.norm();
      final_orient_err = orient_err.norm();

      if (csv_file.is_open()) {
        csv_file << iter << "," << final_pos_err << "," << final_orient_err << "\n";
      }

      // 4. Convergence Check
      if (final_pos_err < pos_thresh && final_orient_err < orient_thresh) {
        converged = true;
        break;
      }

      // 5. Construct Error Twist Vector v = [pos_err; orient_err]
      Eigen::VectorXd v(6);
      v << pos_err, orient_err;

      // 6. Compute Geometric Jacobian via KdlHelper
      Eigen::MatrixXd J = kdl_helper_->jacobian(q, ee_frame);

      // 7. Compute Inverse / Damped Pseudo-Inverse J*
      Eigen::MatrixXd J_pinv(num_joints, 6);
      if (use_damping) {
        // Damped Least Squares: J* = (J^T * J + mu^2 * I)^-1 * J^T
        Eigen::MatrixXd I = Eigen::MatrixXd::Identity(num_joints, num_joints);
        J_pinv = (J.transpose() * J + mu * mu * I).ldlt().solve(J.transpose());
      } else {
        // Standard Pseudo-Inverse via COD
        J_pinv = J.completeOrthogonalDecomposition().pseudoInverse();
      }

      // 8. Update Joint Angles: q_{k+1} = q_k + lambda * J* * v
      q += lambda * J_pinv * v;

      // Clamp joint angles to physical joint limits
      const auto& lower = kdl_helper_->lowerLimits();
      const auto& upper = kdl_helper_->upperLimits();
      for (unsigned int i = 0; i < num_joints; ++i) {
        q(i) = std::clamp(q(i), lower(i), upper(i));
      }

      // 9. Publish Intermediate Configuration to RViz
      publish_joint_state(q);
      rclcpp::sleep_for(std::chrono::milliseconds(20));
    }

    q_out = q;

    if (csv_file.is_open()) csv_file.close();

    RCLCPP_INFO(this->get_logger(),
      "[RESULT] Converged: %s | Iterations: %d | Pos Error: %.6f m | Orient Error: %.6f rad",
      converged ? "YES" : "NO", iter, final_pos_err, final_orient_err);

    return converged;
  }

private:
  bool ensure_helper_ready() {
    if (kdl_helper_) return true;

    std::string urdf_xml = this->get_parameter("robot_description").as_string();
    std::string urdf_file = this->get_parameter("urdf_file").as_string();

    try {
      if (!urdf_xml.empty()) {
        kdl_helper_ = std::make_unique<lab02::KdlHelper>(urdf_xml);
        return true;
      } else if (!urdf_file.empty()) {
        std::string file_content = lab02::readFile(urdf_file);
        kdl_helper_ = std::make_unique<lab02::KdlHelper>(file_content);
        return true;
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR(this->get_logger(), "Error initializing KdlHelper: %s", e.what());
    }

    RCLCPP_ERROR(this->get_logger(), "KdlHelper is not initialized. Please set 'robot_description' or 'urdf_file'.");
    return false;
  }

  void handle_ik_request(
    const std::shared_ptr<lab02::srv::SolveIK::Request> request,
    std::shared_ptr<lab02::srv::SolveIK::Response> response)
  {
    std::string ee_frame = request->ee_frame.empty() ? 
                           this->get_parameter("ee_frame").as_string() : request->ee_frame;

    Eigen::Vector3d target_pos(
      request->target_pose.position.x,
      request->target_pose.position.y,
      request->target_pose.position.z);

    Eigen::Quaterniond target_rot(
      request->target_pose.orientation.w,
      request->target_pose.orientation.x,
      request->target_pose.orientation.y,
      request->target_pose.orientation.z);
    target_rot.normalize();

    Eigen::VectorXd q_out;
    bool success = solve_ik(target_pos, target_rot, q_out, ee_frame, "ik_convergence_log.csv");

    response->success = success;
    response->joint_state.header.stamp = this->now();

    const auto& names = kdl_helper_->jointNames();
    for (size_t i = 0; i < kdl_helper_->numJoints(); ++i) {
      response->joint_state.name.push_back(names[i]);
      response->joint_state.position.push_back(q_out(i));
    }
  }

  void publish_joint_state(const Eigen::VectorXd& q) {
    if (!kdl_helper_) return;

    sensor_msgs::msg::JointState msg;
    msg.header.stamp = this->now();
    const auto& names = kdl_helper_->jointNames();

    for (size_t i = 0; i < kdl_helper_->numJoints(); ++i) {
      msg.name.push_back(names[i]);
      msg.position.push_back(q(i));
    }
    joint_pub_->publish(msg);
  }

  std::unique_ptr<lab02::KdlHelper> kdl_helper_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Service<lab02::srv::SolveIK>::SharedPtr ik_service_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<IKNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}