#ifndef EC_CONTROLLER_MIMIC_POLICY_H_
#define EC_CONTROLLER_MIMIC_POLICY_H_

#include <array>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <onnxruntime_cxx_api.h>

namespace ec::mimic
{
constexpr size_t kMaxJoints = 29, kLegacyJoints = 25;
constexpr size_t kLegacyHistory = 10, kFuture = 10, kLegacyGoalSize = 600;
using Joints = Eigen::Matrix<double, kMaxJoints, 1>;
using Action = std::array<float, kMaxJoints>;

struct Sample
{
  Joints position{Joints::Zero()}, velocity{Joints::Zero()};
  Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  double root_height{std::numeric_limits<double>::quiet_NaN()};
  Eigen::Vector3d body_linear_velocity{Eigen::Vector3d::Constant(
    std::numeric_limits<double>::quiet_NaN())};
  bool valid() const;
  bool hasOdometry() const;
};

struct Frame
{
  Eigen::Vector3d root_position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  Joints position{Joints::Zero()}, velocity{Joints::Zero()};
  Eigen::Vector3d linear_velocity{Eigen::Vector3d::Zero()};
  Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};
};

struct Metadata
{
  std::vector<std::string> joints;
  Joints default_position, kp, kd, scale, lower, upper;
  double control_dt{0.02};
  double stand_height{0.68};
  size_t goal_size{kLegacyGoalSize};
  size_t reference_stride{1};
  bool training_contract{false};
  bool requires_odometry{false};
  bool anchor_obs{false};
  bool clip_joint_targets{true};
  std::array<size_t, 3> waist_indices{};
};

Eigen::Matrix3d projectedYaw(const Eigen::Quaterniond & orientation);

// No ROS or hardware access: the same engine is exercised by offline replay.
class Policy
{
public:
  Policy() = default;
  Policy(const Policy &) = delete;
  Policy & operator=(const Policy &) = delete;
  // Cached ONNX tensors refer to this object's buffers.
  Policy(Policy &&) = delete;
  Policy & operator=(Policy &&) = delete;
  void load(const std::string & model, const std::string & controllers_file, const std::string & motion);
  void reset(const Sample & sample, bool align_heading = true);
  // Override the next inference horizon (infer at index 0), preserving loaded
  // motion frames for the controller's reference scheduling thread.
  void setReference(const std::array<Frame, kFuture> & horizon);
  Action infer(const Sample & sample, size_t frame);
  Joints target() const;
  const Metadata & metadata() const {return metadata_;}
  const Frame & frame(size_t index) const {return frames_.at(index);}
  size_t frameCount() const {return frames_.size();}
  const std::vector<float> & observations() const {return observations_;}
  const std::vector<float> & command() const {return command_;}

private:
  void buildObservation(const Sample & sample, size_t frame);
  Eigen::Matrix3d torsoRotation(const Eigen::Quaterniond & root, const Joints & position) const;
  Metadata metadata_;
  std::vector<Frame> frames_;
  std::array<Frame, kFuture> reference_{};
  bool external_reference_{false};
  std::vector<Sample> history_;
  std::vector<Action> actions_;
  Action last_action_{};
  Eigen::Matrix3d heading_offset_{Eigen::Matrix3d::Identity()};
  Joints applied_{Joints::Zero()};
  std::vector<float> observations_, command_, training_input_;
  // The training ONNX uses time_step only for its auxiliary motion outputs.
  float time_step_{0.f};
  bool reset_{false};
  Ort::Env env_{ORT_LOGGING_LEVEL_WARNING, "Hunter130SuperMimic"};
  Ort::Session session_{nullptr};
  Ort::MemoryInfo memory_{Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)};
  Action output_buffer_{};
  std::array<Ort::Value, 2> inputs_{Ort::Value{nullptr}, Ort::Value{nullptr}};
  Ort::Value output_{nullptr};
};
}  // namespace ec::mimic
#endif  // EC_CONTROLLER_MIMIC_POLICY_H_
