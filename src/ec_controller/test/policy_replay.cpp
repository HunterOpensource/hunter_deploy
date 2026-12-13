// Exercise the same native inference code and runtime as the ROS controllers, offline.
#include "ec_controller/AmpPolicy.h"
#include "ec_controller/MimicPolicy.h"

#include <yaml-cpp/yaml.h>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace fs = std::filesystem;

int main(int argc, char ** argv)
{
  if (argc < 2) {return 1;}
  std::cout << std::setprecision(12);
  for (int i = 1; i < argc; ++i) {
    const fs::path bundle(argv[i]);
    const auto amp = YAML::LoadFile((bundle / "amp.yaml").string())["amp_model"]["ros__parameters"];
    const auto names = amp["joint_names"].as<std::vector<std::string>>();
    ec::amp::Sample state;
    std::vector<double> scales;
    for (const auto & name : names) {
      const auto joint = amp["joints"][name];
      state.position.push_back(joint["default_position"].as<double>());
      state.velocity.push_back(0.);
      scales.push_back(joint["action_scale"].as<double>());
    }
    ec::amp::Policy walk;
    walk.load(bundle / "amp.onnx", state.position, scales, amp["history_length"].as<size_t>());
    auto previous = state.position;
    previous.front() += scales.front();
    walk.seedPreviousTarget(previous);
    walk.infer(state);
    if (walk.observations().at(9 + 2 * names.size()) != 1.f) {
      throw std::runtime_error("Idle handover lost the preceding target");
    }
    walk.reset();
    state.command = {.06, -.05, .09};
    for (int step = 0; step < 5; ++step) {walk.infer(state);}
    std::cout << bundle.filename().string() << " amp";
    for (const auto value : walk.target()) {std::cout << " " << value;}
    std::cout << "\n";

    ec::mimic::Policy policy;
    for (const std::string kind : {"mimic", "skills"}) {
      const auto file = bundle / (kind + ".yaml");
      const auto cfg = YAML::LoadFile(file.string())["mimic_controller"]["ros__parameters"];
      const auto model = bundle / cfg["policy_path"].as<std::string>();
      const auto run = [&](const fs::path & path) {
          policy.load(model, file, path);
          if (policy.metadata().joints != names) {throw std::runtime_error("Joint order mismatch");}
          ec::mimic::Sample sample;
          sample.position = policy.metadata().default_position;
          policy.reset(sample, false, &sample.position);
          for (const size_t index : {size_t{0}, policy.frameCount() / 2, policy.frameCount() - 1}) {
            policy.infer(sample, index);
            if (!policy.target().allFinite()) {throw std::runtime_error("Invalid target");}
            if (index == 0) {
              std::cout << bundle.filename().string() << " " << kind << " " << path.stem().string();
              for (const auto value : policy.target().head(names.size()).eval()) {std::cout << " " << value;}
              std::cout << "\n";
            }
          }
        };
      if (kind == "mimic") {
        run(bundle / cfg["motion_path"].as<std::string>());
      } else {
        const auto library = YAML::LoadFile((bundle.parent_path() / "library.json").string());
        for (const auto & clip : library) {
          run(bundle / "motions" / (clip["key"].as<std::string>() + ".csv"));
        }
      }
    }
  }
}
