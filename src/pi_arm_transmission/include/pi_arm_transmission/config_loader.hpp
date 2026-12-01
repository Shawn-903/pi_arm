#pragma once

#include "pi_arm_transmission/cable_kinematics_config.hpp"

#include <optional>
#include <string>

namespace pi_arm_transmission
{

struct LoadedCableKinematics
{
  CableKinematicsParameters parameters;
  std::optional<std::array<OutputPositionLimits, 6>> theoretical_output_limits;
};

LoadedCableKinematics load_cable_kinematics_with_limits(const std::string & path);
CableKinematicsParameters load_cable_kinematics_config(const std::string & path);

}  // namespace pi_arm_transmission
