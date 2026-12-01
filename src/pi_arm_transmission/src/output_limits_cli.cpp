#include "pi_arm_transmission/config_loader.hpp"

#include <exception>
#include <iomanip>
#include <iostream>
#include <string_view>

int main(int argc, char ** argv)
{
  const bool theoretical = argc == 3 && std::string_view(argv[1]) == "--theoretical";
  if (argc != 2 && !theoretical) {
    std::cerr << "usage: pi_arm_output_limits [--theoretical] CABLE_YAML\n";
    return 2;
  }
  try {
    const auto model = pi_arm_transmission::load_cable_kinematics_with_limits(argv[argc - 1]);
    if (theoretical && !model.theoretical_output_limits) {
      std::cerr << "theoretical limits require output_limits.joint_limits_from\n";
      return 1;
    }
    const auto & limits = theoretical ?
      *model.theoretical_output_limits : model.parameters.output_limits;
    std::cout << std::setprecision(17);
    for (const auto & limit : limits) {
      std::cout << limit.lower_position_rad << ' ' << limit.upper_position_rad << '\n';
    }
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
  return 0;
}
