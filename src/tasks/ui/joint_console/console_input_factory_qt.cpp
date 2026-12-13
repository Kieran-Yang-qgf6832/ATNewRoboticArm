#include "ui/joint_console/console_input_factory.hpp"

#include "ui/joint_console/qt_console_input.hpp"

std::unique_ptr<IConsoleInput> create_qt_console_input(const std::vector<std::string>& joint_names,
                                                       const std::vector<double>& joint_min,
                                                       const std::vector<double>& joint_max, double max_step_rad,
                                                       double default_duration) {
    return std::make_unique<QtConsoleInput>(joint_names, joint_min, joint_max, max_step_rad, default_duration);
}