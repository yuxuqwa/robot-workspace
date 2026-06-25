#pragma once

#include <iostream>
#include <boost/program_options.hpp>
#include <yaml-cpp/yaml.h>
#include <filesystem>

namespace param
{

inline struct Config
{
    int domain_id;
    std::string interface;
    int robot_id;
    std::string robot;
    float print_rate = 10.0f;
    std::string cmd = "rt/low_cmd";
    std::string state_topic = "rt/low_state";
    std::string slots_str;
} config;

/* ---------- Command Line Parameters ---------- */
namespace po = boost::program_options;

//※ This function must be called at the beginning of main() function
inline po::variables_map helper(int argc, char** argv)
{
    po::options_description desc("Unitree Mujoco");
    desc.add_options()
        ("help,h", "Show help message")
        ("domain_id,i", po::value<int>(&config.domain_id)->default_value(0), "DDS domain ID; -i 0")
        ("network,n", po::value<std::string>(&config.interface)->default_value("lo"), "DDS network interface; -n eth0")
        ("robot_id,r", po::value<int>(&config.robot_id)->default_value(6), "Robot ID; -r 0")
        ("robot,r", po::value<std::string>(&config.robot)->default_value("lyenbot"), "Robot type; -r lyenbot")
        ("print_rate,p", po::value<float>(&config.print_rate)->default_value(10.0f), "Print rate; -p 10.0")
        ("cmd,c", po::value<std::string>(&config.cmd)->default_value("rt/low_cmd"), "Command; -c rt/low_cmd")
        ("state_topic,t", po::value<std::string>(&config.state_topic)->default_value("rt/low_state"), "State topic; -t rt/low_state")
        ("slots,s", po::value<std::string>(&config.slots_str), "DDS slots (comma separated); -s 0,1,2,3")
    ;

    po::variables_map vm;
    po::store(po::parse_command_line(argc, argv, desc), vm);
    po::notify(vm);

    if (vm.count("help"))
    {
        std::cout << desc << std::endl;
        exit(0);
    }

    return vm;
}


std::set<int> ParseSlots(const std::string& slot_str) {
  std::set<int> slots;
  if (slot_str.empty() || slot_str == "all") {
    return slots;  // Empty means show first 4
  }

  size_t pos = 0;
  while (pos < slot_str.length()) {
    size_t comma_pos = slot_str.find(',', pos);
    std::string part = slot_str.substr(pos, comma_pos - pos);

    size_t dash_pos = part.find('-');
    if (dash_pos != std::string::npos) {
      // Range format: 0-5
      int start = std::stoi(part.substr(0, dash_pos));
      int end = std::stoi(part.substr(dash_pos + 1));
      for (int i = start; i <= end; ++i) {
        slots.insert(i);
      }
    } else {
      // Single number
      slots.insert(std::stoi(part));
    }

    if (comma_pos == std::string::npos) {
      break;
    }
    pos = comma_pos + 1;
  }
  return slots;
}


}
