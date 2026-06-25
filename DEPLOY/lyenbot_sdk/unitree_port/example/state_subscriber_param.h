#pragma once

#include <iostream>
#include <boost/program_options.hpp>
#include <yaml-cpp/yaml.h>
#include <filesystem>

namespace param
{

inline struct SimulationConfig
{
    std::string robot;

    int domain_id;
    std::string interface;

    float print_rate = 10.0f;
    std::string topic = "rt/low_state";
    std::string cmd_topic = "rt/low_cmd";
    std::string slots_str;
    std::string log_file;

} config;

/* ---------- Command Line Parameters ---------- */
namespace po = boost::program_options;

//※ This function must be called at the beginning of main() function
inline po::variables_map helper(int argc, char** argv)
{
    po::options_description desc("Unitree Mujoco");
    desc.add_options()
        ("help,h", "Show help message")
        ("robot,r", po::value<std::string>(&config.robot), "Robot type; -r lyenbot")
        ("domain_id,i", po::value<int>(&config.domain_id), "DDS domain ID; -i 0")
        ("network,n", po::value<std::string>(&config.interface)->default_value(""), "DDS network interface; -n eth0")
        ("print_rate,p", po::value<float>(&config.print_rate)->default_value(10.0f), "Print rate; -p 10.0")
        ("topic,t", po::value<std::string>(&config.topic)->default_value("rt/low_state"), "State topic; -t rt/low_state")
        ("cmd_topic,c", po::value<std::string>(&config.cmd_topic)->default_value("rt/low_cmd"), "Command topic; -c rt/low_cmd")
        ("slots,s", po::value<std::string>(&config.slots_str), "DDS slots (comma separated); -s 0,1,2,3")
        ("log_file,l", po::value<std::string>(&config.log_file), "Log file path; -l ./log.csv")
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

}
