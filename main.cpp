#include <iostream>
#include <ompl/util/Console.h>
#include <boost/program_options.hpp>
#include "MultiRobotPlanner.h"
namespace po = boost::program_options;

int main(int argc, char* argv[]) {
    std::string config_file;
    int tp = -1; // Default TaskPlannerType
    int mp = -1; // Default MotionPlannerType

    po::options_description desc("Allowed options");
    desc.add_options()
            ("help,h", "produce help message")
            ("config_file", po::value<std::string>(&config_file)->required(), "Config file path (.cfg)")
            ("tp", po::value<int>(&tp)->default_value(1), "Task planner type (integer) [0: KCBS, 1: STLCBS, 2: PP]")
            ("mp", po::value<int>(&mp)->default_value(1), "Motion planner type (integer) [0: RRT, 1: BOW]");

    // Step 2: Make config_file the first positional argument
    po::positional_options_description pos_desc;
    pos_desc.add("config_file", 1);

    // Step 3: Parse command-line with positional support
    po::variables_map vm;
    po::store(po::command_line_parser(argc, argv)
                      .options(desc)
                      .positional(pos_desc)
                      .run(), vm);

    if (vm.count("help")) {
        std::cout << desc << "\n";
        return 0;
    }

    po::notify(vm); // throws on missing required options


    std::cout << "Config file: " << config_file << "\n";
    std::cout << "TaskPlannerType (tp): " << tp << "\n";
    std::cout << "MotionPlannerType (mp): " << mp << "\n";

    auto param(std::make_shared<param_manager>(config_file));
    // Set OMPL log level to INFO (only show INFO and above)
    ompl::msg::setLogLevel(ompl::msg::LOG_INFO);

    // Initialize the MultiRobotPlanner with parameters
    auto tik = std::chrono::high_resolution_clock::now();
    MultiRobotPlanner planner(param);
    planner.setSaveOutput(true);
    planner.plan(static_cast<TaskPlannerType>(tp), static_cast<MotionPlannerType>(mp));
    auto tok = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed_seconds = tok - tik;
    std::cout << "Planning took " << elapsed_seconds.count() << " seconds.\n";

    return 0;
}
