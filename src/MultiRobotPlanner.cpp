//
// Created by redwan on 3/19/25.
//

#include "../include/MultiRobotPlanner.h"

// Static members
double MultiRobotPlanner::path_length_ = 0.0;
std::mutex MultiRobotPlanner::static_mutex_;

MultiRobotPlanner::MultiRobotPlanner(const ParamPtr& pm) : pm_(pm) {
    path_length_ = 0.0;
    saveOutput_ = false;
    createSpecFile(pm);
}

MultiRobotPlanner::~MultiRobotPlanner() {
    if (ma_si_) ma_si_->unlock();
    if (ma_pdef_) ma_pdef_->unlock();
}

void MultiRobotPlanner::setSaveOutput(bool saveOutput) {
    saveOutput_ = saveOutput;
}

double MultiRobotPlanner::getPathLength() const {
    return path_length_;
}

STD_TRAJ_VEC MultiRobotPlanner::getTrajRobots() const {
    return traj_robots_;
}

void MultiRobotPlanner::getLocation(const std::string& name, ParamMap& loc) {
    std::string robot_prefix = "Robot ";
    int idx = 0;
    for (auto& pos : pm_->get_ndarray<float>(name)) {
        loc[robot_prefix + std::to_string(idx)] = {pos[0], pos[1]};
        ++idx;
    }
    num_robots_ = idx;
}

void MultiRobotPlanner::plan(const TaskPlannerType& taskPlanner, const MotionPlannerType& motionPlanner) {
    std::lock_guard<std::mutex> lock(instance_mutex_);
    OMPL_INFORM("Planning with %d robots", num_robots_);

    if (ma_si_ && ma_pdef_) {
        ma_si_->unlock();
        ma_pdef_->unlock();
    }

    // Initialize fresh multi-agent SpaceInformation and ProblemDefinition
    ma_si_ = std::make_shared<omrc::SpaceInformation>();
    ma_pdef_ = std::make_shared<omrb::ProblemDefinition>(ma_si_);
    path_length_ = 0.0;
    traj_robots_.clear();

    // Get robot start and goal locations
    ParamMap start_map, goal_map;
    getLocation("start", start_map);
    getLocation("goal", goal_map);

    for (int i = 0; i < num_robots_; ++i) {
        constructIndividualPlanner(start_map, goal_map, i);
        OMPL_INFORM("construct Individual Planner Index = %d ", i);
    }

    ma_si_->lock();
    ma_pdef_->lock();

    // Set planner allocator
    ompl::base::PlannerAllocator allocator;
    switch (motionPlanner) {
        case RRT:
            allocator = rrtPlannerAllocator;
            break;
        case BOW:
            allocator = [&](const ompl::base::SpaceInformationPtr& si) {
                return bowPlannerAllocator(si, pm_);
            };
            break;
        default:
            OMPL_ERROR("Unknown motion planner: %d", motionPlanner);
            return;
    }
    ma_si_->setPlannerAllocator(allocator);

    // Dispatch task planner
    switch (taskPlanner) {
        case PP:
            runPPPlanner();
            break;
        case KCBS:
            runKCBSPlanner();
            break;
        case STLCBS:
            runSTLCBSPlanner();
            break;
        default:
            OMPL_ERROR("Unknown task planner: %d", taskPlanner);
            return;
    }
}

void MultiRobotPlanner::constructIndividualPlanner(ParamMap& start_map, ParamMap& goal_map, int idx) {
    std::string name = "Robot " + std::to_string(idx);

    auto space = std::make_shared<ob::SE2StateSpace>();
    auto ws = pm_->get_ndarray<double>("workspace_bounds");
    ob::RealVectorBounds bounds(2);
    bounds.setLow(*std::min_element(ws[0].begin(), ws[0].end()));
    bounds.setHigh(*std::max_element(ws[1].begin(), ws[1].end()));
    space->setBounds(bounds);

    auto cspace = std::make_shared<oc::RealVectorControlSpace>(space, 2);
    ob::RealVectorBounds cbounds(2);
    cbounds.setLow(pm_->get_param<double>("min_speed"));
    cbounds.setHigh(pm_->get_param<double>("max_speed"));
    cspace->setBounds(cbounds);

    auto si = std::make_shared<oc::SpaceInformation>(space, cspace);
    si->setStateValidityChecker(std::make_shared<myDemoStateValidityChecker>(si, pm_));
    si->setStatePropagator(myDemoPropagateFunction);
    si->setPropagationStepSize(pm_->get_param<double>("dt"));
    si->setMinMaxControlDuration(1, 30);
    si->getStateSpace()->setName(name);

    auto pdef = std::make_shared<ob::ProblemDefinition>(si);

    ompl::base::ScopedState<ob::SE2StateSpace> start(space);
    start[0] = start_map.at(name).first;
    start[1] = start_map.at(name).second;
    start[2] = 0.0;

    pdef->addStartState(start);
    pdef->setGoal(std::make_shared<myDemoGoalCondition>(si, goal_map.at(name)));

    if (ma_si_ && ma_pdef_) {
        ma_si_->unlock();
        ma_pdef_->unlock();
    }

    ma_si_->addIndividual(si);
    ma_pdef_->addIndividual(pdef);
}

void MultiRobotPlanner::runPPPlanner() {
    auto planner = std::make_shared<omrc::PP>(ma_si_);
    planner->setProblemDefinition(ma_pdef_);
    double solver_time = pm_->get_param<double>("solver_time");
    bool solved = planner->as<omrb::Planner>()->solve(solver_time);
    if (solved) handleSolution();
}

void MultiRobotPlanner::runKCBSPlanner() {
    auto planner = std::make_shared<omrc::KCBS>(ma_si_);
    planner->setProblemDefinition(ma_pdef_);

    ma_si_->setSystemMerger(std::make_shared<myDemoSystemMerger>(ma_si_, ma_pdef_));
    int merge_bound = pm_->get_param<int>("merge_bound");
    planner->setMergeBound(merge_bound);
    planner->setLowLevelSolveTime(0.5);
    double solver_time = pm_->get_param<double>("solver_time");

    bool solved = planner->as<omrb::Planner>()->solve(solver_time);
    if (solved) handleSolution();

}

void MultiRobotPlanner::runSTLCBSPlanner() {
    stl_driver_ = std::make_shared<STLRom::STLDriver>();
    bool parse_success = stl_driver_->parse_file("spec_file.txt");
    if (!parse_success) {
        std::cerr << "Failed to parse STL specification file." << std::endl;
       exit(1);
    }
    auto planner = std::make_shared<omrc::STLCBS>(ma_si_, stl_driver_);
    planner->setProblemDefinition(ma_pdef_);

    ma_si_->setSystemMerger(std::make_shared<myDemoSystemMerger>(ma_si_, ma_pdef_));
    int merge_bound = pm_->get_param<int>("merge_bound");
    planner->setMergeBound(merge_bound);
    planner->setLowLevelSolveTime(0.5);
    double solver_time = pm_->get_param<double>("solver_time");

    bool solved = planner->as<omrb::Planner>()->solve(solver_time);
    if (solved) handleSolution();
}

void MultiRobotPlanner::handleSolution() {
    omrb::PlanPtr solution = ma_pdef_->getSolutionPlan();
    path_length_ = solution->length();
    populateRobots(solution);
    if (saveOutput_) {
        saveResult(solution);
    }

}

void MultiRobotPlanner::saveResult(omrb::PlanPtr solution) {
    std::cout << "Total path length: " << solution->length() << std::endl;
    std::ofstream file("plan.txt");

    auto plan = solution->as<omrc::PlanControl>();
    plan->printAsMatrix(file, "Robot");
}

void MultiRobotPlanner::populateRobots(omrb::PlanPtr solution) {
    auto plan = solution->as<omrc::PlanControl>();
    auto radius = pm_->get_param<double>("robot_radius");
    auto paths = plan->getPaths();
    traj_robots_.clear();
    int robot_idx = 0;
    for (auto& path_control : paths) {
        auto states = path_control->getStates();
        auto controls = path_control->getControls();
        std::vector<std::vector<double>> traj;
        for (size_t i = 0; i < states.size(); ++i) {
            float x = static_cast<float>(states[i]->as<ob::SE2StateSpace::StateType>()->getX());
            float y = static_cast<float>(states[i]->as<ob::SE2StateSpace::StateType>()->getY());
            float theta = static_cast<float>(states[i]->as<ob::SE2StateSpace::StateType>()->getYaw());

            if (i < controls.size()) {
                auto* control = static_cast<oc::RealVectorControlSpace::ControlType*>(controls[i]);
                float v = static_cast<float>(control->values[0]);
                float w = static_cast<float>(control->values[1]);
                traj.push_back({x, y, theta, v, w});
            }
            else {
                traj.push_back({x, y, theta, 0.0, 0.0});
            }
        }
        traj_robots_.insert(std::make_pair(robot_idx, traj));
        ++robot_idx;
    }
}

void MultiRobotPlanner::createSpecFile(const ParamPtr &pm) {
    std::string filename = "spec_file.txt";
    int num_robots = pm->get_param<int>("num_robots");
    num_robots = std::min(num_robots, 2); // Limit to 4 robots (A-Z)
    double robot_radius = pm->get_param<double>("robot_radius");
    int T = 140; // Time horizon

    std::vector<char> robotLabels;
    for (int i = 0; i < num_robots; ++i) {
        robotLabels.push_back('A' + i);
    }

    std::ofstream out(filename);
    if (!out.is_open()) {
        throw std::runtime_error("Failed to open output file.");
    }

    // Signal declarations
    out << "signal ";
    for (int i = 1; i <= num_robots; ++i) {
        out << "x" << i << ", y" << i;
        if (i != num_robots) out << ", ";
    }
    out << "\n\n";

    // Parameters
    double d_safe = 2 * robot_radius;
    out << "# d_safe = 2 * robot_radius\n";
    out << "param d_safe = " << std::fixed << std::setprecision(2) << d_safe << ", T = " << T << "\n\n";

    // Pairwise collision conditions
    out << "# Define collision avoidance between robots\n";
    std::vector<std::string> collision_terms;
    for (int i = 0; i < num_robots; ++i) {
        for (int j = i + 1; j < num_robots; ++j) {
            std::string label = std::string(1, robotLabels[i]) + robotLabels[j];
            out << label << " := (abs(x" << (i+1) << "[t] - x" << (j+1) << "[t]) < d_safe) and (abs(y" << (i+1) << "[t] - y" << (j+1) << "[t]) < d_safe)\n";
            collision_terms.push_back(label);
        }
    }
    out << "\n";

    // Combine all into robot_collision
    out << "robot_collision := ";
    for (size_t i = 0; i < collision_terms.size(); ++i) {
        out << collision_terms[i];
        if (i != collision_terms.size() - 1)
            out << " or ";
    }
    out << "\n\n";

    // Final constraint
    out << "# Define  collision avoidance constraint\n";
    out << "phi_safe := alw_[0, T] not robot_collision\n";

    out.close();
}
