//
// Created by redwan on 8/9/25.
//
#include <iostream>
#include "ParamManager.h"
#include "DemoSystemManager.h"
#include <ompl/tools/benchmark/Benchmark.h>
#include <ompl/util/RandomNumbers.h>
#include <ompl/base/spaces/SE2StateSpace.h>
#include <mutex>
#include <map>

inline ompl::base::PlannerPtr bowPlannerAllocator(const ompl::base::SpaceInformationPtr &si, const ParamPtr &pm)
{
    const oc::SpaceInformationPtr siC = std::static_pointer_cast<ompl::control::SpaceInformation>(si);
    auto planner = std::make_shared<ompl::control::BOW>(siC);
    planner->setNumSamples(pm->get_param<int>("num_samples"));
    planner->setGoalRadius(pm->get_param<double>("goal_radius"));
    planner->setPredictTime(pm->get_param<double>("predict_time"));
    planner->setPrefSpeedIndex(pm->get_param<int>("pref_speed_index"));

    return planner;
}

void write_solution(const std::string& filename, const oc::PathControl& path)
{
    std::ofstream file(filename);
    if (file.is_open()) {
        for (std::size_t i = 0; i < path.getStateCount(); ++i) {
                const ob::State* state = path.getState(i);
                const auto* se2 = state->as<ob::SE2StateSpace::StateType>();
                file << se2->getX() << "," << se2->getY() << "," << se2->getYaw();
                if (i < path.getControlCount()) {
                    const oc::Control* control = path.getControl(i);
                    const auto* ctrl = control->as<oc::RealVectorControlSpace::ControlType>();
                    file << "," << ctrl->values[0] << "," << ctrl->values[1];
                }
                file << "\n";
            }
    }
    else {
        std::cerr << "Unable to open file for writing: " << filename << std::endl;
    }
}

int main(int argc, char *argv[])
{
    auto pm_(std::make_shared<param_manager>(argv[1]));

    auto name = pm_->get_param<std::string>("name");
    auto space = std::make_shared<ob::SE2StateSpace>();
    auto ws = pm_->get_param<std::vector<double>>("boundary");
    ob::RealVectorBounds bounds(2);
    bounds.setLow(*std::min_element(ws.begin(), ws.end()));
    bounds.setHigh(*std::max_element(ws.begin(), ws.end()));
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

    auto start_pose = pm_->get_param<std::vector<double>>("start");
    auto goal_loc = pm_->get_param<std::vector<double>>("goal");
    start[0] = start_pose[0];
    start[1] = start_pose[1];
    start[2] = start_pose[2];

    std::pair<float, float> goal = std::make_pair(goal_loc[0], goal_loc[1]);

    pdef->addStartState(start);
    pdef->setGoal(std::make_shared<myDemoGoalCondition>(si, goal));

    auto planner = bowPlannerAllocator(si, pm_);
    planner->setProblemDefinition(pdef);
    bool solved = planner->solve(1.0);

    std::cout << "[bow planner]: env " << name <<" solution " << solved << std::endl;

    // After solving
    if (solved) {
        auto sol = pdef->getSolutionPath();
        if (sol) {
            // For control-based planners, cast to PathControl
            auto path = std::dynamic_pointer_cast<oc::PathControl>(sol);
            if (path) {
                write_solution("../trajectory.csv", *path);
                bool verbose = pm_->get_param<bool>("verbose");
                if (verbose) {
                    for (std::size_t i = 0; i < path->getStateCount(); ++i) {
                        const ob::State *state = path->getState(i);
                        // Access state variables, e.g., for SE2:
                        const auto *se2 = state->as<ob::SE2StateSpace::StateType>();
                        std::cout << "State " << i << ": x=" << se2->getX()
                                  << ", y=" << se2->getY()
                                  << ", yaw=" << se2->getYaw() << std::endl;
                        if (i < path->getControlCount()) {
                            const oc::Control *control = path->getControl(i);
                            // Access control values as needed
                        }
                    }
                }
            }
        }
    }

    return 0;
}