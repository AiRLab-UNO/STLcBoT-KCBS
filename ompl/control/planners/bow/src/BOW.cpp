/*********************************************************************
* Software License Agreement (BSD License)
*
*  Copyright (c) 2025
*  All rights reserved.
*
*  Redistribution and use in source and binary forms, with or without
*  modification, are permitted provided that the following conditions
*  are met:
*
*   * Redistributions of source code must retain the above copyright
*     notice, this list of conditions and the following disclaimer.
*   * Redistributions in binary form must reproduce the above
*     copyright notice, this list of conditions and the following
*     disclaimer in the documentation and/or other materials provided
*     with the distribution.
*   * Neither the name of the copyright holder nor the names of its
*     contributors may be used to endorse or promote products derived
*     from this software without specific prior written permission.
*
*  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
*  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
*  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
*  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
*  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
*  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
*  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
*  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
*  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
*  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
*  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
*  POSSIBILITY OF SUCH DAMAGE.
*********************************************************************/

/* Author: Redwan Newaz */

#include "ompl/control/planners/bow/BOW.h"

#include <cmath>
#include <algorithm>
#include <limits>
#include <memory>
#include <ompl/base/goals/GoalState.h>
#include <ompl/base/goals/GoalStates.h>
#include <ompl/control/spaces/RealVectorControlSpace.h>
#include <ompl/base/spaces/SE2StateSpace.h>
#include <ompl/tools/config/SelfConfig.h>
//#define VALID_TRAJ



// For Limbo Bayesian Optimization parameters
int limbo::Params::num_samples = 5;

namespace ompl
{
    namespace control
    {
        BOW::BOW(const SpaceInformationPtr &si) : base::Planner(si, "BOW")
        {
            specs_.approximateSolutions = true;
            siC_ = si.get();

            Planner::declareParam<double>("predict_time", this, &BOW::setPredictTime, &BOW::getPredictTime, "0.:.1:10.");
            Planner::declareParam<int>("pref_speed_index", this, &BOW::setPrefSpeedIndex, &BOW::getPrefSpeedIndex, "1:5:20");
            Planner::declareParam<int>("num_samples", this, &BOW::setNumSamples, &BOW::getNumSamples, "5:15:50");
            Planner::declareParam<double>("goal_radius", this, &BOW::setGoalRadius, &BOW::getGoalRadius, "0.:.01:1.");
            // Extract control bounds
            if (auto *cspace = dynamic_cast<ompl::control::RealVectorControlSpace *>(siC_->getControlSpace().get()))
            {
                const auto &bounds = cspace->getBounds();
                if (bounds.low.size() >= 2 && bounds.high.size() >= 2)
                {
                    minSpeed_ = bounds.low[0];
                    maxSpeed_ = bounds.high[0];
                    maxYawRate_ = std::max(std::abs(bounds.low[1]), std::abs(bounds.high[1]));
                }
            }
            setup();
        }

        BOW::~BOW()
        {
            freeMemory();
        }

        void BOW::setup()
        {
            base::Planner::setup();
            limbo::tools::par::init();
        }

        void BOW::clear()
        {
            Planner::clear();
        }

        void BOW::freeMemory()
        {
            if (lastGoalMotion_)
            {
                std::vector<Motion *> motions;
                while (lastGoalMotion_)
                {
                    motions.push_back(lastGoalMotion_);
                    si_->freeState(lastGoalMotion_->state);
                    if(lastGoalMotion_->control)
                        siC_->freeControl(lastGoalMotion_->control);
                    lastGoalMotion_ = lastGoalMotion_->parent;
                }
            }
        }

        base::PlannerStatus BOW::solve(const base::PlannerTerminationCondition &ptc)
        {
            auto startTime = std::chrono::steady_clock::now();
//            checkValidity();
            base::Goal *goal = pdef_->getGoal().get();

            // Get start state
            auto *rmotion = new Motion(siC_);
            if (const base::State *st = pis_.nextStart())
            {
                siC_->nullControl(rmotion->control);
                siC_->copyState(rmotion->state, st);
            }
            rmotion->parent = nullptr;


//            OMPL_INFORM("%s: Starting planning from supplied start state", getName().c_str());

            // Create shared path for solution
            double dist = 0.0;
            bool solved = goal->isSatisfied(rmotion->state, &dist);
            bool approximate = false;
            double approxDist = dist;

            if(solved)
            {
                OMPL_INFORM("%s: Start state already satisfies goal condition", getName().c_str());
                auto path = std::make_shared<PathControl>(si_);
                path->append(rmotion->state);
                pdef_->addSolutionPath(path, approximate, approxDist, getName());
                return {solved, approximate};
            }


            std::vector<Motion*> valid_motions;


            // Main planning loop
            while (!solved)
            {
                // Compute optimal control using Bayesian Optimization
                Eigen::Vector2d u_opt = computeOptimalControl(rmotion, goal);

#ifdef VALID_TRAJ
                std::vector<base::State*> traj;
                calcTrajectory(rmotion->state, u_opt, traj);

                if(traj.empty())
                    continue;

                int  bestIndex = std::min((int) traj.size() - 1, prefSpeedIndex_);
                rmotion->steps = (bestIndex + 1);
                // Convert Eigen vector to OMPL control
                auto *control = static_cast<ompl::control::RealVectorControlSpace::ControlType*>(rmotion->control);
                control->values[0] = u_opt(0);
                control->values[1] = u_opt(1);

                auto *newMotion = new Motion(siC_);
                newMotion->state = si_->allocState();
                si_->copyState(newMotion->state, traj[bestIndex]);
                newMotion->parent = rmotion;
#else
                rmotion->steps = prefSpeedIndex_ + 1;
                // Convert Eigen vector to OMPL control
                auto *control = static_cast<ompl::control::RealVectorControlSpace::ControlType*>(rmotion->control);
                control->values[0] = u_opt(0);
                control->values[1] = u_opt(1);
                auto *newMotion = new Motion(siC_);
                newMotion->state = si_->allocState();
                siC_->propagate(rmotion->state, rmotion->control, rmotion->steps, newMotion->state);
#endif

                auto testRmotion = rmotion;
                bool invalid_control = false;
                while(testRmotion)
                {
                    if (!si_->isValid(testRmotion->state))
                    {
                        invalid_control = true;
                        break;
                    }
                    testRmotion = testRmotion->parent;
                }

                if (invalid_control)
                {
                    OMPL_INFORM("%s: Branching motion tree due to invalid state encountered during propagation", getName().c_str());
                    std::vector<Motion *> sampled_motions;
                    std::sample(valid_motions.begin(), valid_motions.end(), std::back_inserter(sampled_motions), 1,
                                std::mt19937 {std::random_device{}()});
                    rmotion = sampled_motions.front();
                    continue; // Skip this iteration if the trajectory is invalid
                }

                valid_motions.push_back(rmotion);


                // Propagate state
                solved = goal->isSatisfied(newMotion->state, &dist);
                newMotion->parent = rmotion;
                rmotion = newMotion;
            }

            // Construct the solution path
            lastGoalMotion_ = rmotion;
            if (solved || approximate)
            {
                double dist = 0.0;
                solved = goal->isSatisfied(rmotion->state, &dist);
                OMPL_INFORM("%s: Final distance to goal is %g", getName().c_str(), dist);

                // Start with a fresh path
                auto path = std::make_shared<PathControl>(si_);
                std::stack<Motion *> data;
                while (rmotion)
                {
                    data.push(rmotion);
                    rmotion = rmotion->parent;
                }

                while (!data.empty())
                {
                    rmotion = data.top();
                    data.pop();
                    if(data.size() == 0)
                        path->append(rmotion->state);
                    path->append(si_->cloneState(rmotion->state), rmotion->control,  rmotion->steps * siC_->getPropagationStepSize());
                }
                pdef_->addSolutionPath(path, approximate, approxDist, getName());
            }

            auto endTime = std::chrono::steady_clock::now();

            std::chrono::duration<double> elapsed_seconds = endTime - startTime;
            OMPL_INFORM("%s: Elapsed time %f seconds", getName().c_str(), elapsed_seconds.count());

            return {solved, approximate};
        }



        Eigen::Vector2d BOW::scaledU(const Eigen::VectorXd& u) const
        {
            Eigen::Vector2d uu;
            uu(0) = minSpeed_ + (maxSpeed_ - minSpeed_) * u(0);
            uu(1) = -maxYawRate_ + 2.0 * maxYawRate_ * u(1);
            return uu;
        }

        void BOW::calcTrajectory(base::State* from, const Eigen::Vector2d& u, std::vector<base::State*>& traj) const
        {
            traj.clear();

            // Create control object from Eigen vector
            Control *control = siC_->allocControl();
            auto *rcontrol = static_cast<RealVectorControlSpace::ControlType*>(control);
            rcontrol->values[0] = u(0);
            rcontrol->values[1] = u(1);

            // Allocate a single state for propagation
            base::State *state = si_->allocState();
            si_->copyState(state, from);

            // Propagate trajectory
            const double maxTime = predictTime_;
            const double stepSize = siC_->getPropagationStepSize();
            const int maxSteps = static_cast<int>(maxTime / stepSize) + 1;
            siC_->propagateWhileValid(state, control, maxSteps, traj, true);

            // Free temporary state and control
            si_->freeState(state);
            siC_->freeControl(control);
        }

        std::pair<int, double> BOW::calcToGoalCost(const std::vector<base::State*>& traj, const base::Goal* goal) const
        {
            if (traj.empty())
                return {-1, std::numeric_limits<double>::max()};

            int bestIndex = 0;
            double minDist = std::numeric_limits<double>::max();

            for (size_t i = 0; i < traj.size(); ++i)
            {
                double dist = 0.0;
                bool satisfied = goal->isSatisfied(traj[i], &dist);
                if (dist < minDist)
                {
                    minDist = dist;
                    bestIndex = static_cast<int>(i);
                }
                if (satisfied)
                    break;
            }

            return {bestIndex, minDist};
        }

        bool BOW::isCollisionFree(const std::vector<base::State*>& traj) const
        {
            for(auto it = traj.end() - 1; it != traj.begin(); --it)
            {
                if (!si_->isValid(*it))
                    return false;
            }
            return true;
        }

        BOW::BOEvaluator::BOEvaluator(const BOW* planner, Motion* currentMotion, const base::Goal* goal)
            : planner_(planner), currentMotion_(currentMotion), goal_(goal)
        {
        }

        Eigen::VectorXd BOW::BOEvaluator::operator()(const Eigen::VectorXd& u) const
        {
            Eigen::VectorXd res(2);

            // Scale control inputs
            Eigen::Vector2d uu = planner_->scaledU(u);

            // Calculate trajectory
            std::vector<base::State*> traj;
            planner_->calcTrajectory(currentMotion_->state, uu, traj);

            // Set defaults for empty trajectory
            if (traj.empty())
            {
                res << -1.0e3, 0.0;
                return res;
            }

            // Calculate cost to goal
            auto [index, goalDist] = planner_->calcToGoalCost(traj, goal_);

            // erase the part of trajectory that does not help to reach goal location
//            index = std::min(planner_->getPrefSpeedIndex(), index);
            for(size_t i = index + 1; i < traj.size(); ++i)
                planner_->si_->freeState(traj[i]);

            traj.erase(traj.begin() + index + 1, traj.end());

            // Check collision
            bool collisionFree = planner_->isCollisionFree(traj);

            // Set constraints satisfaction
            res(1) = collisionFree ? 1.0 : 0.0;

            // Set reward/cost
            res(0) = (res(1) > 0.0) ? -goalDist : -1.0e3;

//            // Free states
            for (auto state : traj)
                planner_->si_->freeState(state);

            return res;
        }

        Eigen::Vector2d BOW::computeOptimalControl(Motion* currentMotion, const base::Goal* goal) const
        {
            using namespace limbo;
            using Stop_t = boost::fusion::vector<stop::MaxIterations<Params>>;
            using Stat_t = boost::fusion::vector<
                    stat::Samples<Params>,
                    stat::BestObservations<Params>,
                    stat::AggregatedObservations<Params>
                    >;
            using Kernel_t = kernel::SquaredExpARD<Params>;
            using Mean_t = mean::Constant<Params>;
            using GP_t = model::GP<Params, Kernel_t, Mean_t>;
            using Constrained_GP_t = model::GP<Params, Kernel_t, Mean_t>;
            using Acqui_t = experimental::acqui::ECI<Params, GP_t, Constrained_GP_t>;
            using Init_t = init::RandomSampling<Params>;

            BOEvaluator evaluator(this, currentMotion, goal);

            experimental::bayes_opt::CBOptimizer<
                    Params,
                    modelfun<GP_t>,
                    acquifun<Acqui_t>,
                    statsfun<Stat_t>,
                    initfun<Init_t>,
                    stopcrit<Stop_t>,
                    experimental::constraint_modelfun<Constrained_GP_t>
                    > opt;

            opt.optimize(evaluator);
            return scaledU(opt.best_sample());
        }
        void BOW::getPlannerData(base::PlannerData & data) const{

            Planner::getPlannerData(data);
            double delta = siC_->getPropagationStepSize();
            auto m = lastGoalMotion_;


            while(m)
            {
                if (!m->parent)
                    data.addStartVertex(base::PlannerDataVertex(m->state));

                Control *control = siC_->allocControl();
                siC_->copyControl(control, m->control);
                data.addEdge(base::PlannerDataVertex(m->parent->state), base::PlannerDataVertex(m->state),
                         control::PlannerDataEdgeControl(m->control, m->steps * delta));

                m = m->parent;
            }

            OMPL_INFORM("%s: Created %u states", getName().c_str(), data.numVertices());


        }
        void BOW::setPlannerData(const base::PlannerData & data){
            Planner::setPlannerData(data);
            OMPL_INFORM("BOW: set planner data");
        }

    }
}