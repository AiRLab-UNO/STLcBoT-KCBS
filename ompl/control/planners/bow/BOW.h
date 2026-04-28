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
/* Modified by: Claude AI Assistant */

#ifndef OMPL_CONTROL_PLANNERS_BOW_BOW_
#define OMPL_CONTROL_PLANNERS_BOW_BOW_

#include "ompl/control/planners/PlannerIncludes.h"
#include "ompl/control/SpaceInformation.h"
#include "ompl/base/goals/GoalSampleableRegion.h"
#include <Eigen/Core>
#include <boost/fusion/include/vector.hpp>
#include <vector>
#include <memory>
#include "limbo/tools/macros.hpp"
#include "limbo/tools/parallel.hpp"
#include "limbo/experimental/bayes_opt/cboptimizer.hpp"
#include "bow_param.h"
#include <stack>

namespace ompl
{
    namespace control
    {
        /**
           @anchor cBOW
           @par Short description
           BOW (Bayesian Optimization for Waypoint generation) is a model-based motion planner
           that uses Bayesian Optimization to select control inputs that optimize progress toward the goal
           while avoiding obstacles. It maintains a direct path by expanding from the current state
           and using BO to compute optimal controls at each step.
        */

        /** \brief Bayesian Optimization Waypoint planner */
        class BOW : public base::Planner
        {
        public:
            /** \brief Constructor */
            BOW(const SpaceInformationPtr &si);

            ~BOW() override;

            /** \brief Continue solving for some amount of time. Return true if solution was found. */
            base::PlannerStatus solve(const base::PlannerTerminationCondition &ptc) override;

            /** \brief Clear datastructures. Call this function if the
                input data to the planner has changed and you do not
                want to continue planning */
            void clear() override;

            /** In the process of selecting states to go towards, the algorithm may
                choose the actual goal state with some probability. This probability
                is a real number between 0.0 and 1.0; its value should usually be
                around 0.05 and should not be too large. */


            /** \brief Set the prediction time for trajectory evaluation */
            void setPredictTime(double predictTime)
            {
                predictTime_ = predictTime;
            }

            /** \brief Get the prediction time for trajectory evaluation */
            double getPredictTime() const
            {
                return predictTime_;
            }

            /** \brief Set preferred speed index for trajectory selection */
            void setPrefSpeedIndex(int index)
            {
                prefSpeedIndex_ = index;
            }

            /** \brief Get preferred speed index for trajectory selection */
            int getPrefSpeedIndex() const
            {
                return prefSpeedIndex_;
            }

            /** \brief Set goal radius for termination */
            void setGoalRadius(double goalRadius)
            {
                goalRadius_ = goalRadius;
            }

            /** \brief Set number of samples for Bayesian optimization */
            void setNumSamples(int samples)
            {
                numSamples_ = samples;
                limbo::Params::num_samples = samples;
            }

            /** \brief Get goal radius for termination */
            double getGoalRadius() const
            {
                return goalRadius_;
            }


            /** \brief Get number of samples for Bayesian optimization */
            int getNumSamples() const
            {
                return numSamples_;
            }

            /** \brief Get the name of this planner */
            void setup() override;

            void getPlannerData(base::PlannerData &data) const override;

            void setPlannerData(const base::PlannerData &data) override;

        protected:
            /** \brief Representation of a motion in the path */
            class Motion
            {
            public:
                Motion() = default;

                /** \brief Constructor that allocates memory for the state and the control */
                Motion(const SpaceInformation *si)
                  : state(si->allocState()), control(si->allocControl())
                {
                }

                ~Motion() = default;

                /** \brief The state contained by the motion */
                base::State *state{nullptr};

                /** \brief The control contained by the motion */
                Control *control{nullptr};

                /** \brief The number of steps the control is applied for */
                unsigned int steps{0};

                /** \brief The parent motion in the path */
                Motion *parent{nullptr};
            };

            /** \brief Representation of a BO objective function evaluator */
            class BOEvaluator
            {
            public:

                // Define parameters for Bayesian Optimization
                BO_PARAM(size_t, dim_in, 2);
                BO_PARAM(size_t, dim_out, 1);
                BO_PARAM(size_t, nb_constraints, 1);
                BO_PARAM(int, max_iterations, 1);
                BO_PARAM(double, kernel_noise, 0.001);
                BOEvaluator(const BOW* planner, Motion* currentMotion, const base::Goal* goal);
                Eigen::VectorXd operator()(const Eigen::VectorXd& u) const;

            private:
                const BOW* planner_;
                Motion* currentMotion_;
                const base::Goal* goal_;
            };

            /** \brief Scale control inputs from [0,1] range to actual control bounds */
            Eigen::Vector2d scaledU(const Eigen::VectorXd& u) const;

            /** \brief Calculate a trajectory from a state using given control inputs */
            void calcTrajectory(base::State* from, const Eigen::Vector2d& u, std::vector<base::State*>& traj) const;

            /** \brief Compute the cost of trajectory relative to goal */
            std::pair<int, double> calcToGoalCost(const std::vector<base::State*>& traj, const base::Goal* goal) const;

            /** \brief Compute optimal control using Bayesian optimization */
            Eigen::Vector2d computeOptimalControl(Motion* currentMotion, const base::Goal* goal) const;

            /** \brief Check if a trajectory collides with obstacles */
            bool isCollisionFree(const std::vector<base::State*>& traj) const;

            /** \brief Free the memory allocated by this planner */
            void freeMemory();

            /** \brief The base::SpaceInformation cast as control::SpaceInformation, for convenience */
            const SpaceInformation *siC_;


            /** \brief Maximum linear velocity */
            double maxSpeed_{1.0};

            /** \brief Minimum linear velocity */
            double minSpeed_{-1.0};

            /** \brief Maximum yaw rate */
            double maxYawRate_{0.6981};

            /** \brief Predict time for trajectory evaluation */
            double predictTime_{3.0};

            /** \brief Preferred speed index for trajectory selection */
            int prefSpeedIndex_{5};

            /** \brief Number of samples for Bayesian optimization */
            int numSamples_{5};

            /** \brief The circular goal region */
            double goalRadius_{0.3};

            /** \brief The most recent goal motion.  Used for PlannerData computation */
            Motion *lastGoalMotion_{nullptr};

        };
    }
}

#endif