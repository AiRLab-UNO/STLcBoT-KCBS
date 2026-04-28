#!/usr/bin/env bash

# get env name
env=$1

# navigate to the build directory and run the test
current_dir=$(pwd)
echo "Running tests... $env"
cd build/single_robot
./STL_BOW_Lite_single_robot $current_dir/single_robot/test/$env

cd $current_dir/scripts
# run the trajectory viewer
python traj_view_single_robot.py $current_dir/single_robot/test/$env ../build/trajectory.csv
