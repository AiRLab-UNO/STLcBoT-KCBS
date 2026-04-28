#!/usr/bin/env bash
BUILD="build"
PY_FILE="viz/main_viz.py"
EXE_FILE="STL_BOW_Lite"

ROOT_DIR=$(pwd)

# navigate to the build directory and run the EXE with yaml file
cd "$BUILD" || exit 1

ENV_FILE="$ROOT_DIR/test/$1"
shift  # shift off the env file so we can forward the rest to the viz script

if [ -f "$EXE_FILE" ]; then
    echo "Running $EXE_FILE with $ENV_FILE"
    # ("tp", "Task planner  [0: KCBS, 1: STLCBS, 2: PP]")
    # ("mp", "Motion planner [0: RRT, 1: BOW]");
    ./"$EXE_FILE" "$ENV_FILE" --tp 1 --mp 1
else
    echo "Error: $EXE_FILE not found in $BUILD directory."
    exit 1
fi

# viz the results
python "$ROOT_DIR/$PY_FILE" \
  --filename "$ROOT_DIR/$BUILD/plan.txt" \
  --env "$ENV_FILE" \
  "$@"

#1) Save an MP4 video
#./run.sh env3.yaml --save-video mp4 --video-out /tmp/traj.mp4 --fps 30 --dpi 150
#
#2) Save a GIF
#./run.sh env3.yaml --save-video gif --video-out /tmp/traj.gif --fps 20
#
#3) Save PNG frames only
#./run.sh env3.yaml --save-frames --frames-dir /tmp/frames --frame-prefix traj
#
#4) Save both video and frames
#./run.sh env3.yaml --save-video mp4 --video-out /tmp/traj.mp4 \
#                   --save-frames --frames-dir /tmp/frames --fps 30 --dpi 200
