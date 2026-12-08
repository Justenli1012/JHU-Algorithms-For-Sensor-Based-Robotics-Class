#!/bin/sh
export SBR_WORKSPACE=$HOME/sbr_workspace
mkdir -p $SBR_WORKSPACE/src/sbr
cd $SBR_WORKSPACE
cd src/sbr
curl -s https://www.cs.jhu.edu/~sleonard/assignment1.tgz | tar xvfz - -C $SBR_WORKSPACE/src/sbr/
git clone https://github.com/simonleonard/asbr_description.git -b main $SBR_WORKSPACE/src/sbr/asbr_description
#git clone https://github.com/simonleonard/rqt_joint_trajectory_controller -b main $SBR_WORKSPACE/src/rqt_joint_trajectory_controller 

cd $SBR_WORKSPACE
rosdep install --from-paths src --ignore-src -r -y
colcon build
