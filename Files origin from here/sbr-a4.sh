#!/bin/sh
export SBR_WORKSPACE=$HOME/sbr_workspace
mkdir -p $SBR_WORKSPACE/src/sbr
curl -s https://www.cs.jhu.edu/~sleonard/assignment4.tgz | tar xvfz - -C $SBR_WORKSPACE/src/sbr/

cd $SBR_WORKSPACE
rosdep install --from-paths src --ignore-src -r -y
colcon build
