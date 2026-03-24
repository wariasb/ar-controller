#!/bin/bash
##############################################################################
# 
# v1.0 [William Arias] - initial version
#
##############################################################################

source ../ar-interfaces/install/setup.bash

rm -rf ./log
rm -rf ./install
rm -rf ./build

colcon build --packages-select controller \
  --base-paths ./ \
  --log-base ./log \
  --build-base ./build \
  --install-base ./install
