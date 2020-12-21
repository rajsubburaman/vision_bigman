# Optical Flow
This repository is about the implementation of optical flow in a humanoid system using an RGB-D sensor and openCV library. 

## System Description and Implementation
WALKMAN humanoid (31 degrees of freedom, 1.92m, 132kg) is used here with an ASUS Xtion PRO RGB-D sensor mounted on its torso. The sensor is used for generating
depth images at a rate of 30 frames/s. From the streaming images, 50 features are randomly extracted and tracked in successive frames. For feature extraction, 
the Shi and Tomasi’s algorithm is used, and for tracking, the iterative Lucas–Kanade method is utilized. Both the algorithms which are available in the openCV 
library have been used.

## Vision based Fall Prediction Principle
Under a disturbed condition, e.g., the robot’s falling over, the environment that is visualized through the RGB-D sensor, undergoes rapid changes, and this can 
be quantified and actively monitored by constructing the 3D optical flow of the features. During the normal operation of the robot, the change in flow velocity is 
very gradual, unlike the fall cases. This is exploited in this work for predicting the fall. To get the 3D optical flow of the features, their respective locations
in the real world are obtained from the 3D point clouds, and their velocities are computed by differentiating their position in successive frames over the frame
rate time.

## Communication
ROS messages are used for publishing the xyz locations of the features that are being tracked and also to display the feature tracking video.

## Folders and Files
1. include - This folder contains all the header files.
2. src - This folder includes the main source file 'bigman_optflow.cpp'
