# Coordination with Implicit Communication 

The goal of this project is to allow for coordination without any form of explicit communication between the duckiebots, such as LEDs or wireless communication. 

## Detection

## Tracking

The detection algorithm provides the coordinates of the vertices of bounding box in the camera frame, along with a measure of confidence in the detection. In the context of coordination, this information is only meaningful if the bounding boxes can be tracked from frame to frame, ultimately allowing the duckiebot to ultimately predict the movement of any duckiebot within its field of view. The tracking algorithm requires solving two main problems. First, a data association problem must be solved. This is required to match the bouding boxes in the previous frame with the bounding boxes in the current frame. Second, a state estimation problem must be solved to smooth out the measurements and increase the robustness of the detection algorithm. A Kalman Filter is used to do this. 

### Kinematics

Denoting the state of duckiebot _i_ as $\mu^i_k = [x_k^i,y_k^i,v_{x_{k}}^i,v_{y_{k}}^i]^T$  the kinematics of each duckiebot in the robot frame are 

INSERT KINEMATCS

The tracked state here is . In theory, the bottom of each bounding box provided by the detection algorithm should lie along the ground. Thus, by using the homography matrix, this line can be projected onto the ground plane, yielding two points in the robot frame. 




## Prediction
