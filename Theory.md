# Coordination with Implicit Communication 

The goal of this project is to allow for coordination without any form of explicit communication between the duckiebots, such as LEDs or wireless communication. 

## Detection

## Tracking

The detection algorithm provides the coordinates of the vertices of bounding box in the camera frame, along with a measure of confidence in the detection. In the context of coordination, this information is only meaningful if the bounding boxes can be tracked from frame to frame, ultimately allowing the duckiebot to ultimately predict the movement of any duckiebot within its field of view. The tracking algorithm requires solving two main problems. First, a data association problem must be solved. This is required to match the bouding boxes in the previous frame with the bounding boxes in the current frame. Second, a state estimation problem must be solved to smooth out the measurements and increase the robustness of the detection algorithm. A Kalman Filter is used to do this. The Kalman Filter will use the kinematics of each detected duckiebot to propagate the state estimate through time. Then, using the measurements from the detection algorithm, the estimate will be corrected. 

### Time Propagation

Denoting the state of duckiebot _i_ as $\boldsymbol{\mu}^i_k = [x_k^i,y_k^i,v_{x_{k}}^i,v_{y_{k}}^i]^T$  the discrete time kinematics of each duckiebot in the robot frame are 

\begin{align*}
	x_k^i = x_{k-1}^i + Tv_{x_{k-1}}^i \\
	y_k^i = y_{k-1}^i + Tv_{y_{k-1}}^i \\
	v_{x_k}^i = v_{x_{k-1}}^i + Ta_{x_{k-1}}^i \\
	v_{y_k}^i = v_{y_{k-1}}^i + Ta_{y_{k-1}}^i.
\end{align*}

Here, $\mathbf{p}_k^i [x_k^i y_k^i]^T$, $\mathbf{v}_k^i [v_{x_k}^i v_{y_k}^i]^T$ and  $\mathbf{a}_k^i [a_{x_k}^i a_{y_k}^i]^T$ are the position, velocity and acceleration of duckiebot _i_ resolved in the robot frame and T is the integration time step. In state space form, this becomes

\begin{align*}
    \begin{bmatrix}%
 	  \mathbf{p}_k^i \\ \mathbf{v}_k^i
    \end{bmatrix}
    =
    \mathbf{1}_{4 \times 4}
    \begin{bmatrix}%
 	   \mathbf{p}_{k-1}^i \\  \mathbf{v}_{k-1}^i
    \end{bmatrix}
    + T\mathbf{1}_{4 \times 4}
    \begin{bmatrix}%
 	  \mathbf{v}_{k-1}^i \\ \mathbf{a}_{k-1}^i
    \end{bmatrix} .    
\end{align*}

In order to propagate the state estimate through time, it is assumed that a measurement of the acceleration of each duckiebot is available, despite this not being the case. It will be assumed that the acceleration of each duckiebot is nominally 0 m/s^2. Denoting the measured acceleration as $\mathbf{u}_k^i$, the measurement model is

\begin{align*}
	\mathbf{u}_k^i = \mathbf{a}_k^i + \mathbf{w}_k^i,
\end{align*}

where $\mathbf{w}_k^i$ is defined as a Gaussian random variable with mean **0** and covariance $\mathbf{Q}_k^i$.




The tracked state here is . In theory, the bottom of each bounding box provided by the detection algorithm should lie along the ground. Thus, by using the homography matrix, this line can be projected onto the ground plane, yielding two points in the robot frame. 




## Prediction
