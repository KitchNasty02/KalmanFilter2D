# 2D Kalman Filter

Technologies: C++, Linear Algebra, State Estimation, Kalman Filtering

# Overview
Developed a two-dimensional Kalman filter in C++ to estimate a plane’s 2D position, velocity, and acceleration using noisy GPS position measurements. The project focuses on implementing a six-state estimation model, predicting motion between measurements, and correcting estimates using incoming GPS data. The filter accounts for uncertainty in both the motion model and sensor measurements to produce more reliable estimates.

# State-Space Model
Implemented a six-dimensional state vector to represent the object's motion in two dimensions:
- X position and Y position
- X velocity and Y velocity
- X acceleration and Y acceleration
Developed the state-transition matrix to predict the plane’s motion over a variable time step:
- Propagated position using current velocity and acceleration
- Updated velocity using current acceleration
- Maintained acceleration estimates between measurements

# Prediction Model
Implemented the Kalman filter prediction step using the state-transition and process-noise matrices.
	Predicted the next state using the motion model
	Propagated estimation uncertainty using the covariance matrix
	Implemented a discrete process-noise covariance model to account for uncertainty in the assumed motion

# Measurement Update
Implemented the measurement update using two-dimensional GPS position measurements.
	Calculated the innovation (residual) between predicted and measured positions
	Combined predicted uncertainty with GPS measurement noise
	Calculated the Kalman gain to determine how much to trust the measurement versus the predicted state
	Updated position, velocity, and acceleration estimates using the measurement residual
	Updated the covariance matrix to reflect reduced estimation uncertainty

# Results

Developed a working six-state Kalman filter capable of estimating an object's two-dimensional position, velocity, and acceleration from noisy GPS measurements.

The project demonstrates how sensor measurements and a mathematical motion model can be combined to estimate the state of a moving object, providing a foundation for applications in navigation, tracking, and guidance, navigation, and control (GNC).

The simulation was graphed using Python to visualize the accuracy of the Kalman filter.
The following parameters were used:
- Initial position of (0, 0)
- Initial X velocity of 10.0 and Y velocity of 5.0
- Constant acceleration of 1.0 in X and -3.0 in Y
- GPS measurement normal noise distribution between -10.0 and 10.0
- Time step of 0.1 for 100 time steps

# Simulated X and Y position over time:

![output_plot](output_plot.png)


