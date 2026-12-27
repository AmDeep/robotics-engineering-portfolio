# MATLAB / Simulink bridge

`differential_drive_reference.m` is a base-MATLAB/GNU-Octave fixed-step
reference using the same 50 mm wheel radius and 300 mm track assumptions as the
Python world. The Python simulation is the executable CI reference. This
workspace did not have MATLAB, Simulink, or GNU Octave, so the `.m` example was
not run here.

For a Simulink exercise, model these blocks with a fixed 10 ms solver step:

1. Two bounded wheel-command inputs in `[-1, 1]`.
2. Gain blocks for wheel angular speed, wheel radius, and track width.
3. Sum/average blocks for linear and angular velocity.
4. Integrator blocks for heading and position.
5. Sine/cosine blocks using midpoint heading for the XY update.
6. Saturation and assertion blocks for command bounds and finite state.

Compare the resulting `x/y/yaw` vector to the Python software-in-loop trace.
The model is not an importable `.slx` file and does not claim Simulink
verification.
