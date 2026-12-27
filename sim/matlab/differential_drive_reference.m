function trace = differential_drive_reference(duration_s, dt_s, left_command, right_command)
% Reference fixed-step differential-drive model; values are educational assumptions.
% Run in MATLAB or GNU Octave: trace = differential_drive_reference(2, 0.01, 0.5, 0.5)
  if nargin < 1, duration_s = 2.0; end
  if nargin < 2, dt_s = 0.01; end
  if nargin < 3, left_command = 0.5; end
  if nargin < 4, right_command = 0.5; end
  if duration_s <= 0 || dt_s <= 0 || abs(left_command) > 1 || abs(right_command) > 1
    error('Invalid simulation input');
  end
  wheel_radius_m = 0.05;
  wheel_base_m = 0.30;
  max_wheel_rad_s = 16.0;
  samples = floor(duration_s / dt_s) + 1;
  trace = zeros(samples, 4); % time, x, y, yaw
  for k = 2:samples
    wl = left_command * max_wheel_rad_s;
    wr = right_command * max_wheel_rad_s;
    v = wheel_radius_m * (wl + wr) / 2.0;
    omega = wheel_radius_m * (wr - wl) / wheel_base_m;
    yaw_mid = trace(k-1, 4) + omega * dt_s / 2.0;
    trace(k, 1) = trace(k-1, 1) + dt_s;
    trace(k, 2) = trace(k-1, 2) + v * cos(yaw_mid) * dt_s;
    trace(k, 3) = trace(k-1, 3) + v * sin(yaw_mid) * dt_s;
    trace(k, 4) = trace(k-1, 4) + omega * dt_s;
  end
end
