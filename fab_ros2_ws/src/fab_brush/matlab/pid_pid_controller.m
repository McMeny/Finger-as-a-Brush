function [steer, speed, mem, drive] = pid_pid_controller(s, info, mem)
% MY_CONTROLLER  Your controller for the MuJoCo car. Called every control step.
%
% Inputs
%   s     car state now:  s.x, s.y   rear-axle position (m)
%                         s.theta    heading (rad, 0 = +x, anticlockwise positive)
%                         s.v        forward speed (m/s)
%                         s.t        sim time (s),  s.k  step number (0, 1, 2, ...)
%   info  the run:        info.path       N x 2 waypoints [x y] (m) in driving order
%                         info.closed     true for a loop track, false for an open path
%                         info.speed      target speed from fab_settings (m/s)
%                         info.ctrl_dt    time between calls (s)
%                         info.wheelbase  0.16 m,  info.max_steer  0.5 rad
%   mem   your memory between calls: an empty struct on the first call, then
%         whatever you returned last time (use it for integrators, indices, ...)
%
% Outputs
%   steer  front-wheel steering angle (rad), + = turn left. The car limits it to +/-0.5.
%   speed  target speed (m/s). The sim's own PID turns it into motor torque.
%   mem    the memory to hand back next call
%
% The example below is the same pure pursuit as the Python controller.
% Replace it with your own design.

% Steering (PID) controller starts here

% constants

path = info.path;
N = size(path, 1);
maxSteer = info.max_steer;
Kp = 3;
Ki = 5;
Kd = 0;

% create object once and reuse after from here. However, may not be needed
% as you can get actual car info from s.x, s.y, s.theta
% tells us: is there no target_id stored yet? Then start at the first
% waypoint

if ~isfield(mem, 'target_id')
    mem.target_id = 1;
    mem.steer_int = 0;
    mem.steer_prev_error = [];
end

nx = path(end, 1);
ny = path(end, 2);

prev_dist = Inf;

for i = mem.target_id:N
    dx = path(i, 1) - s.x;
    dy = path(i, 2) - s.y;
    dist = hypot(dx, dy);
    
    if dist < prev_dist
        mem.target_id = i;
        nx = path(i, 1);
        ny = path(i, 2);
        prev_dist = dist;
    else
        break

    end

end

ex = s.x - nx;
ey = s.y - ny;

if mem.target_id < N
    tx = path(mem.target_id + 1, 1) - path(mem.target_id, 1);
    ty = path(mem.target_id + 1, 2) - path(mem.target_id, 2);
else
    tx = path(mem.target_id, 1) - path(mem.target_id - 1, 1);
    ty = path(mem.target_id, 2) - path(mem.target_id - 1, 2);
end

cte = (tx*ey - ty*ex) / hypot(tx, ty);
P = Kp * cte;

mem.steer_int = mem.steer_int + cte * info.ctrl_dt;

I = Ki * mem.steer_int;

if isempty(mem.steer_prev_error)
    steer_derivative_part = 0.0;
else
    steer_derivative_part = Kd * (cte - mem.steer_prev_error) / info.ctrl_dt;
end

mem.steer_prev_error = cte;

steer_u_output = - (P + I + steer_derivative_part);

steer = clip(steer_u_output, -maxSteer, maxSteer);

speed = info.speed;

% speed control code

if ~isfield(mem, 'int_sig')
    mem.int_sig = 0;
    mem.prev_error = [];
end

Kp = 3.0;
Ki = 5.0;
Kd = 0;

e = info.speed - s.v;
prop_sig = e * Kp;

mem.int_sig = mem.int_sig + e * info.ctrl_dt;
integral_part = Ki * mem.int_sig;

if isempty(mem.prev_error)
    derivative_part = 0.0;
else
    derivative_part = Kd * (e - mem.prev_error) / info.ctrl_dt;
end

mem.prev_error = e;

u_output = prop_sig + integral_part + derivative_part;
drive = clip(u_output, -1, 1);

end
