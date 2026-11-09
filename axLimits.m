function [axAcc, axBrk] = axLimits(p, v, ay)
% AXLIMITS  Max acceleration and max braking at a given speed and lateral g.
%   [axAcc, axBrk] = axLimits(p, v, ay)
%   axAcc : most forward accel the car can hold [m/s^2] (>= 0)
%   axBrk : most braking the car can hold [m/s^2] (<= 0)
%   Each is a bisection on carState's yes/no answer.
g = p.g;
axAcc =  bisect(@(ax) carState(p, v,  ax, ay).ok, 0, 3*g);
axBrk = -bisect(@(ax) carState(p, v, -ax, ay).ok, 0, 4*g);
end
