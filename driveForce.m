function [F, limit] = driveForce(p, v)
% DRIVEFORCE  Maximum tractive force the powertrain can deliver at the road.
%   [F, limit] = driveForce(p, v)
%   v     : forward speed [m/s] (scalar or array)
%   F     : max total drive force at the rear tyres [N]
%   limit : which constraint sets F: 'torque', 'power' or 'speed'
%
% This is the powertrain limit only. Whether the tyres can actually
% transmit F is checked separately in carState (traction limit).
%
% Three limits, whichever is lowest:
%   torque : peak motor torque through the reduction  F = Tmax*ratio*eta/rw
%   power  : 80 kW at the accumulator                 F = Pmax*eta/v
%   speed  : beyond max motor speed the motor can't turn any faster

pt = p.pt;
v  = max(v, 0.1);                               % avoid divide-by-zero

F_torque = pt.Tmax * pt.ratio * pt.eta / pt.rw * ones(size(v));
F_power  = pt.Pmax * pt.eta ./ v;
F        = min(F_torque, F_power);

vmax = pt.nmax * 2*pi/60 / pt.ratio * pt.rw;    % top speed set by motor rpm
F(v >= vmax) = 0;

if nargout > 1
    limit = repmat({'torque'}, size(v));
    limit(F_power < F_torque) = {'power'};
    limit(v >= vmax) = {'speed'};
end
end
