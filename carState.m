function s = carState(p, v, ax, ay)
% CARSTATE  Can the car hold this combination of speed, ax and ay?
%   s = carState(p, v, ax, ay)
%   v  : forward speed [m/s]
%   ax : longitudinal accel [m/s^2], +ve = accelerating, -ve = braking
%   ay : lateral accel [m/s^2] (sign doesn't matter, the car is symmetric)
%
%   s.ok    : true if every tyre is inside its friction ellipse and the
%             powertrain can supply the drive force
%   s.util  : friction ellipse utilisation per tyre [FL FR RL RR] (1 = at limit)
%   s.Fz    : vertical loads [N]
%   s.Fx, s.Fy : longitudinal and lateral force each tyre must produce [N]
%   s.Fdrive : drive force needed [N] (0 when braking)
%
% Quasi-static: the car is treated as a point in steady state at each
% instant, so each tyre's force follows directly from ax and ay.
%
% How the forces are shared out:
%   Lateral, between axles : yaw moment balance (front carries m*ay*b/L)
%   Lateral, left/right    : in proportion to each tyre's peak grip, so both
%                            tyres on an axle work equally hard
%   Drive                  : rear only. 'open' diff gives equal force left
%                            and right, so the unloaded inside rear limits it
%   Braking                : split front/rear by brake balance, equal left/right
%
% Combined slip uses a friction ellipse per tyre:
%   util = sqrt( (Fx/Dx)^2 + (Fy/Dy)^2 ),  must be <= 1

ay = abs(ay);
m  = p.m;

%% Vertical loads (from the two-track model's load transfer)
wstate = warning('off', 'loadTransfer:wheelLift');
Fz = loadTransfer(p, ax, ay, v);
warning(wstate);

%% Peak grip per tyre (load-sensitive, from the two-track tyre model)
[~, Dy] = tyreLateral(p, 0, Fz);
Dx = p.tyre.muxRatio * Dy;

%% Lateral force needed per tyre
FyF = m * ay * p.b / p.L;
FyR = m * ay * p.a / p.L;
Fy  = [FyF * share(Dy(1:2)), FyR * share(Dy(3:4))];

%% Longitudinal force needed per tyre
Fdrag = 0.5 * p.rho * p.CdA * v^2;
Froll = p.Crr * sum(max(Fz, 0));
Fx_total = m * ax + Fdrag + Froll;     % net force the tyres must produce

if Fx_total >= 0                        % driving: rear wheels only
    if strcmp(p.pt.diff, 'ideal')
        Fx = [0, 0, Fx_total * share(Dy(3:4))];
    else                                % open diff: equal split
        Fx = [0, 0, Fx_total/2, Fx_total/2];
    end
    s.Fdrive = Fx_total;
    powertrainOK = Fx_total <= driveForce(p, v);
else                                    % braking: all four wheels
    B  = -Fx_total;
    Fx = -[p.brake.balF*B/2, p.brake.balF*B/2, ...
           (1-p.brake.balF)*B/2, (1-p.brake.balF)*B/2];
    s.Fdrive = 0;
    powertrainOK = true;
end

%% Friction ellipse
util = sqrt((Fx ./ max(Dx, eps)).^2 + (Fy ./ max(Dy, eps)).^2);
util(Fz <= 0) = Inf;                    % lifted wheel: nothing is possible

s.ok   = all(util <= 1) && powertrainOK;
s.util = util;
s.Fz   = Fz;
s.Fx   = Fx;
s.Fy   = Fy;
end

function f = share(D)
% Fraction of an axle's force taken by each tyre, in proportion to its grip.
if sum(D) <= 0
    f = [0.5, 0.5];
else
    f = D / sum(D);
end
end
