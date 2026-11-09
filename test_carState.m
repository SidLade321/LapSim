% TEST_CARSTATE  Sanity checks on the combined-slip feasibility function.
p = params();
g = p.g;
pass = true;

%% 1. Rolling slowly in a straight line: nothing near the limit
% (the rears still carry a small drive force against rolling resistance)
s = carState(p, 0.1, 0, 0);
pass = check('slow straight line is feasible', s.ok) && pass;
pass = check('slow straight line uses under 5% of grip', max(s.util) < 0.05) && pass;
pass = check('fronts carry no force', all(s.util(1:2) < 1e-12)) && pass;

%% 2. Steady cornering: both tyres on an axle work equally hard
s = carState(p, 15, 0, 1.0*g);
pass = check('1 g corner is feasible', s.ok) && pass;
pass = check('equal utilisation, front left/right', abs(s.util(1) - s.util(2)) < 1e-9) && pass;
fprintf('      1 g corner utilisation [FL FR RL RR] = %s\n', mat2str(s.util, 3));
% Rear left/right differ slightly: the rears also carry the drive force
% needed against drag, and the open diff splits it equally.

%% 3. Forces add up to what Newton's second law needs
s = carState(p, 15, 0.5*g, 0.8*g);
Fres = 0.5*p.rho*p.CdA*15^2 + p.Crr*sum(s.Fz);
pass = check('sum Fy = m*ay', abs(sum(s.Fy) - p.m*0.8*g) < 1e-6) && pass;
pass = check('sum Fx = m*ax + drag + rolling', ...
             abs(sum(s.Fx) - (p.m*0.5*g + Fres)) < 1e-6) && pass;

%% 4. Braking uses all four wheels in the set balance
s = carState(p, 20, -1.0*g, 0);
pass = check('braking front share = brake balance', ...
             abs(sum(s.Fx(1:2)) / sum(s.Fx) - p.brake.balF) < 1e-9) && pass;

%% 5. Far beyond the grip limit must fail
pass = check('3 g corner is NOT feasible', ~carState(p, 15, 0, 3*g).ok) && pass;

%% 6. Open diff vs ideal diff, accelerating out of a corner
% The open diff sends equal force to both rears, so the unloaded inside
% rear saturates first. An ideal diff should never be worse.
p2 = p; p2.pt.diff = 'ideal';
axOpen  = axLimits(p,  12, 1.0*g);
axIdeal = axLimits(p2, 12, 1.0*g);
fprintf('      max accel at 12 m/s, 1 g lateral: open %.3f g, ideal %.3f g\n', ...
        axOpen/g, axIdeal/g);
pass = check('ideal diff >= open diff', axIdeal >= axOpen - 1e-9) && pass;

if pass, disp('All carState checks passed.'); else, disp('SOME CHECKS FAILED.'); end
