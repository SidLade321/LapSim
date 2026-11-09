function G = ggv(p, vGrid, nAy)
% GGV  Performance envelope: max acceleration and braking against lateral g.
%   G = ggv(p, vGrid, nAy)
%   vGrid : speeds to evaluate [m/s]
%   nAy   : number of lateral accel points per speed (default 25)
%
%   G.v      : speeds [m/s]                         (nv x 1)
%   G.ayMax  : max lateral accel at steady speed     (nv x 1) [m/s^2]
%   G.ay     : lateral accel points, 0..ayMax         (nv x nAy)
%   G.axAcc  : max forward accel at each (v, ay)      (nv x nAy) [m/s^2]
%   G.axBrk  : max braking decel at each (v, ay), -ve (nv x nAy) [m/s^2]
%
% For each speed:
%   1. Find the most lateral g the car can hold at constant speed (ax = 0).
%   2. At lateral g values from 0 up to that limit, find the most
%      acceleration and the most braking that keep every tyre inside its
%      friction ellipse (carState).
% All searches are bisections on carState's yes/no answer (see bisect.m).

if nargin < 3, nAy = 25; end
g  = p.g;
nv = numel(vGrid);

G.v     = vGrid(:);
G.ayMax = zeros(nv, 1);
G.ay    = zeros(nv, nAy);
G.axAcc = zeros(nv, nAy);
G.axBrk = zeros(nv, nAy);

for i = 1:nv
    v = vGrid(i);
    ayMax = bisect(@(ay) carState(p, v, 0, ay).ok, 0, 4*g);
    ays   = linspace(0, ayMax, nAy);
    ays(end) = ayMax * 0.9999;           % stay just inside the limit

    for j = 1:nAy
        [G.axAcc(i,j), G.axBrk(i,j)] = axLimits(p, v, ays(j));
    end
    G.ayMax(i) = ayMax;
    G.ay(i,:)  = ays;
end
end
