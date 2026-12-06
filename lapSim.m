function R = lapSim(p, G, trk, v0)
% LAPSIM  Quasi-steady-state lap time simulation through the GGV envelope.
%   R = lapSim(p, G, trk, v0)
%   p   : parameters from params()
%   G   : GGV envelope from ggv() (build it once per car, reuse it)
%   trk : track from makeTrack()
%   v0  : start speed for an open track [m/s] (default 0, standing start).
%         Ignored for a loop: a loop is a flying lap.
%
%   R.t      : lap time [s]
%   R.v      : speed at each node [m/s]             (N+1 x 1)
%   R.s      : distance at each node [m]
%   R.time   : elapsed time at each node [s]
%   R.vLat   : cornering speed limit at each node [m/s]
%   R.ax     : longitudinal accel in each element [m/s^2]  (N x 1)
%   R.ay     : lateral accel at each node [m/s^2] (magnitude)
%   R.mode   : what limits each element: 1 = corner, 2 = accelerating,
%              3 = braking, 4 = top speed                   (N x 1)
%
% THE METHOD (three passes):
%   1. Cornering limit.  At each point the car can't go faster than the
%      speed where v^2*|k| = ayMax(v). Downforce makes ayMax grow with v,
%      so gentle curves may have no limit at all (then: top speed).
%   2. Forward pass.  Start slow and accelerate as hard as the GGV allows,
%      given the lateral g already being used:
%          v(i+1)^2 = v(i)^2 + 2*axAcc(v, ay)*ds
%      never exceeding the cornering limit.
%   3. Backward pass.  Run the track backwards, "accelerating" with the
%      braking limit, so the car always arrives at each corner able to
%      slow down for it:
%          v(i)^2 = v(i+1)^2 + 2*|axBrk(v, ay)|*ds
%   The real speed is the lower of the two passes at every point.
%
% For a loop, both passes start at the slowest corner apex, where the speed
% is known (it's exactly the cornering limit). That makes the lap periodic:
% the car finishes the lap at the speed it started it.

if nargin < 4, v0 = 0; end
k  = trk.k(:);  ds = trk.ds(:);
N  = numel(ds);

vTop = p.pt.nmax * 2*pi/60 / p.pt.ratio * p.pt.rw;   % motor rpm limit
vTop = min(vTop, max(G.v));                            % stay inside the GGV

%% 1. Cornering speed limit at each node
% A node sits between two elements, so use the tighter of the two.
kNode = max(abs([k(1); k]), abs([k; k(end)]));
if trk.closed                                          % wrap round the loop
    kNode(1) = max(abs(k(1)), abs(k(end)));
    kNode(end) = kNode(1);
end
vLat = cornerLimit(G, kNode, vTop);

%% Starting point for the passes
if trk.closed
    [~, i0] = min(vLat);                               % slowest apex
    % Re-order the elements so the passes start at node i0
    idxE  = mod((i0-1):(i0-1+N-1), N) + 1;             % elements in pass order
    kP  = k(idxE);  dsP = ds(idxE);
    vLatP = [vLat(idxE); vLat(idxE(1))];               % N+1 nodes, last = first
    vStartF = vLatP(1);
    vEndB   = vLatP(end);
else
    kP = k; dsP = ds; vLatP = vLat;
    vStartF = v0;
    vEndB   = vTop;                                    % no need to stop at the end
end

%% 2. Forward pass (accelerate)
vF = zeros(N+1, 1); vF(1) = min(vStartF, vLatP(1));
for i = 1:N
    ay = vF(i)^2 * kP(i);
    a  = axInterp(G, vF(i), ay, 'acc');
    vF(i+1) = min([sqrt(max(vF(i)^2 + 2*a*dsP(i), 0)), vLatP(i+1), vTop]);
end

%% 3. Backward pass (brake)
vB = zeros(N+1, 1); vB(end) = min(vEndB, vLatP(end));
for i = N:-1:1
    ay = vB(i+1)^2 * kP(i);
    a  = -axInterp(G, vB(i+1), ay, 'brk');             % braking decel, +ve
    vB(i) = min([sqrt(vB(i+1)^2 + 2*a*dsP(i)), vLatP(i), vTop]);
end

v = min(vF, vB);

%% Back to track order (loops were rotated to start at the slowest apex)
if trk.closed
    vT = zeros(N+1, 1);
    vT(idxE) = v(1:N);
    vT(N+1)  = vT(1);
    v = vT;
end

%% Time, accelerations, and what limits each element
dt   = 2 * ds ./ (v(1:N) + v(2:N+1));                  % trapezoidal: exact for constant accel
R.t  = sum(dt);
R.v  = v;
R.s  = trk.s(:);
R.time = [0; cumsum(dt)];
R.vLat = vLat;
R.ax = (v(2:N+1).^2 - v(1:N).^2) ./ (2 * ds);
R.ay = v.^2 .* kNode;                                  % magnitude
R.mode = 2 * ones(N, 1);
R.mode(R.ax < -0.05) = 3;
atLim = min(v(1:N) ./ vLat(1:N), v(2:N+1) ./ vLat(2:N+1)) > 0.995;
R.mode(atLim & abs(R.ax) < 0.5) = 1;
R.mode(min(v(1:N), v(2:N+1)) > 0.995 * vTop) = 4;
R.vTop = vTop;
end

%% ------------------------------------------------------------------------
function vLat = cornerLimit(G, kAbs, vTop)
% Lowest speed at which v^2*|k| exceeds ayMax(v). None -> top speed.
vg = linspace(G.v(1), vTop, 600)';
ayM = interp1(G.v, G.ayMax, vg, 'linear', 'extrap');
vLat = vTop * ones(size(kAbs));
for i = 1:numel(kAbs)
    if kAbs(i) < 1e-9, continue; end
    f = ayM - vg.^2 * kAbs(i);                          % +ve = car can hold it
    j = find(f < 0, 1);
    if isempty(j), continue; end                        % never limited
    if j == 1                                           % below the GGV grid
        vLat(i) = sqrt(ayM(1) / kAbs(i));
    else                                                % refine the crossing
        lo = vg(j-1); hi = vg(j);                       % by bisection
        for it = 1:30
            mid = 0.5 * (lo + hi);
            if interp1(G.v, G.ayMax, mid, 'linear', 'extrap') >= mid^2 * kAbs(i)
                lo = mid;
            else
                hi = mid;
            end
        end
        vLat(i) = lo;
    end
end
end

function a = axInterp(G, v, ay, which)
% Max acceleration ('acc') or braking ('brk', returned -ve) at (v, ay),
% read off the GGV. The GGV stores each speed's row from ay = 0 to ayMax,
% so it is looked up by the FRACTION of ayMax in use.
v   = min(max(v, G.v(1)), G.v(end));
ayM = interp1(G.v, G.ayMax, v);
rGrid = G.ay(1,:) / G.ayMax(1);                         % same for every row
r   = min(abs(ay) / ayM, rGrid(end));                   % at/over the limit: last row
if strcmp(which, 'acc'), tab = G.axAcc; else, tab = G.axBrk; end
a = interp2(rGrid, G.v, tab, r, v);
end
