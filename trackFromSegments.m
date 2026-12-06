function trk = trackFromSegments(name, segs, ds, closed, free)
% TRACKFROMSEGMENTS  Build a track as curvature against distance.
%   trk = trackFromSegments(name, segs, ds, closed, free)
%   segs   : cell array, one row per segment
%              {'S', L, 0}       straight of length L [m] (third column unused)
%              {'L', R, deg}     left turn, radius R [m], through deg degrees
%              {'R', R, deg}     right turn
%            A straight's length can be NaN if it is listed in FREE.
%   ds     : target element length [m] (each segment is split into whole
%            elements no longer than ds)
%   closed : true for a loop (endurance, skidpad), false for a sprint
%   free   : (optional) indices of two straights whose lengths are solved
%            so the loop closes exactly (see below)
%
%   trk.name, trk.closed
%   trk.ds  : element lengths [m]                  (N x 1)
%   trk.k   : curvature of each element [1/m]      (N x 1), +ve = left
%   trk.s   : distance at each node [m]            (N+1 x 1)
%   trk.x, trk.y : node positions for plotting [m] (N+1 x 1)
%   trk.L   : total length [m]
%
% WHY CURVATURE?  The lap sim only needs to know how tight the road is at
% each point: the cornering speed limit is v^2 * |k| <= ayMax(v). x and y
% are only for drawing the map.
%
% CLOSING THE LOOP.  Curvature fixes every heading, so a straight's length
% moves the end point along a fixed direction: the end point is LINEAR in
% the straight lengths. With the headings summing to 360 deg, choosing two
% non-parallel straights as unknowns gives two linear equations (end x = 0,
% end y = 0), solved exactly with one backslash.

if nargin < 5, free = []; end

if ~isempty(free)
    segs0 = setLen(segs, free, [0 0]);
    e0 = endPoint(segs0);
    e1 = endPoint(setLen(segs, free, [1 0])) - e0;   % effect of 1 m on straight 1
    e2 = endPoint(setLen(segs, free, [0 1])) - e0;   % effect of 1 m on straight 2
    Lfree = [e1, e2] \ (-e0);
    if any(Lfree <= 0)
        error('trackFromSegments:noClose', ...
            'Closing the loop needs a negative straight (%.1f, %.1f m). Change the layout.', Lfree);
    end
    segs = setLen(segs, free, Lfree);
end

%% Discretise into elements
dsAll = []; kAll = [];
for i = 1:size(segs, 1)
    [len, k] = segInfo(segs(i,:));
    n = max(1, ceil(len / ds - 1e-9));
    dsAll = [dsAll; repmat(len/n, n, 1)];   %#ok<AGROW>
    kAll  = [kAll;  repmat(k,     n, 1)];   %#ok<AGROW>
end

%% Integrate heading and position (exact along each arc)
N   = numel(dsAll);
psi = 0; x = zeros(N+1,1); y = zeros(N+1,1);
for i = 1:N
    k = kAll(i); psi2 = psi + k * dsAll(i);
    if k == 0
        x(i+1) = x(i) + dsAll(i) * cos(psi);
        y(i+1) = y(i) + dsAll(i) * sin(psi);
    else
        x(i+1) = x(i) + (sin(psi2) - sin(psi)) / k;
        y(i+1) = y(i) + (cos(psi) - cos(psi2)) / k;
    end
    psi = psi2;
end

trk.name   = name;
trk.closed = closed;
trk.ds     = dsAll;
trk.k      = kAll;
trk.s      = [0; cumsum(dsAll)];
trk.x      = x;
trk.y      = y;
trk.L      = trk.s(end);
trk.segs   = segs;                 % with any free lengths filled in
trk.closure = hypot(x(end) - x(1), y(end) - y(1));   % gap at the end [m]
trk.heading = psi;                 % total heading change [rad]
end

function segs = setLen(segs, idx, L)
for j = 1:numel(idx)
    segs{idx(j), 2} = L(j);
end
end

function e = endPoint(segs)
% Exact end point of a segment list (arcs integrated analytically).
psi = 0; e = [0; 0];
for i = 1:size(segs, 1)
    [len, k] = segInfo(segs(i,:));
    if k == 0
        e = e + len * [cos(psi); sin(psi)];
    else
        psi2 = psi + k * len;
        e = e + [sin(psi2) - sin(psi); cos(psi) - cos(psi2)] / k;
        psi = psi2;
    end
end
end

function [len, k] = segInfo(seg)
switch seg{1}
    case 'S'
        len = seg{2}; k = 0;
    case {'L', 'R'}
        R = seg{2}; th = seg{3} * pi/180;
        len = R * th;
        k = 1 / R;
        if seg{1} == 'R', k = -k; end
    otherwise
        error('Unknown segment type %s', seg{1});
end
end
