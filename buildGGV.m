function G = buildGGV(p, nAy)
% BUILDGGV  GGV envelope on the speed grid the lap sim needs.
%   G = buildGGV(p, nAy)
%   Covers 1 m/s up to just below the top speed set by motor rpm. At the
%   top speed itself the motor has no force left, so the car can't hold
%   even ax = 0 and the envelope collapses; 0.995*vTop stays inside it.
if nargin < 2, nAy = 25; end
vTop  = p.pt.nmax * 2*pi/60 / p.pt.ratio * p.pt.rw;
vGrid = unique([1, 2.5:2.5:(0.995*vTop), 0.995*vTop]);
G = ggv(p, vGrid, nAy);
end
