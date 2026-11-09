function x = bisect(okFn, lo, hi)
% BISECT  Largest x in [lo, hi] for which okFn(x) is true.
%   Assumes okFn is true below some threshold and false above it.
%   Returns lo if okFn(lo) is false, hi if okFn(hi) is true.
if ~okFn(lo), x = lo; return; end
if okFn(hi),  x = hi; return; end
for k = 1:40                              % 40 halvings: ~1e-12 of the range
    mid = 0.5 * (lo + hi);
    if okFn(mid), lo = mid; else, hi = mid; end
end
x = lo;
end
