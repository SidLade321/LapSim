function trk = makeTrack(which, ds)
% MAKETRACK  The three Formula Student tracks used by the lap sim.
%   trk = makeTrack(which, ds)
%   which : 'skidpad', 'accel' or 'endurance'
%   ds    : element length [m] (default 0.5)
%
%   skidpad   : one timed lap of the skidpad circle, on the centreline.
%               Inner circle 15.25 m diameter + half the 3 m track width
%               gives a 9.125 m centreline radius. The real event is a
%               figure of eight; the timed part is one full steady lap of
%               each circle, and the car is symmetric, so one circle is
%               enough. Treated as a loop (flying lap, already at speed).
%   accel     : 75 m straight from a standing start (open, not a loop).
%   endurance : an INVENTED endurance-style lap (~0.75 km), laid out to
%               the Formula SAE endurance course guidelines:
%                 straights <= 77 m with hairpins at both ends,
%                 <= 61 m with wide turns at the ends,
%                 constant turns 30-54 m diameter,
%                 hairpins >= 9 m outside diameter,
%                 slaloms with cones 9-15 m apart, plus chicanes.
%               It is NOT a real competition track: real layouts change
%               every year and aren't published as data. Use it to compare
%               setups, not to predict a real lap time.

if nargin < 2, ds = 0.5; end

switch which
    case 'skidpad'
        R = 9.125;
        trk = trackFromSegments('Skidpad', {'L', R, 360}, ds, true);

    case 'accel'
        trk = trackFromSegments('Acceleration', {'S', 75, 0}, ds, false);

    case 'endurance'
        % Radii are on the racing line, which runs wider than the cone
        % geometry, so hairpins here use 6-7 m rather than the 4.5 m minimum.
        segs = {
            'S', NaN, 0     % 1  main straight: solved to close the loop
            'L', 15, 30     %    slalom: four arcs, net heading change zero
            'R', 15, 60     %    (cones about 12 m apart)
            'L', 15, 60
            'R', 15, 30
            'S', 45, 0
            'L', 25, 90     %    constant turn, 50 m diameter
            'S', NaN, 0     % 8  back straight: solved to close the loop
            'L', 12, 40     %    chicane
            'R', 12, 80
            'L', 12, 40
            'S', 20, 0
            'L', 6, 180     %    hairpin
            'S', 18, 0
            'R', 20, 90     %    constant turn, 40 m diameter
            'S', 55, 0
            'L', 30, 60     %    decreasing-radius turn: 60 m then 36 m diameter
            'L', 18, 60
            'S', 35, 0
            'R', 7, 180     %    hairpin
            'S', 40, 0
            'L', 20, 60
            'S', 30, 0
            'L', 25, 90
            'S', 30, 0
            'L', 22, 90
            'S', 20, 0
            };
        trk = trackFromSegments('Endurance-style', segs, ds, true, [1 8]);

    otherwise
        error('makeTrack: unknown track "%s"', which);
end
end
