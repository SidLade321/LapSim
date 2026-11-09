% TEST_GGV  Build the GGV envelope, plot it, and check it against the
% two-track model's steady-state skidpad limit.
%
% For the two-track comparison, put the TwoTrackModel repo next to this
% one (../TwoTrackModel). If it isn't there, that check is skipped.
p = params();
g = p.g;

%% 1. Build the GGV
vGrid = 5:2.5:37.5;
tic
G = ggv(p, vGrid, 25);
fprintf('GGV built for %d speeds in %.1f s\n', numel(vGrid), toc);
save('ggv_baseline.mat', 'G');

%% 2. Key numbers
fprintf('\n  Speed   | Max lateral | Max accel (straight) | Max braking (straight)\n');
for i = 1:numel(G.v)
    fprintf('  %4.1f m/s |   %.2f g    |       %.2f g         |       %.2f g\n', ...
        G.v(i), G.ayMax(i)/g, G.axAcc(i,1)/g, -G.axBrk(i,1)/g);
end

%% 3. Check against the two-track model at three corner radii
% The two-track model solves real slip angles (with Ackermann) but has no
% combined slip. The GGV has combined slip but assumes both tyres on an
% axle reach their peak together. Running the GGV with combined slip
% switched off (muxRatio huge, so drive force costs no grip) separates
% the two effects.
ttPath = fullfile('..', 'TwoTrackModel');
if exist(fullfile(ttPath, 'steadyState.m'), 'file')
    addpath(ttPath, '-end');              % this repo's files take priority
    pNoComb = p; pNoComb.tyre.muxRatio = 1e6;
    fprintf('\n Radius | Limit speed | Two-track | GGV            | GGV, no combined slip\n');
    for R = [9.125 20 40]                 % 9.125 m = FS skidpad centreline
        vs = 6:0.05:35;
        guess = []; vLim = NaN; ayTT = NaN;
        for k = 1:numel(vs)
            ss = steadyState(p, R, vs(k), guess);
            if ~ss.converged, break; end
            guess = [ss.delta; ss.vy];
            vLim = vs(k); ayTT = ss.ay;
        end
        ayG  = bisect(@(ay) carState(p,       vLim, 0, ay).ok, 0, 4*g);
        ayG0 = bisect(@(ay) carState(pNoComb, vLim, 0, ay).ok, 0, 4*g);
        fprintf(' %5.1f m | %5.2f m/s   | %.3f g   | %.3f g (%+.1f%%) | %.3f g (%+.1f%%)\n', ...
            R, vLim, ayTT/g, ayG/g, 100*(ayG/ayTT - 1), ayG0/g, 100*(ayG0/ayTT - 1));
    end
    rmpath(ttPath);
else
    disp('TwoTrackModel repo not found at ../TwoTrackModel, skipping comparison.');
end

%% 4. Plots
% g-g diagram: the envelope at three speeds
figure('Visible', 'off', 'Position', [100 100 600 560]);
hold on; grid on
show = [10 20 30];                        % speeds to draw [m/s]
cols = {'b', 'r', 'k'};
for n = 1:numel(show)
    [~, i] = min(abs(G.v - show(n)));
    ay  = G.ay(i,:) / g;
    ax  = [G.axAcc(i,:), fliplr(G.axBrk(i,:))] / g;   % top edge, then bottom edge
    ayc = [ay, fliplr(ay)];
    plot([ayc, -fliplr(ayc)], [ax, fliplr(ax)], cols{n}, 'LineWidth', 1.5);
end
iShow = arrayfun(@(x) find(abs(G.v - x) == min(abs(G.v - x)), 1), show);
lim = 1.1 * max([G.ayMax(iShow); -G.axBrk(iShow,1)]) / g;
axis([-lim lim -lim lim]); axis square
xlabel('Lateral accel [g]'); ylabel('Longitudinal accel [g]');
title('g-g diagram at three speeds');
legend('36 km/h', '72 km/h', '108 km/h', 'Location', 'southeast');
print('-dpng', '-r150', 'gg_diagram.png');

% Pure limits against speed
figure('Visible', 'off', 'Position', [100 100 800 450]);
hold on; grid on
plot(G.v*3.6, G.ayMax/g,       'b-o', 'LineWidth', 1.5);
plot(G.v*3.6, G.axAcc(:,1)/g,  'r-s', 'LineWidth', 1.5);
plot(G.v*3.6, -G.axBrk(:,1)/g, 'k-^', 'LineWidth', 1.5);
xlabel('Speed [km/h]'); ylabel('Acceleration [g]');
title('Straight-line and pure cornering limits against speed');
legend('Max lateral', 'Max acceleration', 'Max braking', 'Location', 'northwest');
print('-dpng', '-r150', 'ggv_limits.png');
disp('Saved gg_diagram.png and ggv_limits.png');
