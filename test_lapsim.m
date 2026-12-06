% TEST_LAPSIM  Check the solver against hand calculations, then run the
% three events for the car in params.m and plot the results.
allOK = true;

%% 1. Hand checks with a made-up "toy" GGV
% Constant 1.0 g acceleration, 1.5 g braking and 1.4 g cornering at every
% speed, with no combined slip. Simple enough to solve by hand.
g = 9.81;
T.v      = (1:1:60)';
T.ayMax  = 1.4 * g * ones(size(T.v));
T.ay     = T.ayMax * linspace(0, 1, 25);
T.axAcc  = 1.0 * g * ones(size(T.ay));
T.axBrk  = -1.5 * g * ones(size(T.ay));
pT = params(); pT.pt.nmax = 1e5;            % no top speed in the way

% (a) Standing start over 75 m: s = a*t^2/2  ->  t = sqrt(2*s/a)
R = lapSim(pT, T, makeTrack('accel', 0.25));
tHand = sqrt(2 * 75 / g);
allOK = check(sprintf('toy accel: %.4f s vs hand %.4f s', R.t, tHand), ...
    abs(R.t - tHand) < 1e-3) && allOK;

% (b) Steady circle: v = sqrt(ay*R), t = 2*pi*R / v
R = lapSim(pT, T, makeTrack('skidpad'));
tHand = 2*pi*9.125 / sqrt(1.4 * g * 9.125);
allOK = check(sprintf('toy skidpad: %.4f s vs hand %.4f s', R.t, tHand), ...
    abs(R.t - tHand) < 1e-6) && allOK;

% (c) Braking distance: 60 m straight into a 10 m radius hairpin. The car
% must brake from the straight to the corner speed sqrt(1.4 g * 10) at
% 1.5 g. Check it starts braking at the right point.
segs = {'S', 200, 0; 'L', 10, 180; 'S', 200, 0; 'L', 10, 180};
trkT = trackFromSegments('Toy oval', segs, 0.1, true);
R = lapSim(pT, T, trkT);
vC = sqrt(1.4 * g * 10);
iC = find(trkT.k > 0, 1);                       % node at corner entry
vEntry = R.v(iC);
allOK = check(sprintf('toy oval: corner entry %.3f m/s vs hand %.3f m/s', vEntry, vC), ...
    abs(vEntry - vC) < 0.01) && allOK;
% Peak speed on a 200 m straight: accelerate at 1 g, brake at 1.5 g.
% v^2 = vC^2 + 2*1.0g*x = vC^2 + 2*1.5g*(200 - x)  ->  solve for x
x = (2*1.5*g*200) / (2*1.0*g + 2*1.5*g);
vPeakHand = sqrt(vC^2 + 2*g*x);
allOK = check(sprintf('toy oval: peak %.3f m/s vs hand %.3f m/s', max(R.v), vPeakHand), ...
    abs(max(R.v) - vPeakHand) < 0.05) && allOK;

%% 2. The car in params.m
p = params();
tic; G = buildGGV(p); fprintf('\nGGV built in %.1f s\n', toc);
names = {'skidpad', 'accel', 'endurance'};
for n = 1:numel(names)
    trk = makeTrack(names{n});
    Res.(names{n}) = lapSim(p, G, trk);
    R = Res.(names{n});
    fprintf('%-16s %7.3f s   top %5.1f km/h   min %5.1f km/h   average %5.1f km/h\n', ...
        trk.name, R.t, max(R.v)*3.6, min(R.v)*3.6, trk.L/R.t*3.6);
end

% Skidpad hand check: the lap is at the cornering limit all the way round
R = Res.skidpad;
allOK = check('skidpad speed is constant (steady state)', max(R.v) - min(R.v) < 1e-9) && allOK;
ayM = interp1(G.v, G.ayMax, R.v(1));
allOK = check('skidpad: v^2/R equals the GGV lateral limit', ...
    abs(R.v(1)^2/9.125 - ayM) / ayM < 1e-3) && allOK;

% Endurance: time spent in each mode
R = Res.endurance; trk = makeTrack('endurance');
dt = diff(R.time);
labels = {'cornering at the limit', 'accelerating', 'braking', 'at top speed'};
fprintf('\nEndurance-style lap, share of lap time:\n');
for m = 1:4
    fprintf('  %-24s %5.1f %%\n', labels{m}, 100 * sum(dt(R.mode == m)) / R.t);
end

%% 3. Convergence with element length (like a mesh study)
fprintf('\nElement length study, endurance-style lap:\n');
dsList = [2 1 0.5 0.25];
tList = zeros(size(dsList));
for j = 1:numel(dsList)
    tList(j) = lapSim(p, G, makeTrack('endurance', dsList(j))).t;
    fprintf('  ds = %4.2f m : %.4f s\n', dsList(j), tList(j));
end
allOK = check('lap time changes < 0.1 % from ds = 0.5 m to 0.25 m', ...
    abs(tList(3) - tList(4)) / tList(4) < 1e-3) && allOK;

%% 4. Plots
% Speed trace with the cornering limit
figure('Visible', 'off', 'Position', [100 100 900 420]);
vLatPlot = R.vLat * 3.6;
vLatPlot(R.vLat >= 0.999 * R.vTop) = NaN;     % only draw it where a corner limits speed
plot(R.s, vLatPlot, '-', 'Color', [1 0.6 0.6], 'LineWidth', 3); hold on; grid on
plot(R.s, R.v * 3.6, 'b-', 'LineWidth', 1.5);
xlabel('Distance [m]'); ylabel('Speed [km/h]');
title(sprintf('Endurance-style lap: %.2f s', R.t));
legend('Cornering limit', 'Simulated speed', 'Location', 'southeast');
ylim([0, 1.1 * R.vTop * 3.6]);
print('-dpng', '-r150', 'speed_trace.png');

% Track map coloured by speed
figure('Visible', 'off', 'Position', [100 100 760 560]);
scatter(trk.x, trk.y, 12, R.v * 3.6, 'filled'); hold on
plot(trk.x(1), trk.y(1), 'ko', 'MarkerSize', 9, 'LineWidth', 1.5);
axis equal; grid on; colormap(jet); cb = colorbar; ylabel(cb, 'Speed [km/h]');
xlabel('x [m]'); ylabel('y [m]');
title('Speed around the endurance-style lap (start/finish circled)');
print('-dpng', '-r150', 'track_speed_map.png');

% Acceleration run
R = Res.accel;
figure('Visible', 'off', 'Position', [100 100 700 420]);
plot(R.time, R.v * 3.6, 'b-', 'LineWidth', 1.5); grid on
xlabel('Time [s]'); ylabel('Speed [km/h]');
title(sprintf('75 m acceleration run: %.3f s', R.t));
print('-dpng', '-r150', 'accel_run.png');

save('lapsim_baseline.mat', 'Res', 'G');
if allOK, disp('All lap sim checks passed.'); else, disp('SOME LAP SIM CHECKS FAILED.'); end
