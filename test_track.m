% TEST_TRACK  Build the three tracks, check their geometry and plot them.
names = {'skidpad', 'accel', 'endurance'};
allOK = true;

for n = 1:numel(names)
    trk = makeTrack(names{n});
    fprintf('\n%s: %d elements, length %.1f m\n', trk.name, numel(trk.ds), trk.L);
    allOK = check('element lengths add up to the track length', ...
        abs(sum(trk.ds) - trk.L) < 1e-9) && allOK;
    if trk.closed
        allOK = check('loop turns through exactly 360 deg', ...
            abs(trk.heading - 2*pi) < 1e-9) && allOK;
        allOK = check(sprintf('loop closes (gap %.1e m)', trk.closure), ...
            trk.closure < 1e-3) && allOK;
    end
end

%% Skidpad: length should be one circumference
trk = makeTrack('skidpad');
allOK = check('skidpad length = 2*pi*9.125 m', abs(trk.L - 2*pi*9.125) < 1e-9) && allOK;

%% Endurance: check the layout against the course guidelines
trk = makeTrack('endurance');
segs = trk.segs;
isS  = strcmp(segs(:,1), 'S');
Ls   = cell2mat(segs(isS, 2));
Rs   = cell2mat(segs(~isS, 2));
fprintf('\nEndurance-style lap: %.0f m, longest straight %.1f m, tightest radius %.0f m\n', ...
    trk.L, max(Ls), min(Rs));
fprintf('Solved straights: main %.1f m, back %.1f m\n', segs{1,2}, segs{8,2});
allOK = check('longest straight <= 77 m (FSAE guideline)', max(Ls) <= 77) && allOK;

%% Plot the endurance layout
figure('Visible', 'off', 'Position', [100 100 700 520]);
plot(trk.x, trk.y, 'k-', 'LineWidth', 1.5); hold on; grid on
plot(trk.x(1), trk.y(1), 'ro', 'MarkerFaceColor', 'r');
axis equal
xlabel('x [m]'); ylabel('y [m]');
title(sprintf('Endurance-style layout, %.0f m (start/finish in red, anticlockwise)', trk.L));
print('-dpng', '-r150', 'track_endurance.png');

if allOK, disp('All track checks passed.'); else, disp('SOME TRACK CHECKS FAILED.'); end
