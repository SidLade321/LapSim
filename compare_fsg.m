% COMPARE_FSG  Plausibility check: where would this car's simulated times
% sit in the real Formula Student Germany 2026 results?
%
% This is a PLAUSIBILITY check, not validation. The car in params.m is a
% generic placeholder car, not any team's car, so the question is only
% "does the simulation land inside the real field, for the right reasons?"
%
% Source: official FSG 2026 results PDFs, best time per team including
% penalties (all classes together, as published):
%   https://www.formulastudent.de/uploads/tx_fsg/scoring2/pdf/FSG26_Acceleration_Results_v2_rp00026.pdf
%   https://www.formulastudent.de/uploads/tx_fsg/scoring2/pdf/FSG26_Skidpad_Results_v2_rp00029.pdf
% Teams tied on the minimum score (probably slower than the scoring
% cut-off or heavily penalised) are left out.

%% FSG 2026 results [s], fastest first
accelFSG = [3.369 3.373 3.405 3.407 3.408 3.439 3.443 3.454 3.486 3.489 ...
            3.519 3.521 3.523 3.524 3.531 3.539 3.539 3.580 3.600 3.603 ...
            3.619 3.641 3.650 3.677 3.683 3.737 3.758 3.795 3.807 3.810 ...
            3.877 3.932 3.939 3.967 4.030 4.063 4.085 4.119 4.135 4.285 ...
            4.295 4.296 4.382 4.492 4.493 4.571 4.583 4.755 4.780 4.891 ...
            4.917 4.938 4.944 5.095];
skidFSG  = [4.678 4.754 4.824 4.843 4.856 4.900 4.906 4.939 4.963 4.976 ...
            4.979 4.995 5.001 5.004 5.027 5.050 5.058 5.145 5.172 5.215 ...
            5.241 5.259 5.280 5.291 5.302 5.315 5.328 5.329 5.340 5.342 ...
            5.367 5.378 5.495 5.527 5.570 5.577 5.694 5.740 5.850 5.886 ...
            5.927 6.093 6.246];

%% Simulate
p = params();
G = buildGGV(p);
tAcc  = lapSim(p, G, makeTrack('accel')).t;
tSkid = lapSim(p, G, makeTrack('skidpad')).t;

% Skidpad from the two-track model too (it solves real slip angles, so it
% is the more careful estimate of the skidpad limit; see the Stage 2 check)
tSkidTT = NaN;
ttPath = fullfile('..', 'TwoTrackModel');
if exist(fullfile(ttPath, 'steadyState.m'), 'file')
    addpath(ttPath, '-end');
    guess = []; vLim = NaN;
    for v = 6:0.01:16
        ss = steadyState(p, 9.125, v, guess);
        if ~ss.converged, break; end
        guess = [ss.delta; ss.vy]; vLim = v;
    end
    rmpath(ttPath);
    tSkidTT = 2*pi*9.125 / vLim;
end

%% Where would these times rank?
place = @(t, field) sum(field < t) + 1;
fprintf('\n%-34s %8s %10s %18s\n', 'Event', 'Time', 'Place', 'FSG 2026 range');
fprintf('%-34s %7.3f s %4d of %2d %9.3f - %.3f s\n', 'Acceleration (lap sim)', tAcc, ...
    place(tAcc, accelFSG), numel(accelFSG) + 1, accelFSG(1), accelFSG(end));
fprintf('%-34s %7.3f s %4d of %2d %9.3f - %.3f s\n', 'Skidpad (lap sim, GGV)', tSkid, ...
    place(tSkid, skidFSG), numel(skidFSG) + 1, skidFSG(1), skidFSG(end));
if ~isnan(tSkidTT)
    fprintf('%-34s %7.3f s %4d of %2d\n', 'Skidpad (two-track model)', tSkidTT, ...
        place(tSkidTT, skidFSG), numel(skidFSG) + 1);
end
fprintf('Field medians: acceleration %.3f s, skidpad %.3f s\n', median(accelFSG), median(skidFSG));

%% What a perfect driver is worth (the sim has no driver)
% The sim launches perfectly and holds the limit exactly, which no real
% driver does. Real best runs also include traction control limits, launch
% slip and line choice. So the sim SHOULD sit faster than a real car with
% the same parameters.

%% Plot
figure('Visible', 'off', 'Position', [100 100 900 380]);
subplot(1, 2, 1);
plot(accelFSG, 1:numel(accelFSG), 'k.', 'MarkerSize', 12); hold on; grid on
plot([tAcc tAcc], [0 numel(accelFSG)+1], 'b-', 'LineWidth', 2);
set(gca, 'YDir', 'reverse'); xlabel('Time [s]'); ylabel('Place');
title('Acceleration, FSG 2026'); legend('Teams', 'Lap sim', 'Location', 'southwest');
subplot(1, 2, 2);
plot(skidFSG, 1:numel(skidFSG), 'k.', 'MarkerSize', 12); hold on; grid on
plot([tSkid tSkid], [0 numel(skidFSG)+1], 'b-', 'LineWidth', 2);
if ~isnan(tSkidTT)
    plot([tSkidTT tSkidTT], [0 numel(skidFSG)+1], 'r--', 'LineWidth', 2);
    legend('Teams', 'Lap sim (GGV)', 'Two-track model', 'Location', 'southwest');
else
    legend('Teams', 'Lap sim', 'Location', 'southwest');
end
set(gca, 'YDir', 'reverse'); xlabel('Time [s]'); ylabel('Place');
title('Skidpad, FSG 2026');
print('-dpng', '-r150', 'fsg_comparison.png');
disp('Saved fsg_comparison.png');
