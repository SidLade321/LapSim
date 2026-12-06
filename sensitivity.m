function sensitivity()
% SENSITIVITY  How much lap time is each design change worth?
%
% Each row changes ONE parameter from the baseline car in params.m,
% rebuilds the GGV and re-runs all three events. Small changes keep the
% answer close to the local slope ("seconds per kg" etc.).
%
% The baseline car is a placeholder, so the exact numbers will move with
% real data. What carries over is the RANKING and the MECHANISM: which
% change is worth most, in which event, and why.

base = params();

%  label                         unit      step   function that applies the change
changes = {
    'Mass -10 kg',               'kg',     -10,   @(p) setf(p, 'm', p.m - 10)
    'Downforce C_L A +0.3 m^2',  '0.1 m^2', 3,    @(p) setf(p, 'ClA', p.ClA + 0.3)
    'Drag C_D A +0.12 m^2',      '0.1 m^2', 1.2,  @(p) setf(p, 'CdA', p.CdA + 0.12)
    'CoG height -10 mm',         'mm',     -10,   @(p) setf(p, 'h', p.h - 0.010)
    'Front roll stiffness +5 %pt','%pt',    5,    @(p) rollShare(p, +0.05)
    'Brake balance 65 -> 75 % front', '%pt', 10,  @(p) setf2(p, 'brake', 'balF', 0.75)
    'Tyre grip mu +0.05',        '0.01',    5,    @(p) setf2(p, 'tyre', 'mu0', p.tyre.mu0 + 0.05)
    'Open diff -> ideal split',  '-',       1,    @(p) setf2(p, 'pt', 'diff', 'ideal')
    };

events = {'accel', 'skidpad', 'endurance'};
trks = cellfun(@(e) makeTrack(e), events, 'UniformOutput', false);

runAll = @(p) runEvents(p, trks);
t0 = runAll(base);
fprintf('Baseline: accel %.3f s, skidpad %.3f s, endurance-style lap %.3f s\n\n', t0);

nC = size(changes, 1);
dT = zeros(nC, 3);
for c = 1:nC
    p  = changes{c, 4}(base);
    dT(c,:) = runAll(p) - t0;
end

%% Table: change in time [s]
fprintf('%-32s %10s %10s %12s   %s\n', 'Change', 'Accel', 'Skidpad', 'Endurance', 'Endurance per unit');
for c = 1:nC
    perUnit = '';
    if ~strcmp(changes{c,2}, '-')
        perUnit = sprintf('%+.3f s per %s', dT(c,3) / abs(changes{c,3}) * sign(changes{c,3}), changes{c,2});
    end
    fprintf('%-32s %+9.3f s %+9.3f s %+10.3f s   %s\n', changes{c,1}, dT(c,:), perUnit);
end

% Over a full ~22 km endurance (about 30 laps of this 0.73 km layout)
nLaps = round(22000 / trks{3}.L);
fprintf('\nOver a 22 km endurance (%d laps of this layout):\n', nLaps);
for c = 1:nC
    fprintf('  %-32s %+6.1f s\n', changes{c,1}, nLaps * dT(c,3));
end

%% Plot: endurance lap time change
[~, ord] = sort(dT(:,3));
figure('Visible', 'off', 'Position', [100 100 820 420]);
barh(dT(ord, 3)); grid on
set(gca, 'YTick', 1:nC, 'YTickLabel', changes(ord, 1));
xlabel('Change in endurance-style lap time [s]  (negative = faster)');
title('What each change is worth over one lap');
print('-dpng', '-r150', 'sensitivity.png');
disp('Saved sensitivity.png');
save('sensitivity_results.mat', 'changes', 'dT', 't0');
end

%% ------------------------------------------------------------------------
function t = runEvents(p, trks)
G = buildGGV(p);
t = zeros(1, numel(trks));
for e = 1:numel(trks)
    t(e) = lapSim(p, G, trks{e}).t;
end
end

function p = setf(p, f, val)
p.(f) = val;
if strcmp(f, 'm') || strcmp(f, 'L')       % keep the derived CoG position right
    p.a = p.L * (1 - p.wf);  p.b = p.L * p.wf;
end
end

function p = setf2(p, f1, f2, val)
p.(f1).(f2) = val;
end

function p = rollShare(p, d)
% Move roll stiffness to the front, keeping the total the same.
K = p.Kphi_f + p.Kphi_r;
share = p.Kphi_f / K + d;
p.Kphi_f = share * K;
p.Kphi_r = (1 - share) * K;
end
