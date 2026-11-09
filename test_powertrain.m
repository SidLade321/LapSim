% TEST_POWERTRAIN  What limits straight-line acceleration at each speed?
%   Compares three forces against speed:
%     - what the motor can deliver (torque limit, then 80 kW power limit)
%     - what the rear tyres can transmit (traction limit, from carState)
%     - what drag and rolling resistance take away
%   The lowest of the first two is the usable drive force; where it meets
%   the resistance line (or the motor hits max rpm) is the top speed.
p = params();
g = p.g;

v = linspace(0.5, 45, 300);
[Fmotor, lim] = driveForce(p, v);

Ftrac = zeros(size(v));       % most drive force the rear tyres can transmit
Fres  = zeros(size(v));       % drag + rolling resistance
for k = 1:numel(v)
    s0 = carState(p, v(k), 0, 0);
    Fres(k) = 0.5*p.rho*p.CdA*v(k)^2 + p.Crr*sum(s0.Fz);
    % traction limit: same as max accel, but ignoring the motor
    q = p; q.pt.Tmax = 1e6; q.pt.Pmax = 1e9; q.pt.nmax = 1e6;
    axT = axLimits(q, v(k), 0);
    Ftrac(k) = p.m*axT + Fres(k);
end
Fuse = min(Fmotor, Ftrac);

%% Key numbers
vTorqueEnd = v(find(strcmp(lim, 'power'), 1));
vmaxMotor  = p.pt.nmax*2*pi/60/p.pt.ratio*p.pt.rw;
vTraction  = v(find(Fmotor < Ftrac, 1));
% Drag-limited top speed: where 80 kW at the wheels equals the resistance,
% ignoring the motor rpm limit (tells us which limit really sets top speed)
qd = p; qd.pt.nmax = 1e6;
vDrag = bisect(@(vv) driveForce(qd, vv) > ...
    0.5*p.rho*p.CdA*vv^2 + p.Crr*sum(carState(p, vv, 0, 0).Fz), 1, 80);
fprintf('Peak wheel torque force     : %.0f N\n', Fmotor(1));
fprintf('Traction-limited up to      : %.1f m/s (%.0f km/h)\n', vTraction, vTraction*3.6);
fprintf('Power limit starts at       : %.1f m/s (%.0f km/h)\n', vTorqueEnd, vTorqueEnd*3.6);
fprintf('Top speed, motor rpm limit  : %.1f m/s (%.0f km/h)\n', vmaxMotor, vmaxMotor*3.6);
fprintf('Top speed, drag limit       : %.1f m/s (%.0f km/h)\n', vDrag, vDrag*3.6);
if vmaxMotor < vDrag
    disp('-> Top speed is set by motor rpm (gearing), not by drag.');
else
    disp('-> Top speed is set by drag, not by motor rpm.');
end
fprintf('Max accel from rest         : %.2f g\n', axLimits(p, 0.5, 0)/g);

%% Plot
figure('Visible', 'off', 'Position', [100 100 900 500]);
plot(v*3.6, Fmotor, 'b-', 'LineWidth', 1.5); hold on
plot(v*3.6, Ftrac,  'r-', 'LineWidth', 1.5);
plot(v*3.6, Fuse,   'k--', 'LineWidth', 2);
plot(v*3.6, Fres,   'Color', [0.5 0.5 0.5], 'LineWidth', 1.5);
grid on
xlim([0 v(end)*3.6]);
xlabel('Speed [km/h]'); ylabel('Force at the rear tyres [N]');
title('Straight-line drive force: motor vs traction vs resistance');
legend('Motor (torque, then 80 kW)', 'Rear tyre traction limit', ...
       'Usable drive force', 'Drag + rolling resistance', 'Location', 'northeast');
print('-dpng', '-r150', 'powertrain.png');
disp('Saved powertrain.png');
