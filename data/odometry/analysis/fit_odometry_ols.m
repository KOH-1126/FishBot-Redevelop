%% Differential-drive odometry calibration by ordinary least squares
% Model: S = (kL * dNL + kR * dNR) / 2
%        dTheta = (kR * dNR - kL * dNL) / b
% Use radians, including complete turns, for the heading change.
csvPath = fullfile(fileparts(mfilename('fullpath')), '..', 'raw', 'odometry_calibration_trials.csv');
data = readtable(csvPath);

dNL = data.left_ticks;
dNR = data.right_ticks;
S = data.distance_m;
dTheta = data.angle_rad;

hasTicks = isfinite(dNL) & isfinite(dNR);
% A distance of exactly -1 is missing. Other negative distances are valid.
hasDistance = hasTicks & isfinite(S) & S ~= -1;
hasAngle = hasTicks & isfinite(dTheta);

if ~any(hasDistance) || ~any(hasAngle)
    error('OLS:MissingMeasurements', ...
        'Calibration requires at least one valid distance and one valid heading measurement.');
end

%% Stack the available equations and solve for [kL; kR; b]
% Rearrange the angle equation so its residual is in metres too:
% -kL * dNL + kR * dNR - b * dTheta = 0.
A = [ dNL(hasDistance) / 2, dNR(hasDistance) / 2, zeros(nnz(hasDistance), 1);
     -dNL(hasAngle),        dNR(hasAngle),       -dTheta(hasAngle)];
y = [S(hasDistance); zeros(nnz(hasAngle), 1)];

if rank(A) < 3
    error('OLS:RankDeficient', ...
        'The available distance and angle equations cannot identify all three parameters.');
end

parameters = A \ y;
kL = parameters(1);
kR = parameters(2);
b = parameters(3);

if b == 0
    error('OLS:ZeroWheelSeparation', 'The fitted wheel separation is zero.');
end
if any(parameters <= 0)
    warning('OLS:NonpositiveParameter', ...
        'The fitted parameters should be positive. Check the signs and units of the input data.');
end

%% Predictions and input-sample residuals
distanceMeasured = S(hasDistance);
distancePredicted = (kL * dNL(hasDistance) + kR * dNR(hasDistance)) / 2;
distanceError = distancePredicted - distanceMeasured;
distanceRMSE = sqrt(mean(distanceError.^2));

angleMeasuredDeg = rad2deg(dTheta(hasAngle));
anglePredictedDeg = rad2deg((kR * dNR(hasAngle) - kL * dNL(hasAngle)) / b);
angleErrorDeg = anglePredictedDeg - angleMeasuredDeg;
angleRMSEDeg = sqrt(mean(angleErrorDeg.^2));

fprintf('Distance equations: %d | Angle equations: %d\n', nnz(hasDistance), nnz(hasAngle));
fprintf('kL = %.10g m/tick\nkR = %.10g m/tick\nb  = %.8f m\n', kL, kR, b);
fprintf('Fit RMSE: %.4f m (distance), %.3f deg (heading change)\n', ...
    distanceRMSE, angleRMSEDeg);

%% Fit diagnostics
calibrationFigure = figure('Name', 'Odometry calibration', 'NumberTitle', 'off', ...
    'Color', 'w', 'Position', [100 80 1120 740]);
layout = tiledlayout(calibrationFigure, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(layout, 'Differential-drive odometry calibration', 'FontWeight', 'bold', 'FontSize', 16);
subtitle(layout, sprintf('kL = %.7g m/tick    |    kR = %.7g m/tick    |    b = %.5f m', kL, kR, b));

distanceColor = [0.06 0.42 0.62];
angleColor = [0.75 0.30 0.12];

plotFit(nexttile(layout), distanceMeasured, distancePredicted, ...
    'Signed distance (m)', 'Distance fit', distanceColor);
plotResiduals(nexttile(layout), find(hasDistance), distanceError, height(data), ...
    'Distance error (m)', sprintf('Distance residuals | RMSE %.4f m', distanceRMSE), distanceColor);

plotFit(nexttile(layout), angleMeasuredDeg, anglePredictedDeg, ...
    'Heading change (deg)', 'Heading fit', angleColor);
plotResiduals(nexttile(layout), find(hasAngle), angleErrorDeg, height(data), ...
    'Heading error (deg)', sprintf('Heading residuals | RMSE %.3f deg', angleRMSEDeg), angleColor);

function plotFit(ax, measured, predicted, quantity, heading, color)
    bounds = [min([measured; predicted]), max([measured; predicted])];
    padding = 0.06 * max(diff(bounds), eps(max(abs(bounds))));
    limits = bounds + [-padding, padding];
    plot(ax, limits, limits, '--', 'Color', [0.42 0.47 0.53], 'LineWidth', 1);
    hold(ax, 'on');
    scatter(ax, measured, predicted, 35, color, 'filled');
    axis(ax, 'square');
    xlim(ax, limits);
    ylim(ax, limits);
    grid(ax, 'on');
    xlabel(ax, ['Measured ' lower(quantity)]);
    ylabel(ax, ['Predicted ' lower(quantity)]);
    title(ax, heading);
end

function plotResiduals(ax, trial, residual, trialCount, quantity, heading, color)
    stem(ax, trial, residual, 'filled', 'Color', color, 'LineWidth', 1.2, 'MarkerSize', 4);
    yline(ax, 0, 'Color', [0.42 0.47 0.53]);
    xlim(ax, [0.5, trialCount + 0.5]);
    grid(ax, 'on');
    xlabel(ax, 'Trial number (CSV data order)');
    ylabel(ax, quantity);
    title(ax, heading);
end
