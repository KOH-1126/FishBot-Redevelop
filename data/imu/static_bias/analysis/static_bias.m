%% 三轴陀螺仪静置零偏
% 静置时以真实角速度为 0，因此零偏估计为三段记录剔除离群点后的合并样本均值。
% 校正同一工况的角速度时，从 X/Y/Z 测量值中分别减去 gyroBiasRadS。

dataFolder = fullfile(fileparts(mfilename('fullpath')), '..', 'raw');
fileNames = ["gyro_static_01.csv"; "gyro_static_02.csv"; "gyro_static_03.csv"];
recordingLabels = ["01", "02", "03"];
axisLabels = ["X", "Y", "Z"];
requiredColumns = ["timestamp_s", "gyro_x_rad_s", "gyro_y_rad_s", "gyro_z_rad_s"];
outlierThreshold = 6;  % 相对于各段、各轴中位数的缩放 MAD 倍数
numFiles = numel(fileNames);
timeByFile = cell(numFiles, 1);
gyroByFile = cell(numFiles, 1);
outlierByFile = cell(numFiles, 1);
cleanGyroByFile = cell(numFiles, 1);
sampleCounts = zeros(numFiles, 1);
outlierCounts = zeros(numFiles, 1);
rawFileBiasRadS = zeros(numFiles, 3);
fileBiasRadS = zeros(numFiles, 3);

for fileIndex = 1:numFiles
    filePath = fullfile(dataFolder, fileNames(fileIndex));
    data = readtable(filePath);
    missingColumns = setdiff(requiredColumns, string(data.Properties.VariableNames));
    if ~isempty(missingColumns)
        error('%s 缺少字段 %s', fileNames(fileIndex), strjoin(missingColumns, ', '));
    end

    samples = data{:, requiredColumns};
    validRows = all(isfinite(samples), 2);
    if ~any(validRows)
        error('%s 中没有有效的三轴角速度记录。', fileNames(fileIndex));
    end
    if ~all(validRows)
        warning('%s 跳过了 %d 条含缺失值或非有限值的记录。', ...
            fileNames(fileIndex), nnz(~validRows));
    end

    timeByFile{fileIndex} = samples(validRows, 1);
    gyro = samples(validRows, 2:4);
    gyroByFile{fileIndex} = gyro;

    % 任一轴超阈值即标记整行，三轴的均值使用同一组时刻。
    outlierRows = any(isoutlier(gyro, 'median', 1, 'ThresholdFactor', outlierThreshold), 2);
    if all(outlierRows)
        error('%s 没有通过离群点筛查的记录。', fileNames(fileIndex));
    end
    outlierByFile{fileIndex} = outlierRows;
    cleanGyroByFile{fileIndex} = gyro(~outlierRows, :);
    sampleCounts(fileIndex) = nnz(~outlierRows);
    outlierCounts(fileIndex) = nnz(outlierRows);
    rawFileBiasRadS(fileIndex, :) = mean(gyro, 1);
    fileBiasRadS(fileIndex, :) = mean(cleanGyroByFile{fileIndex}, 1);
end

rawGyroBiasRadS = mean(vertcat(gyroByFile{:}), 1);
gyroBiasRadS = mean(vertcat(cleanGyroByFile{:}), 1);
gyroBiasDegS = rad2deg(gyroBiasRadS);
biasChangeMicroRadS = (gyroBiasRadS - rawGyroBiasRadS) * 1e6;

biasByFile = table(fileNames, sampleCounts, outlierCounts, fileBiasRadS(:, 1), ...
    fileBiasRadS(:, 2), fileBiasRadS(:, 3), ...
    'VariableNames', {'File', 'Samples', 'Outliers', 'X_rad_s', 'Y_rad_s', 'Z_rad_s'});
biasSummary = table(axisLabels.', gyroBiasRadS.', ...
    gyroBiasDegS.', 'VariableNames', ...
    {'Axis', 'Bias_rad_s', 'Bias_deg_s'});
disp('各段剔除离群点后的均值（rad/s）');
disp(biasByFile);
fprintf('保留 %d 条记录，剔除 %d 条离群记录。三轴零偏对比如下。\n', ...
    sum(sampleCounts), sum(outlierCounts));
disp(biasSummary);

%% 可视化原始角速度和各段均值的差异
colors = [0.17 0.42 0.72; 0.05 0.53 0.45; 0.72 0.38 0.13];
ink = [0.09 0.15 0.22];
outlierColor = [0.77 0.12 0.19];
beforeColor = [0.43 0.47 0.53];
fontName = 'Microsoft YaHei';
timeOrigin = min(cellfun(@min, timeByFile));
elapsedByFile = cellfun(@(time) time - timeOrigin, timeByFile, 'UniformOutput', false);
meanOffsetsMicroRadS = (fileBiasRadS - gyroBiasRadS) * 1e6;
rawMeanOffsetsMicroRadS = (rawFileBiasRadS - gyroBiasRadS) * 1e6;
% 三个右侧子图共享纵轴范围，便于直接比较哪一轴的段间差异更大。
maxOffset = max(abs([meanOffsetsMicroRadS(:); rawMeanOffsetsMicroRadS(:)]));
offsetStep = max(1, 25 * ceil(maxOffset / 50));
offsetTicks = (-2:2) * offsetStep;

biasFigure = figure('Name', '陀螺仪静置零偏', 'NumberTitle', 'off', ...
    'Color', 'w', 'Position', [80 80 1160 740]);
layout = tiledlayout(biasFigure, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(layout, '三轴陀螺仪静置零偏', 'FontName', fontName, ...
    'FontSize', 19, 'FontWeight', 'bold', 'Color', ink);
subtitle(layout, sprintf('保留 %d 条 · 剔除 %d 条（左图红圈） · 右图空心为剔除前，实心为剔除后', ...
    sum(sampleCounts), sum(outlierCounts)), 'FontName', fontName, 'FontSize', 11);
traceAxes = gobjects(1, 3);

for axisIndex = 1:3
    traceAxes(axisIndex) = nexttile(layout);
    hold(traceAxes(axisIndex), 'on');
    deviationAxes = nexttile(layout);
    hold(deviationAxes, 'on');
    yline(deviationAxes, 0, '--', 'Color', ink, 'LineWidth', 1.1);

    for fileIndex = 1:numFiles
        traceColor = 0.62 * colors(fileIndex, :) + 0.38;
        elapsed = elapsedByFile{fileIndex};
        outlierRows = outlierByFile{fileIndex};
        angularRate = gyroByFile{fileIndex}(:, axisIndex) * 1e3;
        traceRate = angularRate;
        traceRate(outlierRows) = NaN;  % 避免折线跨过被剔除的时刻
        plot(traceAxes(axisIndex), elapsed, traceRate, ...
            'Color', traceColor, 'LineWidth', 0.6);
        scatter(traceAxes(axisIndex), elapsed(outlierRows), angularRate(outlierRows), ...
            25, outlierColor, 'LineWidth', 0.9);

        scatter(deviationAxes, fileIndex - 0.09, rawMeanOffsetsMicroRadS(fileIndex, axisIndex), ...
            52, beforeColor, 'LineWidth', 1.1);
        scatter(deviationAxes, fileIndex + 0.09, meanOffsetsMicroRadS(fileIndex, axisIndex), ...
            52, colors(fileIndex, :), 'filled');
    end

    yline(traceAxes(axisIndex), gyroBiasRadS(axisIndex) * 1e3, '--', ...
        'Color', ink, 'LineWidth', 1.4);
    title(traceAxes(axisIndex), sprintf('%s 轴重算零偏  %+.8f rad/s', ...
        axisLabels(axisIndex), gyroBiasRadS(axisIndex)), 'FontWeight', 'bold');
    ylabel(traceAxes(axisIndex), '角速度 (mrad/s)');
    title(deviationAxes, sprintf('%s 轴各段均值相对重算零偏', axisLabels(axisIndex)), ...
        'FontWeight', 'bold');
    ylabel(deviationAxes, '均值差 (µrad/s)');

    set([traceAxes(axisIndex), deviationAxes], 'FontName', fontName, ...
        'FontSize', 10, 'Box', 'off', 'TickDir', 'out', ...
        'YGrid', 'on', 'GridAlpha', 0.16, 'XColor', ink, 'YColor', ink);
    deviationAxes.XTick = 1:numFiles;
    deviationAxes.XTickLabel = recordingLabels;
    xlim(deviationAxes, [0.5 numFiles + 0.5]);
    ylim(deviationAxes, offsetTicks([1, end]));
    yticks(deviationAxes, offsetTicks);

    if axisIndex == 3
        xlabel(traceAxes(axisIndex), '距首次记录的时间 (s)');
        xlabel(deviationAxes, '记录编号');
    end
end

linkaxes(traceAxes, 'x');
xlim(traceAxes(1), [0, max(cellfun(@max, elapsedByFile))]);
