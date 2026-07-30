function comparison = evaluate_inverter_candidates(outputDir)
%EVALUATE_INVERTER_CANDIDATES Compare PI choices in the switched model.
%
% The existing firmware setting is included deliberately. The comparison
% prevents a linear-model bandwidth optimization from accepting a controller
% that reacts to the lightly damped LC switching ripple and worsens THD.

arguments
    outputDir (1, :) char = fullfile(getenv('USERPROFILE'), ...
        'Desktop', 'ACAC_Simulink_Result')
end

candidates = [ ...
    0.0010, 20; ...
    0.0045, 140];

lineRms = zeros(size(candidates, 1), 1);
thdPercent = zeros(size(candidates, 1), 1);
peakCurrent = zeros(size(candidates, 1), 1);
saturationPercent = zeros(size(candidates, 1), 1);

for index = 1:size(candidates, 1)
    result = run_candidate(candidates(index, 1), ...
        candidates(index, 2));
    lineRms(index) = result.lineRms;
    thdPercent(index) = result.thdPercent;
    peakCurrent(index) = result.peakCurrent;
    saturationPercent(index) = result.saturationPercent;
    fprintf(['INV_CANDIDATE gain=%.5f zero=%.1f rms=%.5f ', ...
        'thd=%.5f%% peakI=%.5f sat=%.4f%%\n'], ...
        candidates(index, 1), candidates(index, 2), ...
        lineRms(index), thdPercent(index), peakCurrent(index), ...
        saturationPercent(index));
end

comparison = table(candidates(:, 1), candidates(:, 2), lineRms, ...
    thdPercent, peakCurrent, saturationPercent, ...
    'VariableNames', {'Gain', 'Zero_Hz', 'LineVoltageRms_V', ...
    'THD_percent', 'PeakPhaseCurrent_A', 'Saturation_percent'});
writetable(comparison, fullfile(outputDir, ...
    'inverter_pi_candidate_comparison.csv'));

figure('Color', 'w', 'Position', [100, 100, 1200, 700]);
tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
nexttile;
plot(1:height(comparison), comparison.THD_percent, '-o', ...
    'LineWidth', 1.4);
yline(2, '--r', '2% requirement');
grid on;
xlabel('Candidate index');
ylabel('Line-voltage THD (%)');
title('50-kHz switched-model PI comparison at 60 Hz / full load');
nexttile;
yyaxis left;
plot(1:height(comparison), comparison.LineVoltageRms_V, '-o', ...
    'LineWidth', 1.4);
yline(32, '--k', '32 Vrms target');
ylabel('Line voltage (Vrms)');
yyaxis right;
plot(1:height(comparison), comparison.Saturation_percent, '-s', ...
    'LineWidth', 1.2);
ylabel('Controller saturation (%)');
xlabel('Candidate index');
grid on;
labels = compose('K=%.4f, z=%.0f', ...
    comparison.Gain, comparison.Zero_Hz);
xticks(1:height(comparison));
xticklabels(labels);
xtickangle(25);
exportgraphics(gcf, fullfile(outputDir, ...
    '05_inverter_pi_comparison.png'), 'Resolution', 180);
close(gcf);
end

function result = run_candidate(gain, zeroHz)
switchFrequency = 50e3;
controlFrequency = 5e3;
busVoltage = 65;
inductance = 1e-3;
capacitance = 3e-6;
dcr = 0.15;
loadResistance = (32 / sqrt(3)) / 2;
frequency = 60;
phasePeakReference = sqrt(2) * 32 / sqrt(3);
modulationMax = 2 / sqrt(3);
dt = 0.05e-6;
duration = 0.30;
t = (0:dt:duration).';
n = numel(t);
controlDivider = round((1 / controlFrequency) / dt);

inductorCurrent = zeros(n, 3);
capacitorVoltage = zeros(n, 3);
modulation = zeros(1, 3);
integralD = 0;
integralQ = 0;
ki = 2 * pi * gain * zeroHz / controlFrequency;
saturationCount = 0;
controlCount = 0;

for k = 2:n
    angle = 2 * pi * frequency * t(k);
    if mod(k - 1, controlDivider) == 0
        controlCount = controlCount + 1;
        va = capacitorVoltage(k - 1, 1);
        vb = capacitorVoltage(k - 1, 2);
        vc = capacitorVoltage(k - 1, 3);
        alpha = (2 / 3) * (va - 0.5 * vb - 0.5 * vc);
        beta = (2 / 3) * (sqrt(3) / 2) * (vb - vc);
        measuredD = alpha * cos(angle) + beta * sin(angle);
        measuredQ = -alpha * sin(angle) + beta * cos(angle);

        errorD = phasePeakReference - measuredD;
        errorQ = -measuredQ;
        feedforwardD = 2 * phasePeakReference / busVoltage;
        [correctionD, integralD, saturatedD] = conditional_pi( ...
            errorD, integralD, gain, ki, ...
            -modulationMax - feedforwardD, ...
            modulationMax - feedforwardD);
        dModulation = min(max(feedforwardD + correctionD, ...
            -modulationMax), modulationMax);
        qHeadroom = sqrt(max(0, modulationMax^2 - dModulation^2));
        [qModulation, integralQ, saturatedQ] = conditional_pi( ...
            errorQ, integralQ, gain, ki, -qHeadroom, qHeadroom);
        saturationCount = saturationCount + saturatedD + saturatedQ;

        alphaMod = dModulation * cos(angle) - ...
            qModulation * sin(angle);
        betaMod = dModulation * sin(angle) + ...
            qModulation * cos(angle);
        modulation(1) = alphaMod;
        modulation(2) = -0.5 * alphaMod + sqrt(3) / 2 * betaMod;
        modulation(3) = -0.5 * alphaMod - sqrt(3) / 2 * betaMod;
        commonMode = -0.5 * (max(modulation) + min(modulation));
        modulation = modulation + commonMode;
    end

    carrierPhase = mod(t(k) * switchFrequency, 1);
    carrier = 1 - abs(2 * carrierPhase - 1);
    duty = min(max(0.5 + 0.5 * modulation, 0), 1);
    poleVoltage = busVoltage * double(duty >= carrier);
    sourceVoltage = poleVoltage - mean(poleVoltage);
    di = (sourceVoltage - capacitorVoltage(k - 1, :) - ...
        dcr * inductorCurrent(k - 1, :)) / inductance;
    inductorCurrent(k, :) = inductorCurrent(k - 1, :) + dt * di;
    dv = (inductorCurrent(k, :) - ...
        capacitorVoltage(k - 1, :) / loadResistance) / capacitance;
    capacitorVoltage(k, :) = capacitorVoltage(k - 1, :) + dt * dv;
end

lineVoltage = capacitorVoltage(:, 1) - capacitorVoltage(:, 2);
analysisStart = duration - 6 / frequency;
mask = t >= analysisStart & t < duration;
result = struct();
result.lineRms = rms(lineVoltage(mask));
result.thdPercent = orthogonal_thd(lineVoltage(mask), ...
    t(mask), frequency, 2500);
result.peakCurrent = max(abs(inductorCurrent(mask, 1)));
result.saturationPercent = 100 * saturationCount / ...
    max(2 * controlCount, 1);
end

function [output, newIntegral, saturated] = conditional_pi( ...
    error, integral, kp, kiDiscrete, outputMin, outputMax)
newIntegral = integral + error;
raw = kp * error + kiDiscrete * newIntegral;
saturated = (raw > outputMax) || (raw < outputMin);
if (raw > outputMax && error > 0) || ...
        (raw < outputMin && error < 0)
    newIntegral = integral;
    raw = kp * error + kiDiscrete * newIntegral;
end
output = min(max(raw, outputMin), outputMax);
end

function percent = orthogonal_thd(signal, time, fundamentalHz, bandwidthHz)
signal = signal(:) - mean(signal);
time = time(:) - time(1);
maximumHarmonic = floor(bandwidthHz / fundamentalHz);
harmonicRms = zeros(maximumHarmonic, 1);
for harmonic = 1:maximumHarmonic
    angle = 2 * pi * harmonic * fundamentalHz * time;
    cosineAmplitude = 2 * mean(signal .* cos(angle));
    sineAmplitude = 2 * mean(signal .* sin(angle));
    harmonicRms(harmonic) = ...
        hypot(cosineAmplitude, sineAmplitude) / sqrt(2);
end
percent = 100 * norm(harmonicRms(2:end)) / harmonicRms(1);
end
