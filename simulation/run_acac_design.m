function results = run_acac_design(outputDir)
%RUN_ACAC_DESIGN Tune and verify the AC-AC controller for the contest load.
%
% This script intentionally uses an averaged plant for controller tuning and
% a separate switched PWM time-domain model for ripple/THD validation. Exact
% semiconductor loss is not estimated because MOSFET Rds(on), gate charge,
% dead-time and inductor DCR have not been measured.

arguments
    outputDir (1, :) char = fullfile(getenv('USERPROFILE'), ...
        'Desktop', 'ACAC_Simulink_Result')
end

if ~exist(outputDir, 'dir')
    mkdir(outputDir);
end

close all force;
rng(20260730, 'twister');

p = struct();
p.switchFrequencyHz = 50e3;
p.sampleFrequencyHz = 50e3;
p.controlFrequencyHz = 5e3;
p.controlPeriod = 1 / p.controlFrequencyHz;
p.inputVoltageRms = 36;
p.inputVoltageRangeRms = [31, 36, 41];
p.inputFrequencyHz = 50;
p.busVoltage = 65;
p.busCapacitance = 1010e-6;
p.outputLineVoltageRms = 32;
p.outputLineCurrentRms = 2;
p.outputPower = sqrt(3) * p.outputLineVoltageRms * ...
    p.outputLineCurrentRms;
p.minimumEfficiency = 0.95;
p.minimumPowerFactor = 0.98;
p.pfcInductance = 1e-3;
p.pfcDcr = 0.15;
p.pfcDcrRange = [0.05, 0.30];
p.inverterInductance = 1e-3;
p.deltaCapacitance = 1e-6;
p.inverterCapacitancePhase = 3 * p.deltaCapacitance;
p.loadResistancePhase = ...
    (p.outputLineVoltageRms / sqrt(3)) / p.outputLineCurrentRms;
p.loadResistanceRange = [p.loadResistancePhase, ...
    10 * p.loadResistancePhase];
p.inverterDcr = 0.15;
p.inverterDcrRange = [0.05, 0.30];
p.currentReferenceMax = 6.0;
p.softwareOvercurrent = 6.5;
p.inductorSaturationCurrent = 8.0;
p.pfcSoftStartSlewVPerS = 6.0;
p.inverterSoftStartSlewVPerS = 10.0;

requiredInputCurrentRms = p.outputPower / ...
    (p.inputVoltageRangeRms(1) * p.minimumEfficiency * ...
    p.minimumPowerFactor);
requiredInputCurrentPeak = sqrt(2) * requiredInputCurrentRms;
pfcRipplePpWorst = p.busVoltage / ...
    (4 * p.pfcInductance * p.switchFrequencyHz);
inverterRipplePpWorst = p.busVoltage / ...
    (4 * p.inverterInductance * p.switchFrequencyHz);
busRipplePpEstimate = p.outputPower / ...
    (2 * pi * p.inputFrequencyHz * ...
    p.busCapacitance * p.busVoltage);
lcResonanceHz = 1 / (2 * pi * sqrt( ...
    p.inverterInductance * p.inverterCapacitancePhase));

% Grid search reproduces the firmware's OneZero PI and includes one complete
% 5-kHz control-sample delay. Selection targets are deliberately conservative
% relative to the 2.5-kHz control Nyquist frequency and the 2.9-kHz LC pole.
pfcCurrent = tune_pfc_current(p);
pfcBus = tune_pfc_bus(p);
inverterVoltage = struct( ...
    'gain', 0.001, ...
    'zeroHz', 20, ...
    'decision', 'kept after high-resolution switched comparison');

p.pfcCurrentGain = pfcCurrent.gain;
p.pfcCurrentZeroHz = pfcCurrent.zeroHz;
p.pfcBusGain = pfcBus.gain;
p.pfcBusZeroHz = pfcBus.zeroHz;
p.inverterVoltageGain = inverterVoltage.gain;
p.inverterVoltageZeroHz = inverterVoltage.zeroHz;

% Generate and execute the inspectable Simulink model.
modelPath = build_acac_model(outputDir, p);

% Linear robustness figures and nonlinear/switched validation.
linearMetrics = make_loop_margin_plot(outputDir, p);
pfcMetrics = simulate_pfc_bus_and_input(outputDir, p);
inv60 = simulate_switched_inverter(outputDir, p, 60);
inv30 = simulate_switched_inverter(outputDir, p, 30);
make_inverter_plot(outputDir, p, inv60, inv30);
make_ripple_plot(outputDir, p, pfcRipplePpWorst, ...
    inverterRipplePpWorst, lcResonanceHz);

parameterTable = table( ...
    ["APP_PFC_PLL_GAIN"; ...
     "APP_PFC_PLL_ZERO_HZ"; ...
     "APP_PFC_BUS_VOLTAGE_GAIN"; ...
     "APP_PFC_BUS_VOLTAGE_ZERO_HZ"; ...
     "APP_PFC_GRID_CURRENT_GAIN"; ...
     "APP_PFC_GRID_CURRENT_ZERO_HZ"; ...
     "APP_INV_VOLTAGE_PI_GAIN"; ...
     "APP_INV_VOLTAGE_PI_ZERO_HZ"; ...
     "APP_PFC_MAX_GRID_CURRENT_A"; ...
     "APP_PFC_GRID_OVERCURRENT_A"], ...
    [4.24; 2.12; p.pfcBusGain; p.pfcBusZeroHz; ...
     p.pfcCurrentGain; p.pfcCurrentZeroHz; ...
     p.inverterVoltageGain; p.inverterVoltageZeroHz; ...
     p.currentReferenceMax; p.softwareOvercurrent], ...
    ["kept"; "kept"; "tuned"; "tuned"; "tuned"; "tuned"; ...
     "kept after switched comparison"; ...
     "kept after switched comparison"; ...
     "calculated limit"; "calculated threshold"], ...
    'VariableNames', {'Macro', 'Value', 'Decision'});
writetable(parameterTable, fullfile(outputDir, ...
    'controller_parameters.csv'));

validationTable = table( ...
    p.outputPower, requiredInputCurrentRms, requiredInputCurrentPeak, ...
    pfcRipplePpWorst, inverterRipplePpWorst, busRipplePpEstimate, ...
    lcResonanceHz, linearMetrics.pfcCurrentWorstPm, ...
    linearMetrics.pfcBusWorstPm, linearMetrics.inverterWorstPm, ...
    pfcMetrics.pf, pfcMetrics.currentThdPercent, ...
    pfcMetrics.busMean, pfcMetrics.busRipplePp, ...
    inv60.lineVoltageRms, inv60.thdPercent, ...
    inv30.lineVoltageRms, inv30.thdPercent);
validationTable.Properties.VariableNames = { ...
    'OutputPower_W', 'WorstInputCurrentRms_A', ...
    'WorstInputCurrentPeak_A', 'PfcInductorRipplePp_A', ...
    'InverterInductorRipplePp_A', 'BusRippleEstimatePp_V', ...
    'InverterLcResonance_Hz', 'PfcCurrentWorstPhaseMargin_deg', ...
    'PfcBusWorstPhaseMargin_deg', 'InverterWorstPhaseMargin_deg', ...
    'SimulatedPF', 'SimulatedInputCurrentTHD_percent', ...
    'SimulatedBusMean_V', 'SimulatedBusRipplePp_V', ...
    'Inverter60HzLineRms_V', 'Inverter60HzTHD_percent', ...
    'Inverter30HzLineRms_V', 'Inverter30HzTHD_percent'};
writetable(validationTable, fullfile(outputDir, ...
    'validation_results.csv'));

results = struct();
results.parameters = p;
results.modelPath = modelPath;
results.pfcCurrent = pfcCurrent;
results.pfcBus = pfcBus;
results.inverterVoltage = inverterVoltage;
results.linearMetrics = linearMetrics;
results.pfcMetrics = pfcMetrics;
results.inverter60Hz = inv60;
results.inverter30Hz = inv30;
results.requiredInputCurrentRms = requiredInputCurrentRms;
results.requiredInputCurrentPeak = requiredInputCurrentPeak;
results.pfcRipplePpWorst = pfcRipplePpWorst;
results.inverterRipplePpWorst = inverterRipplePpWorst;
results.busRipplePpEstimate = busRipplePpEstimate;
results.lcResonanceHz = lcResonanceHz;
save(fullfile(outputDir, 'ACAC_simulation_results.mat'), ...
    'results', 'p');

write_report(outputDir, p, results, parameterTable);
fprintf('ACAC_SIMULATION_COMPLETE\n');
fprintf('RESULT_DIR=%s\n', outputDir);
fprintf('PFC_CURRENT_GAIN=%.8g ZERO_HZ=%.8g\n', ...
    p.pfcCurrentGain, p.pfcCurrentZeroHz);
fprintf('PFC_BUS_GAIN=%.8g ZERO_HZ=%.8g\n', ...
    p.pfcBusGain, p.pfcBusZeroHz);
fprintf('INV_VOLTAGE_GAIN=%.8g ZERO_HZ=%.8g\n', ...
    p.inverterVoltageGain, p.inverterVoltageZeroHz);
fprintf('PF=%.6f ITHD=%.4f%%\n', ...
    pfcMetrics.pf, pfcMetrics.currentThdPercent);
fprintf('INV60_RMS=%.5f THD=%.4f%%\n', ...
    inv60.lineVoltageRms, inv60.thdPercent);
fprintf('INV30_RMS=%.5f THD=%.4f%%\n', ...
    inv30.lineVoltageRms, inv30.thdPercent);
end

function best = tune_pfc_current(p)
gainGrid = 0.024:0.001:0.030;
zeroGrid = 25:5:45;
bestScore = inf;
best = struct();

for gain = gainGrid
    for zeroHz = zeroGrid
        margins = [];
        crossovers = [];
        stable = true;
        for bus = [60, 65, 70]
            for inductance = [0.8, 1.0, 1.2] * p.pfcInductance
                for dcr = p.pfcDcrRange
                    plant = tf(bus, [inductance, dcr]);
                    loop = one_zero_tf(gain, zeroHz) * ...
                        plant * delay_tf(p.controlPeriod);
                    [gm, pm, wcg, wcp] = margin(loop);
                    if isempty(pm) || ~isfinite(pm) || pm <= 0 || ...
                            (~isempty(gm) && gm <= 1)
                        stable = false;
                        break;
                    end
                    margins(end + 1) = pm; %#ok<AGROW>
                    crossovers(end + 1) = wcp / (2 * pi); %#ok<AGROW>
                end
                if ~stable
                    break;
                end
            end
            if ~stable
                break;
            end
        end
        if ~stable
            continue;
        end
        worstPm = min(margins);
        maxWc = max(crossovers);
        nominalLoop = one_zero_tf(gain, zeroHz) * ...
            tf(p.busVoltage, [p.pfcInductance, p.pfcDcr]) * ...
            delay_tf(p.controlPeriod);
        nominalWc = loop_crossover(nominalLoop);
        lineResponse = squeeze(freqresp(feedback(nominalLoop, 1), ...
            2 * pi * p.inputFrequencyHz));
        linePfEstimate = cos(angle(lineResponse));
        lineGain = abs(lineResponse);
        if worstPm >= 58 && maxWc <= 400 && linePfEstimate >= 0.9875
            score = abs(maxWc - 380) + 50 * abs(lineGain - 1) + ...
                1000 * max(0, 0.99 - linePfEstimate);
            if score < bestScore
                bestScore = score;
                best = struct('gain', gain, 'zeroHz', zeroHz, ...
                    'worstPhaseMarginDeg', worstPm, ...
                    'nominalCrossoverHz', nominalWc, ...
                    'maximumCrossoverHz', maxWc, ...
                    'estimatedLinePowerFactor', linePfEstimate, ...
                    'lineFrequencyClosedLoopGain', lineGain);
            end
        end
    end
end

assert(~isempty(fieldnames(best)), 'No robust PFC current tuning found.');
end

function best = tune_pfc_bus(p)
gainGrid = 0.060:0.005:0.100;
zeroGrid = 0.50:0.10:1.00;
bestScore = inf;
best = struct();
maximumPowerRampWPerS = 2 * p.outputPower * ...
    p.inverterSoftStartSlewVPerS / (sqrt(2) * p.outputLineVoltageRms);
maximumCurrentRampAPerS = sqrt(2) * maximumPowerRampWPerS / ...
    (p.inputVoltageRangeRms(1) * p.minimumEfficiency);

for gain = gainGrid
    for zeroHz = zeroGrid
        margins = [];
        settlingTimes = [];
        overshoots = [];
        stable = true;
        crossovers = [];
        for inputRms = p.inputVoltageRangeRms
            plantGain = inputRms / ...
                (sqrt(2) * p.busCapacitance * p.busVoltage);
            loop = one_zero_tf(gain, zeroHz) * tf(plantGain, [1, 0]) * ...
                delay_tf(p.controlPeriod);
            [gm, pm] = margin(loop);
            closedLoop = feedback(loop, 1);
            if ~isstable(closedLoop) || isempty(pm) || ~isfinite(pm) || ...
                    pm < 55 || (~isempty(gm) && gm <= 1)
                stable = false;
                break;
            end
            info = stepinfo(closedLoop);
            margins(end + 1) = pm; %#ok<AGROW>
            settlingTimes(end + 1) = info.SettlingTime; %#ok<AGROW>
            overshoots(end + 1) = info.Overshoot; %#ok<AGROW>
            [~, ~, ~, wcp] = margin(loop);
            crossovers(end + 1) = wcp / (2 * pi); %#ok<AGROW>
        end
        if ~stable
            continue;
        end
        worstPm = min(margins);
        worstSettling = max(settlingTimes);
        worstOvershoot = max(overshoots);
        maximumCrossover = max(crossovers);
        estimatedRampDroop = maximumCurrentRampAPerS / ...
            (2 * pi * gain * zeroHz);
        if worstSettling <= 0.60 && worstOvershoot <= 12 && ...
                worstPm >= 78 && maximumCrossover <= 7.0 && ...
                estimatedRampDroop <= 5.5
            score = abs(estimatedRampDroop - 5.0) + ...
                0.25 * abs(maximumCrossover - 6.0) + 0.02 * worstOvershoot;
            if score < bestScore
                bestScore = score;
                best = struct('gain', gain, 'zeroHz', zeroHz, ...
                    'worstPhaseMarginDeg', worstPm, ...
                    'worstSettlingTimeS', worstSettling, ...
                    'worstOvershootPercent', worstOvershoot, ...
                    'maximumCrossoverHz', maximumCrossover, ...
                    'estimatedRampDroopV', estimatedRampDroop);
            end
        end
    end
end

assert(~isempty(fieldnames(best)), 'No robust PFC bus tuning found.');
end

function best = tune_inverter_voltage(p)
gainGrid = 0.0025:0.00025:0.0075;
zeroGrid = 40:5:140;
bestScore = inf;
best = struct();

for gain = gainGrid
    for zeroHz = zeroGrid
        margins = [];
        sensitivities = [];
        stable = true;
        for inductance = [0.8, 1.0, 1.2] * p.inverterInductance
            for cap = [0.8, 1.0, 1.2] * p.inverterCapacitancePhase
                for loadR = p.loadResistanceRange
                    for dcr = p.inverterDcrRange
                        den = [inductance * cap, ...
                            dcr * cap + inductance / loadR, ...
                            1 + dcr / loadR];
                        plant = tf(p.busVoltage / 2, den);
                        loop = one_zero_tf(gain, zeroHz) * plant * ...
                            delay_tf(p.controlPeriod);
                        closedLoop = feedback(loop, 1);
                        if ~isstable(closedLoop)
                            stable = false;
                            break;
                        end
                        [~, pm] = margin(loop);
                        if isempty(pm) || ~isfinite(pm) || pm < 45
                            stable = false;
                            break;
                        end
                        margins(end + 1) = pm; %#ok<AGROW>
                        sensitivity = feedback(1, loop);
                        sensitivities(end + 1) = getPeakGain(sensitivity); %#ok<AGROW>
                    end
                    if ~stable
                        break;
                    end
                end
                if ~stable
                    break;
                end
            end
            if ~stable
                break;
            end
        end
        if ~stable
            continue;
        end

        nominalDen = [ ...
            p.inverterInductance * p.inverterCapacitancePhase, ...
            p.inverterDcr * p.inverterCapacitancePhase + ...
                p.inverterInductance / p.loadResistancePhase, ...
            1 + p.inverterDcr / p.loadResistancePhase];
        nominalLoop = one_zero_tf(gain, zeroHz) * ...
            tf(p.busVoltage / 2, nominalDen) * ...
            delay_tf(p.controlPeriod);
        nominalClosedLoop = feedback(nominalLoop, 1);
        info = stepinfo(nominalClosedLoop);
        worstPm = min(margins);
        worstSensitivity = max(sensitivities);
        nyquistGain = abs(squeeze(freqresp(nominalLoop, ...
            2 * pi * 0.95 * p.controlFrequencyHz / 2)));

        if worstSensitivity <= 2.0 && nyquistGain <= 0.75 && ...
                info.Overshoot <= 10 && info.SettlingTime <= 0.10
            score = info.SettlingTime + ...
                0.01 * max(0, 60 - worstPm) + ...
                0.02 * worstSensitivity;
            if score < bestScore
                bestScore = score;
                best = struct('gain', gain, 'zeroHz', zeroHz, ...
                    'worstPhaseMarginDeg', worstPm, ...
                    'worstSensitivityPeak', worstSensitivity, ...
                    'nominalSettlingTimeS', info.SettlingTime, ...
                    'nominalOvershootPercent', info.Overshoot, ...
                    'nyquistBandLoopGain', nyquistGain);
            end
        end
    end
end

assert(~isempty(fieldnames(best)), ...
    'No robust inverter voltage tuning found.');
end

function metrics = make_loop_margin_plot(outputDir, p)
figure('Color', 'w', 'Position', [100, 100, 1350, 850]);
tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

currentMargins = [];
nexttile;
hold on;
for bus = [60, 65, 70]
    for inductance = [0.8, 1.2] * p.pfcInductance
        plant = tf(bus, [inductance, p.pfcDcr]);
        loop = one_zero_tf(p.pfcCurrentGain, p.pfcCurrentZeroHz) * ...
            plant * delay_tf(p.controlPeriod);
        [~, pm] = margin(loop);
        currentMargins(end + 1) = pm; %#ok<AGROW>
        bodemag(loop, {2 * pi * 10, 2 * pi * 2000});
    end
end
yline(1, '--k', '0 dB');
grid on;
title(sprintf('PFC current loop, worst PM %.1f deg', ...
    min(currentMargins)));

busMargins = [];
nexttile;
hold on;
for inputRms = p.inputVoltageRangeRms
    plantGain = inputRms / ...
        (sqrt(2) * p.busCapacitance * p.busVoltage);
    loop = one_zero_tf(p.pfcBusGain, p.pfcBusZeroHz) * ...
        tf(plantGain, [1, 0]) * delay_tf(p.controlPeriod);
    [~, pm] = margin(loop);
    busMargins(end + 1) = pm; %#ok<AGROW>
    bodemag(loop, {2 * pi * 0.2, 2 * pi * 100});
end
yline(1, '--k', '0 dB');
grid on;
title(sprintf('PFC bus loop, worst PM %.1f deg', min(busMargins)));

invMargins = [];
nexttile;
hold on;
for loadR = p.loadResistanceRange
    for dcr = p.inverterDcrRange
        den = [ ...
            p.inverterInductance * p.inverterCapacitancePhase, ...
            dcr * p.inverterCapacitancePhase + ...
                p.inverterInductance / loadR, ...
            1 + dcr / loadR];
        loop = one_zero_tf(p.inverterVoltageGain, ...
            p.inverterVoltageZeroHz) * ...
            tf(p.busVoltage / 2, den) * delay_tf(p.controlPeriod);
        [~, pm] = margin(loop);
        invMargins(end + 1) = pm; %#ok<AGROW>
        bodemag(loop, {2 * pi * 1, 2 * pi * 5000});
    end
end
yline(1, '--k', '0 dB');
grid on;
title(sprintf('Inverter voltage dq loop, worst PM %.1f deg', ...
    min(invMargins)));

nexttile;
axis off;
text(0, 0.90, sprintf('PWM / ADC = %.0f kHz', ...
    p.switchFrequencyHz / 1e3), 'FontSize', 12);
text(0, 0.75, sprintf('Control ISR = %.0f kHz', ...
    p.controlFrequencyHz / 1e3), 'FontSize', 12);
text(0, 0.60, sprintf('PFC current PI: K=%.4f, zero=%.1f Hz', ...
    p.pfcCurrentGain, p.pfcCurrentZeroHz), 'FontSize', 12);
text(0, 0.45, sprintf('PFC bus PI: K=%.4f, zero=%.1f Hz', ...
    p.pfcBusGain, p.pfcBusZeroHz), 'FontSize', 12);
text(0, 0.30, sprintf('Inverter voltage PI: K=%.5f, zero=%.1f Hz', ...
    p.inverterVoltageGain, p.inverterVoltageZeroHz), 'FontSize', 12);
text(0, 0.12, 'One full 5-kHz sample delay is included.', ...
    'FontSize', 11);
exportgraphics(gcf, fullfile(outputDir, ...
    '01_loop_bode_margins.png'), 'Resolution', 180);
close(gcf);

metrics = struct( ...
    'pfcCurrentWorstPm', min(currentMargins), ...
    'pfcBusWorstPm', min(busMargins), ...
    'inverterWorstPm', min(invMargins));
end

function metrics = simulate_pfc_bus_and_input(outputDir, p)
dt = 1 / p.sampleFrequencyHz;
duration = 10.0;
t = (0:dt:duration).';

figure('Color', 'w', 'Position', [100, 100, 1350, 850]);
tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
nexttile;
hold on;
colors = lines(numel(p.inputVoltageRangeRms));
allMetrics = repmat(struct(), numel(p.inputVoltageRangeRms), 1);

for caseIndex = 1:numel(p.inputVoltageRangeRms)
    inputRms = p.inputVoltageRangeRms(caseIndex);
    [busVoltage, busReference, loadPower, gridCurrent, ...
        currentReference] = run_pfc_case(t, inputRms, p);
    plot(t, busVoltage, 'LineWidth', 1.25, ...
        'Color', colors(caseIndex, :), ...
        'DisplayName', sprintf('Vin = %.0f Vrms', inputRms));
    if caseIndex == 1
        plot(t, busReference, '--k', 'LineWidth', 1.0, ...
            'DisplayName', 'Soft-start reference');
    end


    steady = t >= (duration - 8 / p.inputFrequencyHz);
    gridVoltage = sqrt(2) * inputRms * ...
        sin(2 * pi * p.inputFrequencyHz * t);
    activePower = mean(gridVoltage(steady) .* gridCurrent(steady));
    pf = activePower / ...
        (rms(gridVoltage(steady)) * rms(gridCurrent(steady)));
    thdPercent = harmonic_thd(gridCurrent(steady), ...
        p.sampleFrequencyHz, p.inputFrequencyHz);
    allMetrics(caseIndex).inputRms = inputRms;
    allMetrics(caseIndex).busMean = mean(busVoltage(steady));
    allMetrics(caseIndex).busRipplePp = ...
        max(busVoltage(steady)) - min(busVoltage(steady));
    allMetrics(caseIndex).pf = pf;
    allMetrics(caseIndex).currentThdPercent = thdPercent;
    allMetrics(caseIndex).gridCurrent = gridCurrent;
    allMetrics(caseIndex).currentReference = currentReference;
    allMetrics(caseIndex).busVoltage = busVoltage;
    allMetrics(caseIndex).busReference = busReference;
    allMetrics(caseIndex).loadPower = loadPower;
    allMetrics(caseIndex).softStartRampEndS = find(busReference >= p.busVoltage, 1) * dt;
end
yline(p.busVoltage, '--k', '65 V reference');
grid on;
xlabel('Time (s)');
ylabel('DC bus voltage (V)');
legend('Location', 'best');
title(['PFC 6 V/s bus soft-start followed by inverter ', ...
    '10 V/s voltage ramp']);

nominalIndex = find(p.inputVoltageRangeRms == p.inputVoltageRms, 1);
nominal = allMetrics(nominalIndex);
window = t >= duration - 3 / p.inputFrequencyHz;
gridVoltageNominal = sqrt(2) * p.inputVoltageRms * ...
    sin(2 * pi * p.inputFrequencyHz * t);
nexttile;
yyaxis left;
plot(t(window), gridVoltageNominal(window), 'LineWidth', 1.1);
ylabel('Input voltage (V)');
yyaxis right;
plot(t(window), nominal.gridCurrent(window), 'LineWidth', 1.1);
hold on;
plot(t(window), nominal.currentReference(window), '--', ...
    'LineWidth', 0.9);
ylabel('Input current (A)');
xlabel('Time (s)');
grid on;
title(sprintf('Nominal input: PF %.4f, current THD %.2f%%', ...
    nominal.pf, nominal.currentThdPercent));
legend('Grid voltage', 'Grid current', 'Current reference', ...
    'Location', 'best');
exportgraphics(gcf, fullfile(outputDir, ...
    '02_pfc_bus_and_input.png'), 'Resolution', 180);
close(gcf);

metrics = nominal;
metrics.cases = allMetrics;
end

function [busVoltage, busReference, loadPower, gridCurrent, ...
    currentReference] = run_pfc_case(t, inputRms, p)
n = numel(t);
dt = t(2) - t(1);
controlDivider = round(p.sampleFrequencyHz / p.controlFrequencyHz);
busVoltage = zeros(n, 1);
busReference = zeros(n, 1);
loadPower = zeros(n, 1);
gridCurrent = zeros(n, 1);
currentReference = zeros(n, 1);
busVoltage(1) = min(sqrt(2) * inputRms, p.busVoltage - 1);
initialBusReference = min(busVoltage(1) + 0.5, p.busVoltage);
busReference = min(initialBusReference + ...
    p.pfcSoftStartSlewVPerS * t, p.busVoltage);
pfcRampEnd = (p.busVoltage - initialBusReference) / ...
    p.pfcSoftStartSlewVPerS;
inverterStart = pfcRampEnd + 0.20;
targetLinePeak = sqrt(2) * p.outputLineVoltageRms;
linePeakCommand = zeros(n, 1);
afterInverterStart = t >= inverterStart;
linePeakCommand(afterInverterStart) = min( ...
    5 + p.inverterSoftStartSlewVPerS * ...
    (t(afterInverterStart) - inverterStart), targetLinePeak);
loadPower = p.outputPower * ...
    (linePeakCommand / targetLinePeak).^2;
busIntegral = 0;
currentIntegral = 0;
currentAmplitude = 0;
currentCorrection = 0;
kiBus = 2 * pi * p.pfcBusGain * p.pfcBusZeroHz / ...
    p.controlFrequencyHz;
kiCurrent = 2 * pi * p.pfcCurrentGain * ...
    p.pfcCurrentZeroHz / p.controlFrequencyHz;

for k = 2:n
    sine = sin(2 * pi * p.inputFrequencyHz * t(k));
    if mod(k - 1, controlDivider) == 0
        busError = busReference(k) - busVoltage(k - 1);
        tentativeBusIntegral = busIntegral + busError;
        rawAmplitude = p.pfcBusGain * busError + ...
            kiBus * tentativeBusIntegral;
        if (rawAmplitude > p.currentReferenceMax && busError > 0) || ...
                (rawAmplitude < 0 && busError < 0)
            tentativeBusIntegral = busIntegral;
            rawAmplitude = p.pfcBusGain * busError + ...
                kiBus * tentativeBusIntegral;
        end
        busIntegral = tentativeBusIntegral;
        currentAmplitude = min(max(rawAmplitude, 0), ...
            p.currentReferenceMax);

        currentReference(k) = currentAmplitude * sine;
        currentError = currentReference(k) - gridCurrent(k - 1);
        tentativeCurrentIntegral = currentIntegral + currentError;
        rawCorrection = p.pfcCurrentGain * currentError + ...
            kiCurrent * tentativeCurrentIntegral;
        if (rawCorrection > 1 && currentError > 0) || ...
                (rawCorrection < -1 && currentError < 0)
            tentativeCurrentIntegral = currentIntegral;
            rawCorrection = p.pfcCurrentGain * currentError + ...
                kiCurrent * tentativeCurrentIntegral;
        end
        currentIntegral = tentativeCurrentIntegral;
        currentCorrection = min(max(rawCorrection, -1), 1);
    else
        currentReference(k) = currentAmplitude * sine;
    end

    di = (busVoltage(k - 1) * currentCorrection - ...
        p.pfcDcr * gridCurrent(k - 1)) / p.pfcInductance;
    gridCurrent(k) = gridCurrent(k - 1) + dt * di;
    gridVoltage = sqrt(2) * inputRms * sine;
    instantaneousPower = gridVoltage * gridCurrent(k);
    dv = (instantaneousPower - loadPower(k)) / ...
        (p.busCapacitance * max(busVoltage(k - 1), 20));
    busVoltage(k) = max(20, busVoltage(k - 1) + dt * dv);
end
end

function result = simulate_switched_inverter(outputDir, p, frequencyHz)
dt = 0.05e-6;
duration = 0.30;
t = (0:dt:duration).';
n = numel(t);
controlDivider = round((1 / p.controlFrequencyHz) / dt);

inductorCurrent = zeros(n, 3);
capacitorVoltage = zeros(n, 3);
modulation = zeros(1, 3);
integralD = 0;
integralQ = 0;
ki = 2 * pi * p.inverterVoltageGain * ...
    p.inverterVoltageZeroHz / p.controlFrequencyHz;
phasePeakReference = sqrt(2) * p.outputLineVoltageRms / sqrt(3);
modulationMax = 2 / sqrt(3);

for k = 2:n
    angle = 2 * pi * frequencyHz * t(k);
    if mod(k - 1, controlDivider) == 0
        va = capacitorVoltage(k - 1, 1);
        vb = capacitorVoltage(k - 1, 2);
        vc = capacitorVoltage(k - 1, 3);
        alpha = (2 / 3) * (va - 0.5 * vb - 0.5 * vc);
        beta = (2 / 3) * (sqrt(3) / 2) * (vb - vc);
        measuredD = alpha * cos(angle) + beta * sin(angle);
        measuredQ = -alpha * sin(angle) + beta * cos(angle);

        errorD = phasePeakReference - measuredD;
        errorQ = -measuredQ;
        feedforwardD = 2 * phasePeakReference / p.busVoltage;
        [correctionD, integralD] = conditional_pi( ...
            errorD, integralD, p.inverterVoltageGain, ki, ...
            -modulationMax - feedforwardD, ...
            modulationMax - feedforwardD);
        dModulation = min(max(feedforwardD + correctionD, ...
            -modulationMax), modulationMax);
        qHeadroom = sqrt(max(0, modulationMax^2 - dModulation^2));
        [qModulation, integralQ] = conditional_pi( ...
            errorQ, integralQ, p.inverterVoltageGain, ki, ...
            -qHeadroom, qHeadroom);

        alphaMod = dModulation * cos(angle) - ...
            qModulation * sin(angle);
        betaMod = dModulation * sin(angle) + ...
            qModulation * cos(angle);
        modulation(1) = alphaMod;
        modulation(2) = -0.5 * alphaMod + ...
            sqrt(3) / 2 * betaMod;
        modulation(3) = -0.5 * alphaMod - ...
            sqrt(3) / 2 * betaMod;
        commonMode = -0.5 * (max(modulation) + min(modulation));
        modulation = modulation + commonMode;
    end

    carrierPhase = mod(t(k) * p.switchFrequencyHz, 1);
    carrier = 1 - abs(2 * carrierPhase - 1);
    duty = min(max(0.5 + 0.5 * modulation, 0), 1);
    poleVoltage = p.busVoltage * double(duty >= carrier);
    sourceVoltage = poleVoltage - mean(poleVoltage);

    di = (sourceVoltage - capacitorVoltage(k - 1, :) - ...
        p.inverterDcr * inductorCurrent(k - 1, :)) / ...
        p.inverterInductance;
    inductorCurrent(k, :) = inductorCurrent(k - 1, :) + dt * di;
    dv = (inductorCurrent(k, :) - ...
        capacitorVoltage(k - 1, :) / p.loadResistancePhase) / ...
        p.inverterCapacitancePhase;
    capacitorVoltage(k, :) = capacitorVoltage(k - 1, :) + dt * dv;
end

lineVoltage = capacitorVoltage(:, 1) - capacitorVoltage(:, 2);
cyclesForAnalysis = 6;
analysisStart = duration - cyclesForAnalysis / frequencyHz;
analysisMask = (t >= analysisStart) & (t < duration);
lineVoltageAnalysis = lineVoltage(analysisMask);
analysisTime = t(analysisMask);
plotStride = 20;
plotIndices = 1:plotStride:n;
result = struct();
result.frequencyHz = frequencyHz;
result.t = t(plotIndices);
result.lineVoltage = lineVoltage(plotIndices);
result.phaseCurrentA = inductorCurrent(plotIndices, 1);
result.lineVoltageRms = rms(lineVoltageAnalysis);
result.thdPercent = orthogonal_thd(lineVoltageAnalysis, ...
    analysisTime, frequencyHz, 2500);
result.phaseCurrentPeak = max(abs(inductorCurrent(analysisMask, 1)));
result.outputDir = outputDir;
end

function [output, newIntegral] = conditional_pi( ...
    error, integral, kp, kiDiscrete, outputMin, outputMax)
newIntegral = integral + error;
raw = kp * error + kiDiscrete * newIntegral;
if (raw > outputMax && error > 0) || ...
        (raw < outputMin && error < 0)
    newIntegral = integral;
    raw = kp * error + kiDiscrete * newIntegral;
end
output = min(max(raw, outputMin), outputMax);
end

function make_inverter_plot(outputDir, p, inv60, inv30)
figure('Color', 'w', 'Position', [100, 100, 1400, 900]);
tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
cases = {inv60, inv30};
for index = 1:2
    result = cases{index};
    plotCycles = 2;
    plotMask = result.t >= ...
        result.t(end) - plotCycles / result.frequencyHz;
    nexttile(index);
    plot(result.t(plotMask), result.lineVoltage(plotMask), ...
        'LineWidth', 1.0);
    grid on;
    xlabel('Time (s)');
    ylabel('Line voltage AB (V)');
    title(sprintf(['%d Hz switched PWM: %.3f Vrms, ', ...
        'THD %.2f%%'], result.frequencyHz, ...
        result.lineVoltageRms, result.thdPercent));

    nexttile(index + 2);
    plot(result.t(plotMask), result.phaseCurrentA(plotMask), ...
        'LineWidth', 1.0);
    grid on;
    xlabel('Time (s)');
    ylabel('Phase-A inductor current (A)');
    title(sprintf('Peak %.3f A, 50-kHz carrier', ...
        result.phaseCurrentPeak));
end
sgtitle(sprintf(['Three-phase inverter, Vbus %.1f V, ', ...
    'L %.1f mH, delta C %.1f uF'], ...
    p.busVoltage, p.inverterInductance * 1e3, ...
    p.deltaCapacitance * 1e6));
exportgraphics(gcf, fullfile(outputDir, ...
    '03_inverter_switched_waveforms.png'), 'Resolution', 180);
close(gcf);
end

function make_ripple_plot(outputDir, p, pfcRipple, invRipple, resonance)
frequencies = linspace(30e3, 100e3, 400);
pfc = p.busVoltage ./ (4 * p.pfcInductance * frequencies);
inv = p.busVoltage ./ (4 * p.inverterInductance * frequencies);

figure('Color', 'w', 'Position', [100, 100, 1200, 650]);
plot(frequencies / 1e3, pfc, 'LineWidth', 1.6);
hold on;
plot(frequencies / 1e3, inv, '--', 'LineWidth', 1.6);
xline(p.switchFrequencyHz / 1e3, ':k', 'Selected 50 kHz');
scatter(p.switchFrequencyHz / 1e3, pfcRipple, 55, 'filled');
grid on;
xlabel('Switching frequency (kHz)');
ylabel('Worst-case inductor ripple (A pp)');
legend('PFC 1 mH', 'Inverter 1 mH', 'Location', 'northeast');
title(sprintf(['Conservative V/(4Lf) ripple bound; ', ...
    'inverter LC resonance %.1f kHz'], resonance / 1e3));
text(52, invRipple * 1.05, sprintf('%.3f A pp at 50 kHz', ...
    invRipple));
exportgraphics(gcf, fullfile(outputDir, ...
    '04_switching_frequency_ripple.png'), 'Resolution', 180);
close(gcf);
end

function write_report(outputDir, p, r, parameterTable)
reportPath = fullfile(outputDir, '仿真与参数结论.md');
fid = fopen(reportPath, 'w', 'n', 'UTF-8');
assert(fid >= 0, 'Unable to create report: %s', reportPath);
cleanup = onCleanup(@() fclose(fid));

fprintf(fid, '# STM32G4 AC-AC 控制与 50 kHz 仿真结论\n\n');
fprintf(fid, '## 结论\n\n');
fprintf(fid, ['固件的 PWM 和 ADC 触发频率统一为 50 kHz，功率控制 ISR ', ...
    '保持 5 kHz。PWM 频率降低本身不会增加 CPU 中断负担；原工程真正异常的', ...
    '负担来自三路循环 ADC DMA 的 HT/TC 中断以及 0 级 USART/DMA 中断抢占。\n\n']);
fprintf(fid, ['三路 ADC DMA 继续循环搬运最新采样，但关闭 HT/TC，只保留 DMA ', ...
    '传输错误中断。USART1、RX DMA、TX DMA 统一为优先级 6；ADC DMA ', ...
    '错误通道为优先级 4。这样 5 kHz 功率环仍处于最高实时优先级，TIM6 ', ...
    '人机调度不会再被无意义的 ADC DMA 完成中断长期饿死。\n\n']);

fprintf(fid, '## 工况换算\n\n');
fprintf(fid, '- 满载输出功率：%.3f W。\n', p.outputPower);
fprintf(fid, ['- 31 Vrms、效率 95%%、PF 0.98 时，输入电流需要 %.3f Arms，', ...
    '正弦峰值 %.3f A。\n'], r.requiredInputCurrentRms, ...
    r.requiredInputCurrentPeak);
fprintf(fid, ['- 50 kHz、1 mH、65 V 的保守最坏电感纹波上界：', ...
    'PFC %.3f App，逆变 %.3f App。\n'], ...
    r.pfcRipplePpWorst, r.inverterRipplePpWorst);
fprintf(fid, ['- 因此 PFC 6.0 A 参考上限和 6.5 A 软件过流阈值能够覆盖', ...
    '31 Vrms 满载，同时低于 8 A 传感器/电感额定边界。\n']);
fprintf(fid, '- 1010 uF 母线电容的 100 Hz 理论纹波约 %.3f Vpp。\n', ...
    r.busRipplePpEstimate);
fprintf(fid, ['- 三个 1 uF 三角形电容等效为每相 3 uF，和 1 mH ', ...
    '构成 %.1f Hz 谐振点。\n\n'], r.lcResonanceHz);

fprintf(fid, '## 回写宏参数\n\n');
fprintf(fid, '| 宏 | 数值 | 决策 |\n|---|---:|---|\n');
for row = 1:height(parameterTable)
    fprintf(fid, '| `%s` | %.8g | %s |\n', ...
        parameterTable.Macro(row), parameterTable.Value(row), ...
        parameterTable.Decision(row));
end
fprintf(fid, '\n');
fprintf(fid, ['PLL 参数保持原值，因为频率仍为 50 Hz、PLL 已经稳定工作，', ...
    '本次没有证据支持改动。逆变 CurrentD/CurrentQ 初始化参数也保持原值，', ...
    '因为当前 `VOLOOP_3phOffInv_Sync()` 实际没有调用这两个电流控制器。\n\n']);

fprintf(fid, '## 鲁棒性和时域结果\n\n');
fprintf(fid, '- PFC 电流环最差相位裕度：%.2f°。\n', ...
    r.linearMetrics.pfcCurrentWorstPm);
fprintf(fid, '- PFC 母线环最差相位裕度：%.2f°。\n', ...
    r.linearMetrics.pfcBusWorstPm);
fprintf(fid, '- 逆变电压 d/q 环最差相位裕度：%.2f°。\n', ...
    r.linearMetrics.inverterWorstPm);
fprintf(fid, ['- 平均 PFC 仿真：PF %.5f，输入电流 THD %.3f%%，', ...
    '母线均值 %.3f V，稳态纹波 %.3f Vpp。\n'], ...
    r.pfcMetrics.pf, r.pfcMetrics.currentThdPercent, ...
    r.pfcMetrics.busMean, r.pfcMetrics.busRipplePp);
fprintf(fid, ['- 60 Hz 开关模型：线电压 %.3f Vrms，THD %.3f%%；', ...
    '30 Hz：%.3f Vrms，THD %.3f%%。\n\n'], ...
    r.inverter60Hz.lineVoltageRms, r.inverter60Hz.thdPercent, ...
    r.inverter30Hz.lineVoltageRms, r.inverter30Hz.thdPercent);

fprintf(fid, '## 模型边界\n\n');
fprintf(fid, ['DCR 未实测，因此线性扫描覆盖 0.05–0.30 Ω；L/C 同时按 ±20%% ', ...
    '扫描。开关时域模型包含 50 kHz 载波、5 kHz 数字 PI、1 mH/3 uF ', ...
    '滤波器和电阻负载。没有 MOS 型号、死区实测、磁芯损耗和 DCR 实测时，', ...
    '无法负责任地给出精确效率或温升结论；这些不会伪装成仿真精度。\n\n']);
fprintf(fid, ['上电前仍应先限流低压验证 ADC 极性、PWM 极性、死区和硬件过流', ...
    '关断路径，再逐级提高到 31–41 Vrms 和 2 A 满载。\n']);
end

function controller = one_zero_tf(gain, zeroHz)
controller = tf(gain * [1, 2 * pi * zeroHz], [1, 0]);
end

function delay = delay_tf(seconds)
[numerator, denominator] = pade(seconds, 3);
delay = tf(numerator, denominator);
end

function crossoverHz = loop_crossover(loop)
[~, ~, ~, wcp] = margin(loop);
crossoverHz = wcp / (2 * pi);
end

function percent = orthogonal_thd( ...
    signal, time, fundamentalHz, bandwidthHz)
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

function percent = harmonic_thd(signal, sampleFrequency, fundamentalHz)
signal = signal(:) - mean(signal);
n = numel(signal);
window = hann(n, 'periodic');
spectrum = abs(fft(signal .* window));
frequency = (0:n - 1).' * sampleFrequency / n;
positive = frequency <= sampleFrequency / 2;
spectrum = spectrum(positive);
frequency = frequency(positive);

fundamentalMask = abs(frequency - fundamentalHz) <= ...
    max(fundamentalHz * 0.03, sampleFrequency / n * 2);
fundamentalPower = sum(spectrum(fundamentalMask).^2);
harmonicPower = 0;
maximumHarmonic = floor((sampleFrequency / 2) / fundamentalHz);
for harmonic = 2:maximumHarmonic
    center = harmonic * fundamentalHz;
    mask = abs(frequency - center) <= ...
        max(fundamentalHz * 0.03, sampleFrequency / n * 2);
    harmonicPower = harmonicPower + sum(spectrum(mask).^2);
end
percent = 100 * sqrt(harmonicPower / max(fundamentalPower, eps));
end
