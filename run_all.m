%% run_all.m - Runs every ABS scenario of TP_ABS_CHERIF.slx and exports results
% Usage (MATLAB / MATLAB Online): put this file next to the modeles/ folder, then
%   >> run_all
% Output: results/ folder (PNG figures + abs_results.csv) and results.zip

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(fullfile(here, 'modeles'));
outDir = fullfile(here, 'results');
if ~exist(outDir, 'dir'), mkdir(outDir); end

%% Parameters (Cte_TP_ABS_CHERIF.m) + fixes
run(fullfile(here, 'modeles', 'Cte_TP_ABS_CHERIF.m'));
Ts = 1e-4;   % FIX: the constants file wrote "Ts = 0,0001;" which MATLAB reads as Ts = 0

mdl = 'TP_ABS_CHERIF';
load_system(fullfile(here, 'modeles', [mdl '.slx']));
set_param(mdl, 'StopTime', '10');   % FIX: StopTime was saved as "10é"
set_param(mdl, 'FastRestart', 'off');

%% Log the signals we need (vehicle speed, wheel speed, slip, distance)
logPorts = {'Voiture', 'v_car'; 'Roue', 'v_wheel'; 'Glissement Relatif', 'slip'; 'Integrator1', 'distance'};
for k = 1:size(logPorts, 1)
    ph = get_param([mdl '/' logPorts{k,1}], 'PortHandles');
    set_param(ph.Outport(1), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', ...
              'DataLoggingName', logPorts{k,2});
end
set_param(mdl, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout', 'ReturnWorkspaceOutputs', 'on');

%% Controller selection via the manual switches ('1' = upper input, '0' = lower input)
ctrl = [mdl '/Subsystem1'];
modes = struct( ...
  'name',  {'No ABS', 'PID (continuous)', 'PID (discrete)', 'Bang-bang', 'Improved bang-bang', 'Incremental (MATLAB Fcn)'}, ...
  'abs',   {'0',      '1',                '1',              '1',         '1',                  '1'}, ...
  'ms',    {'0',      '0',                '0',              '1',         '1',                  '0'}, ...
  'ms1',   {'1',      '1',                '0',              '1',         '1',                  '1'}, ...
  'ms2',   {'1',      '1',                '1',              '1',         '1',                  '0'}, ...
  'ms3',   {'0',      '0',                '0',              '0',         '1',                  '0'});

% Brake demand scenarios: step amplitude (Freinage block) or ramp (Ramp block)
scen = struct('name', {'Step 3000', 'Step 6000', 'Ramp 600/s'}, ...
              'input', {'1', '1', '0'}, 'amp', {3000, 6000, 3000}, 'slope', {0, 0, 600});

rows = {};
res = struct();
for s = 1:numel(scen)
    set_param([mdl '/Manual Switch1'], 'sw', scen(s).input);
    set_param([mdl '/Freinage'], 'After', num2str(scen(s).amp));
    if scen(s).slope > 0, set_param([mdl '/Ramp'], 'slope', num2str(scen(s).slope)); end
    for c = 1:numel(modes)
        md = modes(c);
        % root "Manual Switch": upper = ABS modulation, lower = constant 1 (no ABS)
        set_param([mdl '/Manual Switch'],  'sw', md.abs);
        set_param([ctrl '/Manual Switch'],  'sw', md.ms);
        set_param([ctrl '/Manual Switch1'], 'sw', md.ms1);
        set_param([ctrl '/Manual Switch2'], 'sw', md.ms2);
        set_param([ctrl '/Manual Switch3'], 'sw', md.ms3);
        try
            out = sim(mdl);
            L = out.logsout;
            vc = L.getElement('v_car').Values;  vw = L.getElement('v_wheel').Values;
            sl = L.getElement('slip').Values;   ds = L.getElement('distance').Values;
            t = vc.Time;
            res(s,c).t = t; res(s,c).vc = vc.Data(:); res(s,c).vw = interp1(vw.Time, vw.Data(:), t);
            res(s,c).slip = interp1(sl.Time, sl.Data(:), t); res(s,c).d = interp1(ds.Time, ds.Data(:), t);
            valid = res(s,c).vc > 1;  % ignore the very end of the stop (slip -> 1 by definition)
            rows(end+1, :) = {scen(s).name, md.name, t(end), res(s,c).d(end), ...
                              max(res(s,c).slip(valid)), mean(res(s,c).slip(valid)), 'ok'}; %#ok<AGROW>
        catch err
            rows(end+1, :) = {scen(s).name, md.name, NaN, NaN, NaN, NaN, err.message}; %#ok<AGROW>
            res(s,c).t = [];
        end
        fprintf('%-12s | %-26s | %s\n', scen(s).name, md.name, rows{end, 7});
    end
end

T = cell2table(rows, 'VariableNames', {'scenario', 'controller', 'stop_time_s', 'stop_distance_m', 'max_slip', 'mean_slip', 'status'});
writetable(T, fullfile(outDir, 'abs_results.csv'));
disp(T);

%% Figures (English labels, high resolution)
cols = lines(numel(modes));
for s = 1:numel(scen)
    tag = lower(regexprep(scen(s).name, '[^A-Za-z0-9]+', '_'));
    % 1) slip comparison
    f = figure('Visible', 'off', 'Position', [100 100 1100 500]); hold on; grid on;
    for c = 1:numel(modes)
        if ~isempty(res(s,c).t), plot(res(s,c).t, res(s,c).slip, 'LineWidth', 1.4, 'Color', cols(c,:)); end
    end
    yline(0.2, '--k', 'target slip 0.2');
    xlabel('Time (s)'); ylabel('Slip ratio \lambda'); ylim([0 1.05]);
    title(sprintf('Wheel slip - %s', scen(s).name)); legend({modes.name}, 'Location', 'eastoutside');
    exportgraphics(f, fullfile(outDir, sprintf('slip_%s.png', tag)), 'Resolution', 200); close(f);
    % 2) vehicle vs wheel speed, one subplot per controller
    f = figure('Visible', 'off', 'Position', [100 100 1400 800]);
    tl = tiledlayout(2, 3, 'TileSpacing', 'compact');
    for c = 1:numel(modes)
        nexttile; hold on; grid on;
        if ~isempty(res(s,c).t)
            plot(res(s,c).t, res(s,c).vc * 3.6, 'LineWidth', 1.6);
            plot(res(s,c).t, res(s,c).vw * 3.6, 'LineWidth', 1.2);
        end
        title(modes(c).name); xlabel('Time (s)'); ylabel('Speed (km/h)');
        if c == 1, legend('vehicle', 'wheel', 'Location', 'northeast'); end
    end
    title(tl, sprintf('Vehicle vs wheel speed - %s', scen(s).name));
    exportgraphics(f, fullfile(outDir, sprintf('speeds_%s.png', tag)), 'Resolution', 200); close(f);
    % 3) stopping distance
    f = figure('Visible', 'off', 'Position', [100 100 1000 450]); hold on; grid on;
    for c = 1:numel(modes)
        if ~isempty(res(s,c).t), plot(res(s,c).t, res(s,c).d, 'LineWidth', 1.4, 'Color', cols(c,:)); end
    end
    xlabel('Time (s)'); ylabel('Distance (m)'); title(sprintf('Braking distance - %s', scen(s).name));
    legend({modes.name}, 'Location', 'southeast');
    exportgraphics(f, fullfile(outDir, sprintf('distance_%s.png', tag)), 'Resolution', 200); close(f);
end

save(fullfile(outDir, 'abs_results.mat'), 'res', 'T', 'modes', 'scen');
zip(fullfile(here, 'results.zip'), outDir);
close_system(mdl, 0);
fprintf('\nDone. Download results.zip (%s)\n', fullfile(here, 'results.zip'));
