function plot_saved_results(names)
%PLOT_SAVED_RESULTS  Re-plot the dyno-vs-simulated waves of the stored datasets (no simulation needed).
%
%   plot_saved_results                       % all four datasets, one figure each (all stay open)
%   plot_saved_results('61508013')           % one dataset
%   plot_saved_results({'61508010','61508014'})
%
%   Reads results_rebuilt\all_results.mat, written by run_ev_rebuilt.m.
here = fileparts(mfilename('fullpath'));
S = load(fullfile(here,'results_rebuilt','all_results.mat'),'ALL');
ALL = S.ALL;
if nargin < 1, names = {ALL.dataset}; end
names = cellstr(names);
for n = 1:numel(names)
    k = find(strcmp({ALL.dataset},names{n}),1);
    if isempty(k), warning('dataset %s is not in all_results.mat',names{n}); continue; end
    A = ALL(k);
    f = figure('Name',['Dataset ' A.dataset ' (saved)'],'NumberTitle','off','Position',[60+40*(n-1) 60 900 760]);
    tl = tiledlayout(f,4,1,'TileSpacing','compact');
    nexttile(tl); plot(A.t_sim,A.speed_ref,A.t_sim,A.speed_sim,'LineWidth',1); grid on; ylabel('Speed (m/s)'); legend('Reference','Simulated'); title(['Dataset ' A.dataset '  (rebuilt model)']);
    nexttile(tl); plot(A.t_dyno,A.soc_dyno,A.t_sim,A.soc_sim,'LineWidth',1.2); grid on; ylabel('SOC (%)'); legend('Dyno','Simulated');
    nexttile(tl); plot(A.t_dyno,A.current_dyno,A.t_sim,A.current_sim,'LineWidth',0.8); grid on; ylabel('Current (A)'); legend('Dyno','Simulated');
    nexttile(tl); plot(A.t_dyno,A.voltage_dyno,A.t_sim,A.voltage_sim,'LineWidth',1); grid on; ylabel('Voltage (V)'); xlabel('Time (s)'); legend('Dyno','Simulated');
end
end
