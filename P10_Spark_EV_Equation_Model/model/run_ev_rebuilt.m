%% run_ev_rebuilt.m - runs the rebuilt EV model (EV_rebuilt.slx) on the four dyno datasets
%  Run from the command window (base workspace):   run_ev_rebuilt
%  EV_rebuilt.slx contains four vehicle lanes (one per dataset) that run side by side in ONE simulation, so
%  the four scope windows (one per dataset) keep their waves after the run (a scope is cleared at every new run).
%  Output: RMSE table (SOC, current, voltage), plots in results_rebuilt/, rmse_table.csv, sim_<dataset>.mat, all_results.mat
%  RAW    = all samples with t >= 0 (same definition as your original script)
%  MASKED = only samples where the dyno HV battery was connected (V >= 50 V)
here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
cd(here); addpath(here);
bdclose('all');
if ~isfile(fullfile(here,'EV_rebuilt.slx')), build_ev_model(); end
ev_params;                                   % parameters -> base workspace

% ---- option: keep one comparison figure per dataset open after the run (in addition to the four scopes)
show_figures = true;

names  = {'61508010','61508013','61508014','61508015'};
outdir = fullfile(here,'results_rebuilt'); if ~isfolder(outdir), mkdir(outdir); end
R   = zeros(4,7);
ALL = struct([]);
close(findall(0,'Type','figure','-regexp','Name','^Dataset '));      % figures of a previous run

% speed_profile_k, hv_profile_k, dyno_soc/current/voltage_k, soc_init_k, road_F0_k, T_end_k (k = 1..4) and stop_time
D = ev_load_dataset;
load_system('EV_rebuilt');

fprintf('\nRunning the four datasets side by side (stop time %d s) ...\n',stop_time);
out = sim('EV_rebuilt');                     % ONE run: four scope windows open and show dyno vs simulated waves

for k = 1:4
    fprintf('\n=== DATASET %s  (%d/4) ===\n',names{k},k);
    ks = num2str(k);
    t = D(k).t;  I = D(k).I;  V = D(k).V;  S = D(k).S;

    [tt,soc_s] = getts(out,['sim_soc_' ks]);
    [~, cur_s] = getts(out,['sim_current_' ks]);
    [~, vol_s] = getts(out,['sim_voltage_' ks]);
    [~, spd_s] = getts(out,['sim_speed_' ks]);
    [~, ref_s] = getts(out,['ref_speed_' ks]);
    in = tt <= D(k).T_end;                    % the lane keeps running (holding its last inputs) after its test has ended
    tt = tt(in); soc_s = soc_s(in); cur_s = cur_s(in); vol_s = vol_s(in); spd_s = spd_s(in); ref_s = ref_s(in);

    soc_i = interp1(tt,soc_s,t,'linear',NaN);
    cur_i = interp1(tt,cur_s,t,'linear',NaN);
    vol_i = interp1(tt,vol_s,t,'linear',NaN);
    ok    = (t>=0) & ~isnan(soc_i);
    hvon  = ok & (V>=50);
    rm    = @(a,b,m) sqrt(mean((a(m)-b(m)).^2));
    R(k,:) = [rm(S,soc_i,ok) rm(I,cur_i,ok) rm(V,vol_i,ok) rm(S,soc_i,hvon) rm(I,cur_i,hvon) rm(V,vol_i,hvon) sqrt(mean((ref_s-spd_s).^2))];
    fprintf('RAW    RMSE  SOC %.4f %%   I %.4f A   V %.4f V\n',R(k,1:3));
    fprintf('MASKED RMSE  SOC %.4f %%   I %.4f A   V %.4f V\n',R(k,4:6));
    fprintf('Speed tracking RMSE %.4f m/s\n',R(k,7));

    % ---- keep this dataset's signals in a MAT file
    res = struct('dataset',names{k},'t_dyno',t,'soc_dyno',S,'current_dyno',I,'voltage_dyno',V, ...
                 't_sim',tt,'soc_sim',soc_s,'current_sim',cur_s,'voltage_sim',vol_s, ...
                 'speed_ref',ref_s,'speed_sim',spd_s,'rmse',R(k,:));
    save(fullfile(outdir,['sim_' names{k} '.mat']),'-struct','res');
    if isempty(ALL), ALL = res; else, ALL(k) = res; end %#ok<SAGROW>

    f = figure('Visible',ifelse(show_figures,'on','off'),'Name',['Dataset ' names{k}],'NumberTitle','off', ...
               'Position',[60+40*(k-1) 60 900 760]);
    tl = tiledlayout(f,4,1,'TileSpacing','compact');
    nexttile(tl); plot(tt,ref_s,tt,spd_s,'LineWidth',1); grid on; ylabel('Speed (m/s)'); legend('Reference','Simulated'); title(['Dataset ' names{k} '  (rebuilt model)']);
    nexttile(tl); plot(t,S,t,soc_i,'LineWidth',1.2); grid on; ylabel('SOC (%)'); legend('Dyno','Simulated');
    nexttile(tl); plot(t,I,t,cur_i,'LineWidth',0.8); grid on; ylabel('Current (A)'); legend('Dyno','Simulated');
    nexttile(tl); plot(t,V,t,vol_i,'LineWidth',1); grid on; ylabel('Voltage (V)'); xlabel('Time (s)'); legend('Dyno','Simulated');
    exportgraphics(f,fullfile(outdir,['ds_' names{k} '.png']),'Resolution',110);
    if ~show_figures, close(f); end
end
save(fullfile(outdir,'all_results.mat'),'ALL','R','names');

old = [6.2204 130.3663 43.5032; 1.7050 25.6125 135.2000; 1.0551 51.0100 11.0967; 1.3861 21.4581 147.9686];  % original model, from your report
fprintf('\n%-10s | %-26s | %-26s | %-26s\n','Dataset','ORIGINAL MODEL SOC I V','REBUILT RAW SOC I V','REBUILT MASKED SOC I V');
for k = 1:4
    fprintf('%-10s | %7.3f %8.2f %8.2f | %7.3f %8.2f %8.2f | %7.3f %8.2f %8.2f\n',names{k},old(k,:),R(k,1:3),R(k,4:6));
end
fprintf('%-10s | %7.3f %8.2f %8.2f | %7.3f %8.2f %8.2f | %7.3f %8.2f %8.2f\n','AVERAGE',mean(old,1),mean(R(:,1:3),1),mean(R(:,4:6),1));
RT = array2table(R,'VariableNames',{'SOC_raw','I_raw','V_raw','SOC_masked','I_masked','V_masked','speed_RMSE'});
RT.Dataset = names'; RT = movevars(RT,'Dataset','Before',1);
writetable(RT,fullfile(outdir,'rmse_table.csv'));
disp('RUN_EV_REBUILT_DONE');

%% ---- helpers
function v = ifelse(c,a,b)
    if c, v = a; else, v = b; end
end

function [t,y] = getts(out,name)
    s = out.get(name);
    t = double(s.Time(:)); y = double(squeeze(s.Data)); y = y(:);
end
