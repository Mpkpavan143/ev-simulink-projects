% bms_export_subsystems.m
% Saves a picture of every subsystem of BMS_pack.slx to the folder subsys_png
% (one PNG per subsystem, white background). Used for the presentation slides.
% Run:  bms_export_subsystems
thisdir = fileparts(mfilename('fullpath'));
if isempty(thisdir), thisdir = pwd; end
mdl = 'BMS_pack';
if ~bdIsLoaded(mdl), load_system(fullfile(thisdir, [mdl '.slx'])); end
subs = {'Battery_Pack','Sensors_And_Fault_Injection','State_Estimators','SOH_And_Power_Estimators', ...
        'Fault_Detection_And_Isolation','Selector','Cell_Balancing','Thermal_Management', ...
        'Protection','Supervisor','Current_Control','Scopes'};
outdir = fullfile(thisdir, 'subsys_png');
if ~exist(outdir, 'dir'), mkdir(outdir); end
for k = 1:numel(subs)
    blk  = [mdl '/' subs{k}];
    file = fullfile(outdir, [subs{k} '.png']);
    try
        print(['-s' blk], '-dpng', '-r200', file);
        fprintf('ok    %s\n', subs{k});
    catch e1
        try
            open_system(blk);
            print(['-s' blk], '-dpng', '-r200', file);
            close_system(blk);
            fprintf('ok    %s (opened first)\n', subs{k});
        catch e2
            fprintf('FAIL  %s: %s\n', subs{k}, e2.message);
        end
    end
end
fprintf('Done. Pictures are in %s\n', outdir);
