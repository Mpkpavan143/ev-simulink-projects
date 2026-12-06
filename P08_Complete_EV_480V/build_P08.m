function build_P08(list)
%BUILD_P08 Complete 480 V electric vehicle project
%  ev_complete_480V      : whole vehicle on a MIDC-type drive cycle, then AC charging
%  ev_traction_inverter  : switching 6-IGBT inverter + 150 kW PMSM, FOC speed control
%  ev_dcdc_psfb          : switching 480 V -> 14 V phase-shifted full bridge
%  ev_obc_pfc_charger    : switching 7.2 kW on-board charger (PFC boost + CC-CV buck)
%
%  Run everything:      build_P08
%  Run selected models: build_P08({'ev_complete_480V'})
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here,'..','common')); addpath(here);
cd(here)
res = fullfile(here,'results'); if ~isfolder(res), mkdir(res); end
logFile = fullfile(res,'build_log.txt');
if nargin < 1
    list = {'ev_complete_480V','ev_dcdc_psfb','ev_obc_pfc_charger','ev_traction_inverter'};
    if isfile(logFile), delete(logFile); end
end
for i = 1:numel(list)
    switch list{i}
        case 'ev_complete_480V',     f = @() p08_vehicle(res);
        case 'ev_dcdc_psfb',         f = @() p08_dcdc(res);
        case 'ev_obc_pfc_charger',   f = @() p08_obc(res);
        case 'ev_traction_inverter', f = @() p08_inverter(res);
        otherwise, error('unknown model %s',list{i});
    end
    ev_run(list{i}, f, logFile);
end
disp('BUILD_P08 DONE')
end
