function build_ev_model()
%% build_ev_model.m  -  generates EV_rebuilt.slx from scratch (equation-based EV model)
%  The model contains FOUR identical vehicle "lanes", one per dyno dataset, that run side by side in ONE simulation.
%  Every lane has its own inputs (speed profile, HV state, dyno data) and its own comparison scope, so after one run
%  the four scope windows show the four datasets together (a scope is cleared at the start of every run, therefore the
%  datasets are not run one after the other but in parallel).
%  Inside a lane:  speed profile -> Driver -> Controller -> Chassis (-> speed, fed back)
%                                             Controller -> Powertrain -> Battery -> I, V, SOC
%  All block parameters are workspace variables defined in ev_params.m / ev_load_dataset.m.
here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
mdl = 'EV_rebuilt';
names = {'61508010','61508013','61508014','61508015'};
D = ev_load_dataset;       % dataset lengths (time axis of the scopes); also fills the workspace
if bdIsLoaded(mdl), close_system(mdl,0); end
new_system(mdl);

for k = 1:numel(names)
    lane = mksub(mdl,['Dataset_' names{k}]);
    build_lane(lane, k, names{k}, D(k).T_end);
end

%% ------------------------------------------------------------ configuration
% StopTime is the workspace variable stop_time (= longest dataset), set by ev_load_dataset
set_param(mdl,'SolverType','Fixed-step','Solver','ode4','FixedStep','0.05', ...
    'StartTime','0','StopTime','stop_time','SaveTime','off','SaveOutput','off', ...
    'ReturnWorkspaceOutputs','on');
% if the workspace is empty (model opened by double click, or after 'clear'), load parameters + the four datasets
set_param(mdl,'PreLoadFcn', ...
    ['p=fileparts(which(''EV_rebuilt.slx'')); if ~isempty(p), addpath(p); end; ' ...
     'ev_params; if ~exist(''speed_profile_1'',''var''), ev_load_dataset; end']);
set_param(mdl,'InitFcn', ...
    'if ~exist(''speed_profile_1'',''var'') || ~exist(''road_C'',''var''), ev_params; ev_load_dataset; end');
try, Simulink.BlockDiagram.arrangeSystem(mdl); catch, end
try
    a = Simulink.Annotation(mdl, sprintf(['EV_rebuilt  -  four vehicle lanes (one per dataset) run side by side in one simulation.\n' ...
        'Press Run: the four scope windows (one per dataset) show dyno vs simulated speed, SOC, current and voltage and stay on screen.\n' ...
        'Inputs / stop time come from  ev_load_dataset  (loaded automatically).   All datasets + RMSE table:  run_ev_rebuilt']));
    a.Position = [30 -110];
catch, end
save_system(mdl, fullfile(here,[mdl '.slx']));
close_system(mdl);
disp('BUILD_EV_MODEL_DONE');
end

%% ------------------------------------------------------------------ one dataset lane
function build_lane(lane, k, dsname, Tend)
% builds the complete vehicle + battery model and the comparison scope of dataset number k inside subsystem 'lane'
ks = num2str(k);   % suffix of the workspace variables of this dataset (speed_profile_1, dyno_soc_1, road_F0_1, ...)
%% ---------------------------------------------------------------- top level
add_block('simulink/Sources/From Workspace',[lane '/speed_profile'],'VariableName',['speed_profile_' ks], ...
    'OutputAfterFinalValue','Holding final value','Interpolate','on');
add_block('simulink/Math Operations/Gain',[lane '/mph_to_mps'],'Gain','0.44704');
add_block('simulink/Sources/From Workspace',[lane '/hv_profile'],'VariableName',['hv_profile_' ks], ...
    'OutputAfterFinalValue','Holding final value','Interpolate','off');
% measured (dyno) battery signals of the selected dataset -> compared with the model in the scopes
add_block('simulink/Sources/From Workspace',[lane '/dyno_soc'],'VariableName',['dyno_soc_' ks], ...
    'OutputAfterFinalValue','Holding final value','Interpolate','on');
add_block('simulink/Sources/From Workspace',[lane '/dyno_current'],'VariableName',['dyno_current_' ks], ...
    'OutputAfterFinalValue','Holding final value','Interpolate','on');
add_block('simulink/Sources/From Workspace',[lane '/dyno_voltage'],'VariableName',['dyno_voltage_' ks], ...
    'OutputAfterFinalValue','Holding final value','Interpolate','on');

drv  = mksub(lane,'Driver');
ctl  = mksub(lane,'Controller');
chs  = mksub(lane,'Chassis');
ptr  = mksub(lane,'Powertrain');
bat  = mksub(lane,'Battery');

%% ------------------------------------------------------------------ Driver
% in: v_ref, v      out: F_cmd [N]  (feed-forward of reference acceleration + road load, plus PI)
fill(drv, {
 'v_ref'  'In'    {'Port','1'}
 'v'      'In'    {'Port','2'}
 'a_ref'  'TF'    {'Numerator','[1 0]','Denominator','[tau_d 1]'}
 'M_gain' 'Gain'  {'Gain','M_eff'}
 'tanh_in' 'Gain' {'Gain','2'}
 'tanh_f' 'Trig'  {'Operator','tanh'}
 'F0_gain' 'Gain' {'Gain',['road_F0_' ks]}
 'sq'     'Math'  {'Operator','square'}
 'C_gain' 'Gain'  {'Gain','road_C'}
 'Frl'    'Sum'   {'Inputs','++'}
 'err'    'Sum'   {'Inputs','+-'}
 'Kp'     'Gain'  {'Gain','Kp_drv'}
 'integ'  'Int'   {'InitialCondition','0','LimitOutput','on','UpperSaturationLimit','Fi_lim/Ki_drv','LowerSaturationLimit','-Fi_lim/Ki_drv'}
 'Ki'     'Gain'  {'Gain','Ki_drv'}
 'Fsum'   'Sum'   {'Inputs','++++'}
 'F_cmd'  'Out'   {'Port','1'}
 }, {
 'v_ref/1'  'a_ref/1'
 'a_ref/1'  'M_gain/1'
 'M_gain/1' 'Fsum/1'
 'v_ref/1'  'tanh_in/1'
 'tanh_in/1' 'tanh_f/1'
 'tanh_f/1' 'F0_gain/1'
 'F0_gain/1' 'Frl/1'
 'v_ref/1'  'sq/1'
 'sq/1'     'C_gain/1'
 'C_gain/1' 'Frl/2'
 'Frl/1'    'Fsum/2'
 'v_ref/1'  'err/1'
 'v/1'      'err/2'
 'err/1'    'Kp/1'
 'Kp/1'     'Fsum/3'
 'err/1'    'integ/1'
 'integ/1'  'Ki/1'
 'Ki/1'     'Fsum/4'
 'Fsum/1'   'F_cmd/1'
 });

%% -------------------------------------------------------------- Controller
% in: F_cmd, v     out: F_trac, F_brk, F_regen [N at the wheels]
fill(ctl, {
 'F_cmd'  'In'    {'Port','1'}
 'v'      'In'    {'Port','2'}
 'zero'   'Const' {'Value','0'}
 'v_min'  'Const' {'Value','0.5'}
 'rpm'    'Gain'  {'Gain','fd_ratio/r_wh*60/(2*pi)'}
 'mot_curve' 'Lut' {'BreakpointsForDimension1','mot_rpm','Table','mot_trq','ExtrapMethod','Clip'}
 'Fmax'   'Gain'  {'Gain','fd_ratio*eta_fd/r_wh'}
 'trac_pos' 'MinMax' {'Function','max','Inputs','2'}
 'trac_lim' 'MinMax' {'Function','min','Inputs','2'}
 'neg'    'Gain'  {'Gain','-1'}
 'brk_req' 'MinMax' {'Function','max','Inputs','2'}
 'fr_off' 'Const' {'Value','regen_v0'}
 'fr_sub' 'Sum'   {'Inputs','+-'}
 'fr_gain' 'Gain' {'Gain','1/(regen_v1-regen_v0)'}
 'fr_sat' 'Sat'   {'UpperLimit','1','LowerLimit','0'}
 'Frg_req' 'Prod' {'Inputs','**'}
 'v_floor' 'MinMax' {'Function','max','Inputs','2'}
 'P_lim'  'Const' {'Value','P_regen_max'}
 'Fpl'    'Prod'  {'Inputs','*/'}
 'Frg'    'MinMax' {'Function','min','Inputs','3'}
 'F_trac' 'Out'   {'Port','1'}
 'F_brk'  'Out'   {'Port','2'}
 'F_regen' 'Out'  {'Port','3'}
 }, {
 'v/1'        'rpm/1'
 'rpm/1'      'mot_curve/1'
 'mot_curve/1' 'Fmax/1'
 'F_cmd/1'    'trac_pos/1'
 'zero/1'     'trac_pos/2'
 'trac_pos/1' 'trac_lim/1'
 'Fmax/1'     'trac_lim/2'
 'trac_lim/1' 'F_trac/1'
 'F_cmd/1'    'neg/1'
 'neg/1'      'brk_req/1'
 'zero/1'     'brk_req/2'
 'brk_req/1'  'F_brk/1'
 'v/1'        'fr_sub/1'
 'fr_off/1'   'fr_sub/2'
 'fr_sub/1'   'fr_gain/1'
 'fr_gain/1'  'fr_sat/1'
 'brk_req/1'  'Frg_req/1'
 'fr_sat/1'   'Frg_req/2'
 'v/1'        'v_floor/1'
 'v_min/1'    'v_floor/2'
 'P_lim/1'    'Fpl/1'
 'v_floor/1'  'Fpl/2'
 'Frg_req/1'  'Frg/1'
 'Fmax/1'     'Frg/2'
 'Fpl/1'      'Frg/3'
 'Frg/1'      'F_regen/1'
 });
% 'fr_off' is a Constant block; Sum '+-' = v - regen_v0
%% ------------------------------------------------------------------ Chassis
% in: F_trac, F_brk    out: v [m/s]    M*dv/dt = F_trac - F_brk - road load,  v >= 0
fill(chs, {
 'F_trac' 'In'    {'Port','1'}
 'F_brk'  'In'    {'Port','2'}
 'tanh_in' 'Gain' {'Gain','2'}
 'tanh_f' 'Trig'  {'Operator','tanh'}
 'F0_gain' 'Gain' {'Gain',['road_F0_' ks]}
 'sq'     'Math'  {'Operator','square'}
 'C_gain' 'Gain'  {'Gain','road_C'}
 'Frl'    'Sum'   {'Inputs','++'}
 'Fnet'   'Sum'   {'Inputs','+--'}
 'invM'   'Gain'  {'Gain','1/M_eff'}
 'v_int'  'Int'   {'InitialCondition','0','LimitOutput','on','UpperSaturationLimit','inf','LowerSaturationLimit','0'}
 'v'      'Out'   {'Port','1'}
 }, {
 'F_trac/1' 'Fnet/1'
 'F_brk/1'  'Fnet/2'
 'v_int/1'  'tanh_in/1'
 'tanh_in/1' 'tanh_f/1'
 'tanh_f/1' 'F0_gain/1'
 'F0_gain/1' 'Frl/1'
 'v_int/1'  'sq/1'
 'sq/1'     'C_gain/1'
 'C_gain/1' 'Frl/2'
 'Frl/1'    'Fnet/3'
 'Fnet/1'   'invM/1'
 'invM/1'   'v_int/1'
 'v_int/1'  'v/1'
 });

%% --------------------------------------------------------------- Powertrain
% in: F_trac, F_regen, v, hv    out: P_batt [W] (DC bus power, +discharge / -charge)
fill(ptr, {
 'F_trac'  'In'   {'Port','1'}
 'F_regen' 'In'   {'Port','2'}
 'v'       'In'   {'Port','3'}
 'hv'      'In'   {'Port','4'}
 'Fw'      'Sum'  {'Inputs','+-'}
 'Pw'      'Prod' {'Inputs','**'}
 'P_drive' 'Gain' {'Gain','1/eta_drive'}
 'P_regen' 'Gain' {'Gain','eta_regen'}
 'sw'      'Switch' {'Criteria','u2 >= Threshold','Threshold','0'}
 'loss_v'  'Gain' {'Gain','k_v'}
 'Fsq'     'Math' {'Operator','square'}
 'loss_T'  'Gain' {'Gain','k_T'}
 'acc'     'Gain' {'Gain','P_acc'}
 'Psum'    'Sum'  {'Inputs','++++'}
 'P_batt'  'Out'  {'Port','1'}
 }, {
 'F_trac/1'  'Fw/1'
 'F_regen/1' 'Fw/2'
 'Fw/1'      'Pw/1'
 'v/1'       'Pw/2'
 'Pw/1'      'P_drive/1'
 'Pw/1'      'P_regen/1'
 'P_drive/1' 'sw/1'
 'Fw/1'      'sw/2'
 'P_regen/1' 'sw/3'
 'v/1'       'loss_v/1'
 'Fw/1'      'Fsq/1'
 'Fsq/1'     'loss_T/1'
 'hv/1'      'acc/1'
 'sw/1'      'Psum/1'
 'loss_v/1'  'Psum/2'
 'loss_T/1'  'Psum/3'
 'acc/1'     'Psum/4'
 'Psum/1'    'P_batt/1'
 });

%% ------------------------------------------------------------------ Battery
% in: P_batt [W], hv    out: I [A], V [V], SOC [%]
%   I from  P = (Voc - Vp - R*I)*I   ->  I = (Veff - sqrt(Veff^2 - 4*R*P)) / (2*R)
fill(bat, {
 'P_batt'  'In'   {'Port','1'}
 'hv'      'In'   {'Port','2'}
 'Voc'     'Lut'  {'BreakpointsForDimension1','OCV_soc','Table','OCV_tbl','ExtrapMethod','Clip'}
 'R0'      'Lut'  {'BreakpointsForDimension1','R_soc','Table','R_dis_tbl','ExtrapMethod','Clip'}
 'R_chg'   'Gain' {'Gain','R_chg_ratio'}
 'R_sw'    'Switch' {'Criteria','u2 >= Threshold','Threshold','0'}
 'Veff'    'Sum'  {'Inputs','+-'}
 'Veff2'   'Math' {'Operator','square'}
 'RP'      'Prod' {'Inputs','**'}
 'RP4'     'Gain' {'Gain','4'}
 'disc'    'Sum'  {'Inputs','+-'}
 'disc_pos' 'Sat' {'UpperLimit','inf','LowerLimit','0'}
 'root'    'Math' {'Operator','sqrt'}
 'num'     'Sum'  {'Inputs','+-'}
 'R2'      'Gain' {'Gain','2'}
 'Idiv'    'Prod' {'Inputs','*/'}
 'I_sat'   'Sat'  {'UpperLimit','I_max','LowerLimit','-I_max'}
 'I_hv'    'Prod' {'Inputs','**'}
 'Vp'      'TF'   {'Numerator','Rp_polar','Denominator','[tau_polar 1]'}
 'IR'      'Prod' {'Inputs','**'}
 'Vt0'     'Sum'  {'Inputs','+-'}
 'Vt'      'Prod' {'Inputs','**'}
 'Qb'      'Gain' {'Gain','Qb_cap'}
 'Qeff'    'Bias' {'Bias','Qa_cap'}
 'dsoc_q'  'Prod' {'Inputs','*/'}
 'dsoc_k'  'Gain' {'Gain','-100/3600'}
 'soc_int' 'Int'  {'InitialCondition',['soc_init_' ks],'LimitOutput','on','UpperSaturationLimit','100','LowerSaturationLimit','0'}
 'I'       'Out'  {'Port','1'}
 'V'       'Out'  {'Port','2'}
 'SOC'     'Out'  {'Port','3'}
 }, {
 'soc_int/1' 'Voc/1'
 'soc_int/1' 'R0/1'
 'R0/1'      'R_chg/1'
 'R0/1'      'R_sw/1'
 'P_batt/1'  'R_sw/2'
 'R_chg/1'   'R_sw/3'
 'Voc/1'     'Veff/1'
 'Vp/1'      'Veff/2'
 'Veff/1'    'Veff2/1'
 'R_sw/1'    'RP/1'
 'P_batt/1'  'RP/2'
 'RP/1'      'RP4/1'
 'Veff2/1'   'disc/1'
 'RP4/1'     'disc/2'
 'disc/1'    'disc_pos/1'
 'disc_pos/1' 'root/1'
 'Veff/1'    'num/1'
 'root/1'    'num/2'
 'R_sw/1'    'R2/1'
 'num/1'     'Idiv/1'
 'R2/1'      'Idiv/2'
 'Idiv/1'    'I_sat/1'
 'I_sat/1'   'I_hv/1'
 'hv/1'      'I_hv/2'
 'I_hv/1'    'Vp/1'
 'R_sw/1'    'IR/1'
 'I_hv/1'    'IR/2'
 'Veff/1'    'Vt0/1'
 'IR/1'      'Vt0/2'
 'Vt0/1'     'Vt/1'
 'hv/1'      'Vt/2'
 'soc_int/1' 'Qb/1'
 'Qb/1'      'Qeff/1'
 'I_hv/1'    'dsoc_q/1'
 'Qeff/1'    'dsoc_q/2'
 'dsoc_q/1'  'dsoc_k/1'
 'dsoc_k/1'  'soc_int/1'
 'I_hv/1'    'I/1'
 'Vt/1'      'V/1'
 'soc_int/1' 'SOC/1'
 });

%% ----------------------------------------------------- top-level connections
add_block('simulink/Sinks/To Workspace',[lane '/ws_soc'],'VariableName',['sim_soc_' ks],'SaveFormat','Timeseries','SampleTime','-1');
add_block('simulink/Sinks/To Workspace',[lane '/ws_current'],'VariableName',['sim_current_' ks],'SaveFormat','Timeseries','SampleTime','-1');
add_block('simulink/Sinks/To Workspace',[lane '/ws_voltage'],'VariableName',['sim_voltage_' ks],'SaveFormat','Timeseries','SampleTime','-1');
add_block('simulink/Sinks/To Workspace',[lane '/ws_speed'],'VariableName',['sim_speed_' ks],'SaveFormat','Timeseries','SampleTime','-1');
add_block('simulink/Sinks/To Workspace',[lane '/ws_refspeed'],'VariableName',['ref_speed_' ks],'SaveFormat','Timeseries','SampleTime','-1');

L = {
 'speed_profile/1' 'mph_to_mps/1'
 'mph_to_mps/1'    'Driver/1'
 'mph_to_mps/1'    'ws_refspeed/1'
 'Chassis/1'       'Driver/2'
 'Chassis/1'       'Controller/2'
 'Chassis/1'       'Powertrain/3'
 'Chassis/1'       'ws_speed/1'
 'Driver/1'        'Controller/1'
 'Controller/1'    'Chassis/1'
 'Controller/2'    'Chassis/2'
 'Controller/1'    'Powertrain/1'
 'Controller/3'    'Powertrain/2'
 'hv_profile/1'    'Powertrain/4'
 'hv_profile/1'    'Battery/2'
 'Powertrain/1'    'Battery/1'
 'Battery/1'       'ws_current/1'
 'Battery/2'       'ws_voltage/1'
 'Battery/3'       'ws_soc/1'
 };
for i = 1:size(L,1)
    add_line(lane, L{i,1}, L{i,2}, 'autorouting','on');
end

%% ----------------------------- comparison scope of this dataset (dyno vs simulated, 4 axes)
% The scope sits in an enabled subsystem that is only active while the test of this dataset is running, so its
% time axis is exactly the length of the dataset although all four lanes run in the same simulation.
add_block('simulink/Sources/Clock',[lane '/clk']);
add_block('simulink/Logic and Bit Operations/Compare To Constant',[lane '/test_running'],'relop','<=','const',['T_end_' ks]);
add_line(lane,'clk/1','test_running/1','autorouting','on');
box = [lane '/ScopeBox'];
add_block('simulink/Ports & Subsystems/Enabled Subsystem', box);
Simulink.SubSystem.deleteContents(box);
if isempty(find_system(box,'SearchDepth',1,'BlockType','EnablePort'))
    add_block('simulink/Ports & Subsystems/Enable',[box '/Enable']);
end
scn = ['Scope_' dsname];
add_block('simulink/Sinks/Scope',[box '/' scn],'NumInputPorts','4');
cmp = {  % dyno / reference source    model source     dyno name     simulated name    title of the axes
 'mph_to_mps/1'    'Chassis/1'  'Reference'  'Simulated'  'Vehicle speed (m/s)'
 'dyno_soc/1'      'Battery/3'  'Dyno'       'Simulated'  'Battery SOC (%)'
 'dyno_current/1'  'Battery/1'  'Dyno'       'Simulated'  'Battery current (A)'
 'dyno_voltage/1'  'Battery/2'  'Dyno'       'Simulated'  'Battery voltage (V)'
 };
for q = 1:size(cmp,1)
    mx = sprintf('mux%d',q);
    add_block('simulink/Sources/In1',[box sprintf('/d%d',q)],'Port',num2str(2*q-1));
    add_block('simulink/Sources/In1',[box sprintf('/s%d',q)],'Port',num2str(2*q));
    add_block('simulink/Signal Routing/Mux',[box '/' mx],'Inputs','2','DisplayOption','none');
    h1 = add_line(box, sprintf('d%d/1',q), [mx '/1'], 'autorouting','on');
    h2 = add_line(box, sprintf('s%d/1',q), [mx '/2'], 'autorouting','on');
    set_param(h1,'Name',cmp{q,3});  set_param(h2,'Name',cmp{q,4});    % legend text
    add_line(box, [mx '/1'], [scn '/' num2str(q)], 'autorouting','on');
    add_line(lane, cmp{q,1}, sprintf('ScopeBox/%d',2*q-1), 'autorouting','on');
    add_line(lane, cmp{q,2}, sprintf('ScopeBox/%d',2*q),   'autorouting','on');
end
add_line(lane,'test_running/1','ScopeBox/Enable','autorouting','on');
try
    cfg = get_param([box '/' scn],'ScopeConfiguration');
    cfg.LayoutDimensions = [4 1];
    cfg.Position = [10+630*(k-1) 60 620 760];                  % [left bottom width height] on the screen
    cfg.OpenAtSimulationStart = true;                          % scope window opens by itself when the model runs
    for q = 1:size(cmp,1)
        cfg.ActiveDisplay = q;
        cfg.AxesScaling   = 'Auto';
        cfg.ShowLegend    = true;
        cfg.Title         = cmp{q,5};
    end
    cfg.ActiveDisplay = 1;
    cfg.Title = ['Dataset ' dsname '  -  ' cmp{1,5}];
catch ME
    warning('scope config %s: %s',scn,ME.message);
end
try   % time axis = length of this dataset
    cfg.TimeSpan = num2str(Tend);
    cfg.TimeSpanOverrunMode = 'Wrap';
catch ME
    warning('scope time span %s: %s',scn,ME.message);
end
try, Simulink.BlockDiagram.arrangeSystem(lane); catch, end
end

%% ---------------------------------------------------------------- helpers
function sub = mksub(parent, name)
    sub = [parent '/' name];
    add_block('simulink/Ports & Subsystems/Subsystem', sub);
    Simulink.SubSystem.deleteContents(sub);
end

function fill(sys, blocks, lines)
    for i = 1:size(blocks,1)
        add_block(libpath(blocks{i,2}), [sys '/' blocks{i,1}], blocks{i,3}{:});
    end
    for i = 1:size(lines,1)
        add_line(sys, lines{i,1}, lines{i,2}, 'autorouting','on');
    end
    try, Simulink.BlockDiagram.arrangeSystem(sys); catch, end
end

function p = libpath(t)
    switch t
        case 'In',     p = 'simulink/Sources/In1';
        case 'Out',    p = 'simulink/Sinks/Out1';
        case 'Const',  p = 'simulink/Sources/Constant';
        case 'Gain',   p = 'simulink/Math Operations/Gain';
        case 'Sum',    p = 'simulink/Math Operations/Sum';
        case 'Prod',   p = 'simulink/Math Operations/Product';
        case 'Math',   p = 'simulink/Math Operations/Math Function';
        case 'MinMax', p = 'simulink/Math Operations/MinMax';
        case 'Trig',   p = 'simulink/Math Operations/Trigonometric Function';
        case 'Bias',   p = 'simulink/Math Operations/Bias';
        case 'Sat',    p = 'simulink/Discontinuities/Saturation';
        case 'Switch', p = 'simulink/Signal Routing/Switch';
        case 'Int',    p = 'simulink/Continuous/Integrator';
        case 'TF',     p = 'simulink/Continuous/Transfer Fcn';
        case 'Lut',    p = 'simulink/Lookup Tables/1-D Lookup Table';
        otherwise, error('unknown block type %s',t);
    end
end
