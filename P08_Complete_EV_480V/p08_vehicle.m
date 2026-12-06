function msg = p08_vehicle(res)
%P08_VEHICLE Complete 480 V battery electric vehicle (system level model)
%  HV pack - junction box (fuse, contactors, precharge, DC link) - traction
%  inverter + motor - reduction gear, differential, tyres, vehicle body -
%  HV accessories - 480/14 V DC-DC - 12 V battery and low voltage loads -
%  on-board charger - BMS - VCU - motor speed controller - thermal - dashboard
mdl = 'ev_complete_480V';
p = vehicle_params();
[src, sen] = ev_signs();
load_system('sdl_lib');
rot = driveline_direction(p, src);
ev_new(mdl, p.Tstop, 0.1, 'variable');
set_param(mdl,'RelTol','1e-3');
% around standstill the controller blocks can chatter : use the adaptive
% zero-crossing algorithm (circuit switches still need zero-crossing detection)
set_param(mdl,'ZeroCrossAlgorithm','Adaptive','MaxConsecutiveZCsMsg','none');
ev_vars(mdl, p);
names('reset');

% every vehicle component is built inside its own subsystem; high voltage and
% mechanical connections between subsystems go through Simscape connection ports
dc  = subsys(mdl,'Drive_Cycle_and_Road',[100 100]);              drive_cycle(dc);
spd = subsys(mdl,'Motor_Speed_Controller',[400 100]);            speed_controller(spd);
vc  = subsys(mdl,'Vehicle_Control_Unit',[700 100]);              vcu(vc);
bm  = subsys(mdl,'Battery_Management_System',[1000 100]);        bms(bm);
bat = subsys(mdl,'HV_Battery_Pack_480V',[100 350]);              hv_battery(bat);
jb  = subsys(mdl,'HV_Junction_Box_and_Precharge',[400 350]);     junction_box(jb);
mot = subsys(mdl,'Traction_Inverter_and_Motor',[700 350]);       traction(mot, sen);
trn = subsys(mdl,'Transmission_Brakes_Vehicle_Body',[1000 350]); cport(trn,'Shaft','Left',[1550 1385]);
driveline(trn, p, rot, src, 'Shaft','port');
acc = subsys(mdl,'HV_Accessory_Loads',[700 550]);                hv_accessories(acc);
dcc = subsys(mdl,'DCDC_Converter_480V_to_14V',[700 750]);        dcdc_average(dcc);
lv  = subsys(mdl,'LV_12V_Battery_and_Loads',[1000 750]);         lv_system(lv);
obc = subsys(mdl,'OnBoard_Charger_7kW',[700 950]);               charger(obc);
th  = subsys(mdl,'Thermal_Management',[100 750]);                thermal(th);
ec  = subsys(mdl,'Energy_and_Range_Computer',[100 950]);         dashboard_calc(ec);
dashboard_displays(mdl);

% high voltage bus and drive shaft wiring between the subsystems
J = 'HV_Junction_Box_and_Precharge'; M = 'Traction_Inverter_and_Motor';
A = 'HV_Accessory_Loads'; D = 'DCDC_Converter_480V_to_14V'; C = 'OnBoard_Charger_7kW';
ev_ssc(mdl,'HV_Battery_Pack_480V','HVp',J,'Bp'); ev_ssc(mdl,'HV_Battery_Pack_480V','HVn',J,'Bn');
bus = {J, M, A, D, C};
for k = 1:numel(bus)-1
    ev_ssc(mdl,bus{k},'DCp',bus{k+1},'DCp'); ev_ssc(mdl,bus{k},'DCn',bus{k+1},'DCn');
end
ev_ssc(mdl,M,'Shaft','Transmission_Brakes_Vehicle_Body','Shaft');

main = {{'v_ref','v_kmh'},{'T_dem','T_mot'},'rpm',{'Vpack','Vdc'},'Ibat','SOC_pct',{'P_batt_kW','P_hvacc_kW','P_dcdc_kW'}};
lvt  = {'Vlv',{'I12','I_dcdc'},'I_lv_load','SOC12_pct','T_bat','T_motor',{'T_brake','grade_pct'},{'fan_on','brake_lamp'}};
ev_scope(mdl,'Scope_Drive_and_HV',[1550 100],main);
ev_scope(mdl,'Scope_LV_and_Thermal',[1550 500],lvt);
tags = {'I_lv_load','v_ref','v_kmh','T_dem','T_mot','rpm','n_ref','Vpack','Vdc','Ibat','Imot','SOC_pct','P_batt_kW', ...
    'P_hvacc_kW','P_dcdc_kW','Vlv','I12','I_dcdc','SOC12_pct','T_bat','T_motor','T_brake','grade_pct', ...
    'fan_on','brake_lamp','k_neg','k_pre','k_pos','ready','fault','I_obc','E_net','E_regen','E_chg', ...
    'E_acc','E_lv','dist_km','whkm','range_km','Fz_front','P_mot_kW'};
dl = subsys(mdl,'Data_Logging',[400 950]); ev_log(dl,[100 100],tags,1);

% the implicit solver needs input derivatives : filter every Simulink-PS input
bl = find_system(mdl,'SearchDepth',2,'Type','block');
for k = 1:numel(bl)
    try
        set_param(bl{k},'FilteringAndDerivatives','filter','SimscapeFilterOrder','1','InputFilterTimeConstant','0.001');
    catch
    end
end

% no zero-crossing search needed on the signal blocks (they are sampled every 10 ms)
for k = 1:numel(bl)
    try, set_param(bl{k},'ZeroCross','off'); catch, end
end

% signal tags are shared between the subsystems
gt = find_system(mdl,'SearchDepth',2,'BlockType','Goto');
for k = 1:numel(gt), set_param(gt{k},'TagVisibility','global'); end
% automatic layout for the signal-only subsystems
for q = {dc, spd, vc, bm, th, ec, dl}
    try, Simulink.BlockDiagram.arrangeSystem(q{1}); catch, end
end
ev_title(mdl,[100 -60],'Complete 480 V battery electric vehicle : MIDC-type drive cycle (0-1180 s) followed by 7.2 kW AC charging');
ev_finish(mdl,res);
try
    % wiring check : short run with Simscape logging, every connection must exist
    % (also across the subsystem boundaries)
    c = getappdata(0,'ev_conn');
    c = [c; {'Ibat_Sensor','n','Main_Fuse','p'; 'Pack_OCV','n','Main_Contactor_Neg','p'; ...
        'C_dclink','p','Imot_Sensor','p'; 'C_dclink','n','Inverter_and_PMSM','Vm'; ...
        'C_dclink','p','AC_Compressor','tail'; 'C_dclink','n','AC_Compressor','head'; ...
        'C_dclink','p','PTC_Cabin_Heater','tail'; 'C_dclink','p','Battery_Chiller_Heater','tail'; ...
        'C_dclink','p','DCDC_HV_Input','tail'; 'C_dclink','n','DCDC_HV_Input','head'; ...
        'C_dclink','p','OnBoard_Charger_Output','head'; 'C_dclink','n','OnBoard_Charger_Output','tail'; ...
        'Gear_Torque_Sensor','C','Reduction_Gear','B'; 'I12_Sensor','n','Vlv_Sensor','p'; ...
        'I12_Sensor','n','DCDC_LV_Output','head'; 'I12_Sensor','n','SW_Brake_Vacuum_Pump','p'; ...
        'Battery_12V','n','Brake_Vacuum_Pump','n'}];
    setappdata(0,'ev_conn',c);
    set_param(mdl,'SimscapeLogType','all','SimscapeLogName','simlog');
    o = sim(mdl,'StopTime','47');
    [nbad, nok, txt] = ev_netcheck(o.simlog);
    fprintf('wiring check: %d connections confirmed, %d missing\n%s', nok, nbad, txt);
    set_param(mdl,'SimscapeLogType','none');
    if nbad > 0, error('p08:wiring','%s',txt); end
    out = sim(mdl);
catch e
    rethrow(e)
end
msg = [report(out, p, rot) sprintf(' | wiring check %d/%d', nok, nok+nbad)];
ev_plot(out,main,fullfile(res,[mdl '_drive_and_HV.png']),'Drive cycle and high voltage system',[0 p.Tstop]);
ev_plot(out,lvt,fullfile(res,[mdl '_LV_and_thermal.png']),'12 V system, thermal and brakes',[0 p.Tstop]);
ev_plot(out,{'Vdc','Ibat',{'k_neg','k_pre','k_pos','ready'}},fullfile(res,[mdl '_precharge.png']),'Precharge and contactor sequence',[0 1]);
ev_plot(out,{'I_obc','Ibat','Vpack','SOC_pct'},fullfile(res,[mdl '_charging.png']),'AC charging through the on-board charger',[1190 p.Tstop]);
ev_plot(out,{{'E_net','E_regen','E_acc','E_lv','E_chg'},'dist_km','whkm','range_km'},fullfile(res,[mdl '_energy.png']),'Energy (kWh), distance, consumption and range',[0 p.Tstop]);
close_system(mdl,0);
end

% ===================================================================== data
function p = vehicle_params()
p.Tstop = 1500; p.t_plug = 1200; p.Tb = 0.01;
% drive cycle : 4 x urban (ECE-15) + extra urban limited to 90 km/h (MIDC type)
ut = [0 11 15 23 28 49 61 85 96 117 143 155 163 176 188];
uv = [0 0  15 15 0  0  32 32 0  0   50  50  35  35  0 ];
t = []; v = [];
for k = 0:3, t = [t ut+195*k]; v = [v uv]; end %#ok<AGROW>
et = [0 20 61 111 119 188 201 251 276 336 370 400];
ev_ = [0 0  70 70  50  50  70  70  90  90  0   0];
p.dc_t = [t et+780 p.Tstop]; p.dc_v = [v ev_ 0];
p.da_t = p.dc_t; p.da_a = [diff(p.dc_v)./diff(p.dc_t)/3.6 0];
p.gr_t = [0 840 845 868 874 893 898 p.Tstop]; p.gr_v = [0 0 5 5 -5 -5 0 0];
% 480 V pack : 130 series NMC cells, 150 Ah (about 72 kWh)
p.Ns = 130; p.Qah = 150; p.SOC0 = 0.80; p.Epack = 72;
p.soc_bp = [0 .05 .1 .2 .3 .4 .5 .6 .7 .8 .9 .95 1];
p.ocv_cell = [3.00 3.35 3.48 3.58 3.62 3.66 3.70 3.78 3.86 3.95 4.06 4.12 4.18];
p.R0b = 0.065; p.R1b = 0.035; p.C1b = 800;
p.Cth_bat = 4.2e5; p.UAb = 25; p.Tamb = 35; p.Tbat0 = 36; p.Qchill = 3000; p.COP = 2.5; p.Qheat = 3000;
% junction box
p.Rpre = 30; p.Cdc = 1500e-6; p.t_neg = 0.1; p.t_pre = 0.2; p.pre_frac = 0.98; p.Ifuse = 600;
% traction motor : 150 kW, 310 Nm
p.mot_w = [0 4600 6000 9000 12000 14000]; p.mot_T = [310 310 239 159 119 102];
p.mot_eff = 94; p.mot_J = 0.05; p.eta_m = 0.92;
% transmission and vehicle
p.G1 = 3; p.G2 = 3; p.Gt = 9;
p.veh_m = 1800; p.veh_Cd = 0.27; p.veh_A = 2.3; p.veh_xf = 1.35; p.veh_xr = 1.45; p.veh_h = 0.5;
p.veh_rw = 0.33; p.veh_Crr = 0.011; p.Jw = 1.0;
% motor speed controller (PI on motor speed with feed-forward)
p.Jeff = p.veh_m*p.veh_rw^2/p.Gt^2 + p.mot_J + 4*p.Jw/p.Gt^2;
p.Kp = 14; p.Ki = 10;
% regeneration and BMS power limits
p.Tregen = 160; p.Pdis = 160e3; p.Pchg = 70e3;
% HV accessories (W against time)
p.ac_t = [0 20 400 900 1180]; p.ac_v = [0 2000 1200 2000 0];
p.ptc_t = [0 500 560]; p.ptc_v = [0 3000 0];
% DC-DC and 12 V battery
p.Vlv_ref = 14.2; p.Idc_max = 200; p.eta_dc = 0.93;
p.SOC12_0 = 0.70; p.Q12 = 70; p.R0_12 = 0.012; p.R1_12 = 0.08; p.C1_12 = 500;
% on-board charger
p.Pobc = 7200; p.Vcv = 4.15*130; p.eta_obc = 0.94;
end

% ============================================================ signal helpers
function n = names(prefix)
persistent k
if strcmp(prefix,'reset') || isempty(k), k = 0; end
k = k + 1; n = sprintf('%s_%d',prefix,k);
end

function y = op(mdl, lib, name, in, varargin)
% add block, set parameters, connect inputs ('Block/1' or '@tag'); returns 'name/1'
persistent n
if isempty(n) || strcmp(name,'#reset'), n = 0; end
n = n + 1;
col = mod(n,12); row = floor(n/12);
ev_add(mdl, lib, name, [100+110*col 100+70*row 50 34], varargin{:});
for i = 1:numel(in)
    s = in{i};
    if s(1) == '@'
        f = names('F'); ev_from(mdl, f, [30+110*col 100+70*row+14*(i-1)], s(2:end)); s = [f '/1'];
    end
    ev_sl(mdl, s, sprintf('%s/%d',name,i));
end
y = [name '/1'];
end

function tag(mdl, src, t)
% publish signal SRC ('Block/1') as Goto tag T
g = ['Go_' t];
ev_add(mdl,'simulink/Signal Routing/Goto',g,[2400 100+25*mod(numel(find_system(mdl,'SearchDepth',1,'BlockType','Goto')),60) 55 20], ...
    'GotoTag',t,'ShowName','off');
ev_sl(mdl, src, [g '/1']);
end

function y = K(mdl, name, v)
y = op(mdl,'simulink/Sources/Constant',name,{},'Value',v);
end
function y = Gn(mdl, name, k, a)
y = op(mdl,'simulink/Math Operations/Gain',name,{a},'Gain',k);
end
function y = Su(mdl, name, signs, varargin)
y = op(mdl,'simulink/Math Operations/Sum',name,varargin,'Inputs',signs);
end
function y = Pr(mdl, name, signs, varargin)
y = op(mdl,'simulink/Math Operations/Product',name,varargin,'Inputs',signs);
end
function y = Mm(mdl, name, fn, varargin)
y = op(mdl,'simulink/Math Operations/MinMax',name,varargin,'Function',fn,'Inputs',num2str(numel(varargin)));
end
function y = Lu(mdl, name, bp, tb, a, interp)
if nargin < 6, interp = 'Linear point-slope'; end
y = op(mdl,'simulink/Lookup Tables/1-D Lookup Table',name,{a},'BreakpointsForDimension1',bp,'Table',tb, ...
    'InterpMethod',interp,'ExtrapMethod','Clip');
end
function y = Cmp(mdl, name, rel, c, a)
r = op(mdl,'simulink/Logic and Bit Operations/Compare To Constant',[name '_c'],{a},'relop',rel,'const',c);
y = op(mdl,'simulink/Signal Attributes/Data Type Conversion',name,{r},'OutDataTypeStr','double');
end
function y = Rel(mdl, name, rel, a, b)
r = op(mdl,'simulink/Logic and Bit Operations/Relational Operator',[name '_r'],{a,b},'Operator',rel);
y = op(mdl,'simulink/Signal Attributes/Data Type Conversion',name,{r},'OutDataTypeStr','double');
end
function y = Lg(mdl, name, o, varargin)
if strcmp(o,'NOT')
    r = op(mdl,'simulink/Logic and Bit Operations/Logical Operator',[name '_l'],varargin,'Operator','NOT');
else
    r = op(mdl,'simulink/Logic and Bit Operations/Logical Operator',[name '_l'],varargin,'Operator',o,'Inputs',num2str(numel(varargin)));
end
y = op(mdl,'simulink/Signal Attributes/Data Type Conversion',name,{r},'OutDataTypeStr','double');
end
function y = Lp(mdl, name, tau, a)
y = op(mdl,'simulink/Continuous/Transfer Fcn',name,{a},'Numerator','[1]','Denominator',sprintf('[%s 1]',tau));
end
function y = In(mdl, name, a, ic)
y = op(mdl,'simulink/Continuous/Integrator',name,{a},'InitialCondition',ic);
end
function y = Zh(mdl, name, a)
y = op(mdl,'simulink/Discrete/Zero-Order Hold',name,{a},'SampleTime','Tb');
end
function y = Ud(mdl, name, a)
y = op(mdl,'simulink/Discrete/Unit Delay',name,{a},'SampleTime','Tb');
end

function s = subsys(mdl, name, pos)
% empty subsystem at position [x y] on the top level
s = [mdl '/' name];
add_block('built-in/Subsystem', s, 'Position', [pos(1) pos(2) pos(1)+200 pos(2)+110]);
end
function cport(mdl, name, side, pos)
% Simscape connection port of a subsystem
ev_add(mdl,'nesl_utility/Connection Port',name,[pos(1) pos(2) 30 20],'Side',side);
end

% ============================================================== controllers
function drive_cycle(mdl)
op(mdl,'simulink/Sources/Clock','Clock',{}); tag(mdl,'Clock/1','t');
tag(mdl, Lu(mdl,'MIDC_Speed_kmh','dc_t','dc_v','@t'), 'v_ref');
tag(mdl, Lu(mdl,'Cycle_Acceleration','da_t','da_a','@t','Flat'), 'a_ref');
g = Lu(mdl,'Road_Grade_percent','gr_t','gr_v','@t'); tag(mdl,g,'grade_pct');
r = Gn(mdl,'Grade_fraction','0.01',g);
tag(mdl, op(mdl,'simulink/Math Operations/Trigonometric Function','Grade_angle',{r},'Operator','atan'), 'grade_rad');
end

function speed_controller(mdl)
% motor speed reference from the vehicle speed command
wr = Gn(mdl,'Speed_to_motor_rad_s','Gt/(3.6*veh_rw)','@v_ref');
tag(mdl, Gn(mdl,'Motor_rpm_ref','30/pi',wr), 'n_ref');
err = Su(mdl,'Speed_Error','+-',wr,'@w_f');
still = Lg(mdl,'Standstill','AND', Cmp(mdl,'Ref_zero','<','0.1','@v_ref'), ...
    Cmp(mdl,'Vehicle_stopped','<','0.5', op(mdl,'simulink/Math Operations/Abs','Abs_speed',{'@v_kmh'})));
tag(mdl, still, 'standstill');
rst = Lg(mdl,'PI_Reset','OR', still, Lg(mdl,'Not_enabled','NOT','@drive_en'));
pid = op(mdl,'simulink/Continuous/PID Controller','Speed_PI',{err, rst},'Controller','PI','P','Kp','I','Ki', ...
    'ExternalReset','level','LimitOutput','on','UpperSaturationLimit','350','LowerSaturationLimit','-400','AntiWindupMode','clamping');
% feed-forward : acceleration + rolling resistance + aerodynamic drag
ffa = Gn(mdl,'FF_accel','Jeff*Gt/veh_rw','@a_ref');
ffr = Gn(mdl,'FF_rolling','veh_Crr*veh_m*9.81*veh_rw/Gt', Cmp(mdl,'Moving_ref','>','0.5','@v_ref'));
v2 = op(mdl,'simulink/Math Operations/Math Function','Vref_sq',{Gn(mdl,'Vref_ms','1/3.6','@v_ref')},'Operator','square');
ffd = Gn(mdl,'FF_drag','0.5*1.18*veh_Cd*veh_A*veh_rw/Gt',v2);
tag(mdl, Su(mdl,'Torque_Demand','++++',pid,ffa,ffr,ffd), 'T_dem');
end

function vcu(mdl)
% vehicle control unit : torque limits, regeneration blending, friction brakes
aw = Mm(mdl,'Speed_floor','max', op(mdl,'simulink/Math Operations/Abs','Abs_w',{'@w_f'}), K(mdl,'One_rad','1'));
env = Lu(mdl,'Torque_Speed_Envelope','mot_w','mot_T', Gn(mdl,'to_rpm_abs','30/pi',aw));
pd = Pr(mdl,'T_from_BMS_discharge','*/', Gn(mdl,'x_eta_m','eta_m','@P_dis_lim'), aw);
tdmax = Mm(mdl,'T_drive_max','min',env,pd);
pc = Pr(mdl,'T_from_BMS_charge','*/','@P_chg_lim',aw);
fade = Lu(mdl,'Regen_fade_low_speed','[0 3 12 200]','[0 0 1 1]', op(mdl,'simulink/Math Operations/Abs','Abs_v',{'@v_kmh'}));
trmax = Pr(mdl,'T_regen_max','**', Mm(mdl,'T_regen_min','min',K(mdl,'T_regen_peak','Tregen'),env,pc), fade);
lim = op(mdl,'simulink/Discontinuities/Saturation Dynamic','Torque_Limiter',{tdmax,'@T_dem',Gn(mdl,'neg_regen','-1',trmax)});
men = Lg(mdl,'Motion_Enable','AND','@drive_en', Lg(mdl,'Not_standstill','NOT','@standstill'));
tm = Pr(mdl,'T_motor_command','**',lim,men); tag(mdl,tm,'T_cmd');
% friction brakes supply whatever the motor cannot regenerate; hold when parked
tb = Mm(mdl,'Brake_remainder','max', Su(mdl,'Cmd_minus_demand','+-',tm,'@T_dem'), K(mdl,'Zero_T','0'));
drive_part = Pr(mdl,'Brake_when_moving','**', Gn(mdl,'to_wheels','Gt',tb), men);
hold_part = Gn(mdl,'Parking_hold','800', Lg(mdl,'Parked','NOT',men));
total = Su(mdl,'Wheel_Brake_Torque','++',drive_part,hold_part); tag(mdl,total,'T_brake');
tag(mdl, Cmp(mdl,'Brake_Lamp','>','5', Pr(mdl,'Braking_demand','**', Gn(mdl,'neg_dem','-1','@T_dem'), men)), 'brake_lamp');
end

function bms(mdl)
% measurements (filtered sensors sampled every 10 ms)
vb = Zh(mdl,'ADC_Vpack', Lp(mdl,'AAF_Vpack','0.01','@Vpack'));
vd = Zh(mdl,'ADC_Vdc', Lp(mdl,'AAF_Vdc','0.01','@Vdc'));
ib = Zh(mdl,'ADC_Ibat', Lp(mdl,'AAF_Ibat','0.01','@Ibat'));
tb = Zh(mdl,'ADC_Tbat', Lp(mdl,'AAF_Tbat','0.01','@T_bat'));
vk = Zh(mdl,'ADC_speed', Lp(mdl,'AAF_speed','0.01','@v_kmh'));
tm = Zh(mdl,'BMS_Time','@t');
% state of charge by coulomb counting
soc = op(mdl,'simulink/Discrete/Discrete-Time Integrator','SOC_Counter',{Gn(mdl,'to_dSOC','-1/(3600*Qah)',ib)}, ...
    'SampleTime','Tb','InitialCondition','SOC0','LimitOutput','on','UpperSaturationLimit','1','LowerSaturationLimit','0');
tag(mdl,soc,'SOC'); tag(mdl, Gn(mdl,'SOC_percent','100',soc), 'SOC_pct');
% protection with latched fault code  1 OV, 2 UV, 4 over-current, 16 over-temperature
ov = Cmp(mdl,'Over_Voltage','>','548',vb);
uv = Lg(mdl,'Under_Voltage','AND', Cmp(mdl,'V_low','<','380',vb), Cmp(mdl,'After_start','>','1',tm));
oc = Lg(mdl,'Over_Current','OR', Cmp(mdl,'I_dis_high','>','Ifuse*0.85',ib), Cmp(mdl,'I_chg_high','<','-300',ib));
ot = Cmp(mdl,'Over_Temp','>','55',tb);
code = Su(mdl,'Fault_Code','++++', ov, Gn(mdl,'w_uv','2',uv), Gn(mdl,'w_oc','4',oc), Gn(mdl,'w_ot','16',ot));
fz = op(mdl,'simulink/Discrete/Unit Delay','Fault_Memory',{},'SampleTime','Tb');
fl = Mm(mdl,'Fault_Latch','max',code,fz); ev_sl(mdl,fl,'Fault_Memory/1'); tag(mdl,fl,'fault');
ok = Cmp(mdl,'No_Fault','<','0.5',fl);
% contactor sequence : negative -> precharge -> positive -> precharge open
neg = Lg(mdl,'Neg_Request','AND', Cmp(mdl,'t_neg_done','>=','t_neg',tm), ok);
charged = Lg(mdl,'Link_Charged','AND', Rel(mdl,'Vdc_near_Vpack','>', vd, Gn(mdl,'pre_level','pre_frac',vb)), ...
    Cmp(mdl,'t_pre_done','>=','t_pre+0.02',tm));
mem = op(mdl,'simulink/Discrete/Unit Delay','PreDone_Memory',{},'SampleTime','Tb');
done = Lg(mdl,'PreDone_Latch','OR',charged,mem); ev_sl(mdl,done,'PreDone_Memory/1');
pos = Lg(mdl,'Pos_Request','AND',done,ok);
dly = op(mdl,'simulink/Discrete/Delay','Close_Overlap',{pos},'DelayLength','10','SampleTime','Tb');
pre = Lg(mdl,'Pre_Request','AND', Cmp(mdl,'t_pre_start','>=','t_pre',tm), neg, Lg(mdl,'Overlap_done','NOT',dly));
tag(mdl, Ud(mdl,'Drv_Neg',neg), 'k_neg'); tag(mdl, Ud(mdl,'Drv_Pre',pre), 'k_pre'); tag(mdl, Ud(mdl,'Drv_Pos',pos), 'k_pos');
rd = op(mdl,'simulink/Discrete/Delay','Ready_Delay',{pos},'DelayLength','30','SampleTime','Tb');
ready = Lg(mdl,'Ready','AND',rd,ok); tag(mdl,ready,'ready');
chg = Lg(mdl,'Charge_Mode','AND', Cmp(mdl,'Plugged_in','>=','t_plug',tm), ...
    Cmp(mdl,'Car_parked','<','0.5', op(mdl,'simulink/Math Operations/Abs','Abs_adc_v',{vk})), ready);
tag(mdl,chg,'chg_mode');
tag(mdl, Lg(mdl,'Drive_Enable','AND',ready, Lg(mdl,'Not_charging','NOT',chg)), 'drive_en');
% power limits sent to the VCU
pdl = Pr(mdl,'Discharge_Limit','***', K(mdl,'P_dis_rated','Pdis'), ...
    Lu(mdl,'Dis_derate_SOC','[0 .05 .2 1]','[0 .25 1 1]',soc), ...
    Lu(mdl,'Dis_derate_T','[-20 0 15 45 55 60]','[.2 .5 1 1 .3 0]',tb));
tag(mdl,pdl,'P_dis_lim');
pcl = Pr(mdl,'Charge_Limit','***', K(mdl,'P_chg_rated','Pchg'), ...
    Lu(mdl,'Chg_derate_SOC','[0 .85 .97 1]','[1 1 0 0]',soc), ...
    Lu(mdl,'Chg_derate_T','[-10 0 15 45 55]','[0 .2 1 1 0]',tb));
tag(mdl,pcl,'P_chg_lim');
% charger current request : constant current then constant voltage
ev = Su(mdl,'CV_Error','+-', K(mdl,'V_cv','Vcv'), vb);
cvpi = op(mdl,'simulink/Discrete/Discrete PID Controller','CV_PI',{ev},'Controller','PI','P','0.5','I','2', ...
    'SampleTime','Tb','LimitOutput','on','UpperSaturationLimit','20','LowerSaturationLimit','0','AntiWindupMode','clamping');
cc = Pr(mdl,'CC_Current','*/', K(mdl,'P_obc_rated','Pobc'), Mm(mdl,'V_floor_obc','max',vb,K(mdl,'V_min_obc','300')));
ramp = op(mdl,'simulink/Discontinuities/Rate Limiter','Soft_Start',{chg},'RisingSlewLimit','0.2','FallingSlewLimit','-100','SampleTimeMode','inherited');
tag(mdl, Pr(mdl,'OBC_Current_Request','**', Mm(mdl,'CC_or_CV','min',cvpi,cc), ramp), 'I_req');
end

% =============================================================== HV circuit
function hv_battery(mdl)
E = 'fl_lib/Electrical/Electrical Elements/';
ocv = Gn(mdl,'x_series_cells','Ns', Lu(mdl,'Cell_OCV_vs_SOC','soc_bp','ocv_cell','@SOC'));
ev_s2ps(mdl,'OCV_PS',[200 1400],'V'); ev_sl(mdl,ocv,'OCV_PS/1');
ev_add(mdl,'fl_lib/Electrical/Electrical Sources/Controlled Voltage Source','Pack_OCV',[260 1400 40 40],'Orientation','down');
ev_ssc(mdl,'OCV_PS','output','Pack_OCV','vT');
ev_add(mdl,[E 'Resistor'],'Pack_R0',[340 1340 30 30],'R','R0b');
ev_add(mdl,[E 'Resistor'],'Pack_R1',[420 1340 30 30],'R','R1b');
ev_add(mdl,[E 'Capacitor'],'Pack_C1',[420 1280 30 30],'c','C1b','r','1e-4','vc_specify','on','vc_priority','High','vc','0');
ev_meas(mdl,'I','Ibat_Sensor',[520 1340],'Ibat');
ev_meas(mdl,'V','Vpack_Sensor',[600 1420],'Vpack');
ev_ssc(mdl,'Pack_OCV','p','Pack_R0','p'); ev_ssc(mdl,'Pack_R0','n','Pack_R1','p');
ev_ssc(mdl,'Pack_C1','p','Pack_R1','p'); ev_ssc(mdl,'Pack_C1','n','Pack_R1','n');
ev_ssc(mdl,'Pack_R1','n','Ibat_Sensor','p');
ev_ssc(mdl,'Vpack_Sensor','p','Ibat_Sensor','n'); ev_ssc(mdl,'Vpack_Sensor','n','Pack_OCV','n');
ev_solver(mdl,[260 1520],'Pack_OCV','n','');
cport(mdl,'HVp','Right',[700 1345]); cport(mdl,'HVn','Right',[700 1500]);
ev_ssc(mdl,'Ibat_Sensor','n','HVp','port'); ev_ssc(mdl,'Pack_OCV','n','HVn','port');
end

function junction_box(mdl)
E = 'fl_lib/Electrical/Electrical Elements/';
ev_add(mdl,'ee_lib/Switches & Breakers/Fuse','Main_Fuse',[700 1340 40 30],'I_rated','Ifuse', ...
    'I_vec','Ifuse*[1.9 2 2.5 30]','I2t','2e6');
sw(mdl,'Main_Contactor_Pos',[800 1340],'k_pos');
sw(mdl,'Precharge_Contactor',[800 1260],'k_pre');
sw(mdl,'Main_Contactor_Neg',[800 1500],'k_neg');
ev_add(mdl,[E 'Resistor'],'R_precharge',[880 1260 30 30],'R','Rpre');
ev_add(mdl,[E 'Capacitor'],'C_dclink',[960 1400 40 40],'c','Cdc','r','0.005','vc_specify','on','vc_priority','High','vc','0','Orientation','down');
ev_add(mdl,[E 'Resistor'],'R_discharge',[1040 1400 40 40],'R','5e4','Orientation','down');
ev_meas(mdl,'V','Vdc_Sensor',[1110 1400],'Vdc');
cport(mdl,'Bp','Left',[600 1345]); cport(mdl,'Bn','Left',[600 1500]);
cport(mdl,'DCp','Right',[1200 1345]); cport(mdl,'DCn','Right',[1200 1500]);
ev_ssc(mdl,'Bp','port','Main_Fuse','p'); ev_ssc(mdl,'Main_Fuse','n','Main_Contactor_Pos','p');
ev_ssc(mdl,'Main_Contactor_Pos','p','Precharge_Contactor','p'); ev_ssc(mdl,'Precharge_Contactor','n','R_precharge','p');
ev_ssc(mdl,'R_precharge','n','Main_Contactor_Pos','n'); ev_ssc(mdl,'Main_Contactor_Pos','n','C_dclink','p');
ev_ssc(mdl,'Bn','port','Main_Contactor_Neg','p'); ev_ssc(mdl,'Main_Contactor_Neg','n','C_dclink','n');
ev_ssc(mdl,'C_dclink','p','R_discharge','p'); ev_ssc(mdl,'C_dclink','n','R_discharge','n');
ev_ssc(mdl,'R_discharge','p','Vdc_Sensor','p'); ev_ssc(mdl,'R_discharge','n','Vdc_Sensor','n');
ev_ssc(mdl,'Vdc_Sensor','p','DCp','port'); ev_ssc(mdl,'Vdc_Sensor','n','DCn','port');
tag(mdl, Mm(mdl,'Vdc_floor','max', Lp(mdl,'Vdc_filter','0.005','@Vdc'), K(mdl,'Vmin_load','100')), 'Vdc_f');
end

function sw(mdl, name, pos, cmd)
ev_add(mdl,'fl_lib/Electrical/Electrical Elements/Switch',name,[pos(1) pos(2) 40 40],'R_closed','0.002','G_open','1e-7','Threshold','0.5');
c = ['Cmd_' name]; f = names('F'); ev_from(mdl,f,[pos(1)-130 pos(2)-40],cmd);
ev_s2ps(mdl,c,[pos(1)-50 pos(2)-40],'1'); ev_sl(mdl,[f '/1'],[c '/1']); ev_ssc(mdl,c,'output',name,'vT');
end

function isrc(mdl, name, pos, cmd, posNode, negNode, inject)
% controlled current source on a bus; inject = true pushes current into the bus
ev_add(mdl,'fl_lib/Electrical/Electrical Sources/Controlled Current Source',name,[pos(1) pos(2) 40 40],'Orientation','down');
c = ['Cmd_' name]; f = names('F'); ev_from(mdl,f,[pos(1)-130 pos(2)-40],cmd);
ev_s2ps(mdl,c,[pos(1)-50 pos(2)-40],'A'); ev_sl(mdl,[f '/1'],[c '/1']); ev_ssc(mdl,c,'output',name,'iT');
if inject, a = 'head'; b = 'tail'; else, a = 'tail'; b = 'head'; end
ev_ssc(mdl,name,a,posNode{1},posNode{2}); ev_ssc(mdl,name,b,negNode{1},negNode{2});
end

function traction(mdl, sen)
% traction inverter and permanent magnet motor (system level, with losses)
ev_meas(mdl,'I','Imot_Sensor',[1250 1300],'Imot');
ev_add(mdl,'ee_lib/Electromechanical/Motor & Drive (System Level)','Inverter_and_PMSM',[1360 1380 90 90], ...
    'w_t','mot_w','T_t','mot_T','Tc','0.02','eff','mot_eff','w_eff','4000','T_eff','100','Piron','300','Pbase','0', ...
    'J','mot_J','lam','1e-3');
cport(mdl,'DCp','Left',[1150 1305]); cport(mdl,'DCn','Left',[1150 1420]); cport(mdl,'Shaft','Right',[1650 1385]);
ev_ssc(mdl,'DCp','port','Imot_Sensor','p'); ev_ssc(mdl,'Imot_Sensor','n','Inverter_and_PMSM','Vp');
ev_ssc(mdl,'Inverter_and_PMSM','Vm','DCn','port');
f = names('F'); ev_from(mdl,f,[1180 1480],'T_cmd'); ev_s2ps(mdl,'Torque_Ref_PS',[1260 1480],'N*m');
ev_sl(mdl,[f '/1'],'Torque_Ref_PS/1'); ev_ssc(mdl,'Torque_Ref_PS','output','Inverter_and_PMSM','Tr');
ev_p2s(mdl,'Motor_Speed_PS',[1500 1480],'rad/s'); ev_ssc(mdl,'Inverter_and_PMSM','Omega','Motor_Speed_PS','input');
tag(mdl,'Motor_Speed_PS/1','w_raw');
w = Lp(mdl,'Speed_Sensor_Filter','0.01','@w_raw'); tag(mdl,w,'w_f'); tag(mdl, Gn(mdl,'Motor_rpm','30/pi',w), 'rpm');
M = 'fl_lib/Mechanical/';
ev_add(mdl,[M 'Rotational Elements/Mechanical Rotational Reference'],'Motor_Housing',[1360 1540 30 30]);
ev_ssc(mdl,'Inverter_and_PMSM','C','Motor_Housing','W');
ev_add(mdl,[M 'Mechanical Sensors/Ideal Torque Sensor'],'Gear_Torque_Sensor',[1520 1380 40 40]);
ev_ssc(mdl,'Inverter_and_PMSM','R','Gear_Torque_Sensor','R');
ev_ssc(mdl,'Gear_Torque_Sensor','C','Shaft','port');
ev_p2s(mdl,'Torque_PS',[1600 1340],'N*m'); ev_ssc(mdl,'Gear_Torque_Sensor','T','Torque_PS','input');
tag(mdl, Gn(mdl,'Torque_sign',num2str(sen),'Torque_PS/1'), 'T_mot');
end

function driveline(mdl, p, rot, src, shaftBlk, shaftPort) %#ok<INUSL>
% reduction gear, differential, four tyres, friction brakes and vehicle body
T = 'sdl_lib/Tires & Vehicles/'; M = 'fl_lib/Mechanical/';
ev_add(mdl,'sdl_lib/Gears/Simple Gear','Reduction_Gear',[1660 1380 50 50],'ratio','G1','rotation_direction',rot);
ev_add(mdl,'sdl_lib/Gears/Differential','Differential',[1780 1380 50 60],'cd_ratio','G2');
ev_ssc(mdl,shaftBlk,shaftPort,'Reduction_Gear','B'); ev_ssc(mdl,'Reduction_Gear','F','Differential','D');
ev_add(mdl,[M 'Rotational Elements/Mechanical Rotational Reference'],'Chassis_Ref',[1900 1800 30 30]);
ev_add(mdl,[T 'Vehicle Body'],'Vehicle_Body',[2150 1450 80 140],'mass','veh_m','x_f','veh_xf','x_r','veh_xr', ...
    'y_c','veh_h','area','veh_A','Cd','veh_Cd','n_w','2');
w = {'FL','FR','RL','RR'}; y = [1300 1450 1600 1750];
for i = 1:4
    t = ['Tyre_' w{i}];
    ev_add(mdl,[T 'Tire (Magic Formula)'],t,[1960 y(i) 70 70],'F_z1','4500','F_x1','5000','kappa1','10', ...
        'r_e','veh_rw','r_0','veh_rw','model_resistance','true','coeff','veh_Crr');
    ev_ssc(mdl,t,'H','Vehicle_Body','H');
    if i <= 2, ev_ssc(mdl,'Vehicle_Body','NF',t,'N'); else, ev_ssc(mdl,'Vehicle_Body','NR',t,'N'); end
    J = ['Wheel_Inertia_' w{i}];
    ev_add(mdl,[M 'Rotational Elements/Inertia'],J,[1860 y(i)-40 30 30],'inertia','Jw');
    ev_ssc(mdl,J,'I',t,'A');
    B = ['Brake_' w{i}];
    ev_add(mdl,[M 'Mechanical Sources/Ideal Torque Source'],B,[1860 y(i)+60 30 30]);
    ev_ssc(mdl,B,'R',t,'A'); ev_ssc(mdl,B,'C','Chassis_Ref','W');
    if i <= 2, share = '0.35'; else, share = '0.15'; end
    f = names('F'); ev_from(mdl,f,[1620 y(i)+70],'T_brake');
    f2 = names('F'); ev_from(mdl,f2,[1620 y(i)+95],'brk_sign');
    pn = ['BrakeProd_' w{i}]; ev_add(mdl,'simulink/Math Operations/Product',pn,[1710 y(i)+70 30 35]);
    gn = ['BrakeShare_' w{i}]; ev_add(mdl,'simulink/Math Operations/Gain',gn,[1760 y(i)+70 40 30],'Gain',sprintf('%s*(%d)',share,-src));
    c = ['BrakePS_' w{i}]; ev_s2ps(mdl,c,[1820 y(i)+75],'N*m');
    ev_sl(mdl,[f '/1'],[pn '/1']); ev_sl(mdl,[f2 '/1'],[pn '/2']); ev_sl(mdl,[pn '/1'],[gn '/1']);
    ev_sl(mdl,[gn '/1'],[c '/1']); ev_ssc(mdl,c,'output',B,'S');
end
ev_ssc(mdl,'Differential','S1','Tyre_FL','A'); ev_ssc(mdl,'Differential','S2','Tyre_FR','A');
% road grade, wind, speed and axle load sensors
f = names('F'); ev_from(mdl,f,[1950 1900],'grade_rad'); ev_s2ps(mdl,'Grade_PS',[2040 1900],'rad');
ev_sl(mdl,[f '/1'],'Grade_PS/1'); ev_ssc(mdl,'Grade_PS','output','Vehicle_Body','beta');
ev_add(mdl,'simulink/Sources/Constant','Wind_Speed',[1950 1950 30 30],'Value','0');
ev_s2ps(mdl,'Wind_PS',[2040 1955],'m/s'); ev_sl(mdl,'Wind_Speed/1','Wind_PS/1'); ev_ssc(mdl,'Wind_PS','output','Vehicle_Body','wind');
ev_p2s(mdl,'V_PS',[2300 1450],'m/s'); ev_ssc(mdl,'Vehicle_Body','V','V_PS','input'); tag(mdl,'V_PS/1','v_raw');
ev_p2s(mdl,'NF_PS',[2300 1550],'N'); ev_ssc(mdl,'Vehicle_Body','NF','NF_PS','input'); tag(mdl,'NF_PS/1','Fz_front');
v = Lp(mdl,'Wheel_Speed_Filter','0.01','@v_raw'); tag(mdl,v,'v_f'); tag(mdl, Gn(mdl,'to_kmh','3.6',v), 'v_kmh');
tag(mdl, op(mdl,'simulink/Math Operations/Trigonometric Function','Brake_Direction',{Gn(mdl,'brk_slope','5',v)},'Operator','tanh'), 'brk_sign');
end

function rot = driveline_direction(p, src)
% short test run to pick the gear rotation setting that drives the car forward
rot = 'sdl.enum.shaftOutputDirection.opposite';
for tries = 1:2
    m = 'ev_dirtest';
    ev_new(m, 1.5, 0.05, 'variable'); load_system('sdl_lib'); ev_vars(m,p); names('reset');
    M = 'fl_lib/Mechanical/';
    ev_add(m,[M 'Mechanical Sources/Ideal Torque Source'],'Drive',[1500 1380 40 40]);
    ev_add(m,[M 'Rotational Elements/Mechanical Rotational Reference'],'Housing',[1500 1480 30 30]);
    ev_ssc(m,'Drive','C','Housing','W');
    ev_add(m,'simulink/Sources/Constant','Tq',[1380 1385 30 30],'Value',num2str(100*src));
    ev_s2ps(m,'TqPS',[1440 1390],'N*m'); ev_sl(m,'Tq/1','TqPS/1'); ev_ssc(m,'TqPS','output','Drive','S');
    ev_add(m,'simulink/Sources/Constant','Tb0',[100 100 30 30],'Value','0'); tag(m,'Tb0/1','T_brake');
    ev_add(m,'simulink/Sources/Constant','Gr0',[100 150 30 30],'Value','0'); tag(m,'Gr0/1','grade_rad');
    driveline(m, p, rot, src, 'Drive', 'R');
    ev_add(m,'nesl_utility/Solver Configuration','Cfg',[1600 1850 40 30]); ev_ssc(m,'Cfg','port','Chassis_Ref','W');
    ev_log(m,[2450 1400],{'v_raw','Fz_front'});
    out = sim(m);
    [~,v] = ev_get(out,'v_raw'); [~,fz] = ev_get(out,'Fz_front');
    fprintf('driveline test: %s -> v = %.3f m/s after 1.5 s, front tyre normal force %.0f N\n', rot, v(end), fz(end));
    close_system(m,0);
    if v(end) > 0.05, return, end
    rot = 'sdl.enum.shaftOutputDirection.same';
end
error('driveline does not move forward');
end

% ============================================================= accessories
function hv_accessories(mdl)
r = '@ready';
pac = Pr(mdl,'AC_Power','**', Lu(mdl,'AC_Compressor_Schedule','ac_t','ac_v','@t','Flat'), r);
ptc = Pr(mdl,'PTC_Power','**', Lu(mdl,'PTC_Heater_Schedule','ptc_t','ptc_v','@t','Flat'), r);
bth = Pr(mdl,'BatThermal_Power','**','@P_bth',r);
tag(mdl, Pr(mdl,'AC_Current','*/',pac,'@Vdc_f'), 'I_ac');
tag(mdl, Pr(mdl,'PTC_Current','*/',ptc,'@Vdc_f'), 'I_ptc');
tag(mdl, Pr(mdl,'BatThermal_Current','*/',bth,'@Vdc_f'), 'I_bth');
tag(mdl, Gn(mdl,'HVacc_kW','1e-3', Su(mdl,'HVacc_Sum','+++',pac,ptc,bth)), 'P_hvacc_kW');
cport(mdl,'DCp','Left',[1100 1600]); cport(mdl,'DCn','Right',[1100 1750]);
isrc(mdl,'AC_Compressor',[1250 1650],'I_ac',{'DCp','port'},{'DCn','port'},false);
isrc(mdl,'PTC_Cabin_Heater',[1380 1650],'I_ptc',{'AC_Compressor','tail'},{'AC_Compressor','head'},false);
isrc(mdl,'Battery_Chiller_Heater',[1510 1650],'I_bth',{'PTC_Cabin_Heater','tail'},{'PTC_Cabin_Heater','head'},false);
end

function dcdc_average(mdl)
% 480 V -> 14 V isolated converter, averaged (switching version: ev_dcdc_psfb)
vf = Lp(mdl,'Vlv_Filter','0.005','@Vlv');
e = Su(mdl,'LV_Voltage_Error','+-', K(mdl,'V14','Vlv_ref'), vf);
rst = Lg(mdl,'DCDC_Off','NOT','@ready');
pi_ = op(mdl,'simulink/Continuous/PID Controller','DCDC_Voltage_PI',{e,rst},'Controller','PI','P','20','I','3000', ...
    'ExternalReset','level','LimitOutput','on','UpperSaturationLimit','Idc_max','LowerSaturationLimit','0','AntiWindupMode','clamping');
il = Pr(mdl,'LV_Output_Current','**',pi_,'@ready'); tag(mdl,il,'I_dcdc');
plv = Pr(mdl,'LV_Output_Power','**',il,vf);
pin = Su(mdl,'Input_Power','++', Gn(mdl,'by_efficiency','1/eta_dc',plv), Gn(mdl,'Standby_W','15','@ready'));
tag(mdl, Gn(mdl,'DCDC_kW','1e-3',pin), 'P_dcdc_kW');
tag(mdl, Pr(mdl,'HV_Input_Current','*/',pin,'@Vdc_f'), 'I_dchv');
cport(mdl,'DCp','Left',[1500 1600]); cport(mdl,'DCn','Right',[1500 1750]);
isrc(mdl,'DCDC_HV_Input',[1650 1650],'I_dchv',{'DCp','port'},{'DCn','port'},false);
end

function lv_system(mdl)
E = 'fl_lib/Electrical/Electrical Elements/';
ocv = Su(mdl,'OCV12','++', K(mdl,'OCV12_base','11.9'), Gn(mdl,'OCV12_slope','1.2','@SOC12'));
ev_s2ps(mdl,'OCV12_PS',[200 2200],'V'); ev_sl(mdl,ocv,'OCV12_PS/1');
ev_add(mdl,'fl_lib/Electrical/Electrical Sources/Controlled Voltage Source','Battery_12V',[260 2200 40 40],'Orientation','down');
ev_ssc(mdl,'OCV12_PS','output','Battery_12V','vT');
ev_add(mdl,[E 'Resistor'],'R0_12V',[340 2140 30 30],'R','R0_12');
ev_add(mdl,[E 'Resistor'],'R1_12V',[420 2140 30 30],'R','R1_12');
ev_add(mdl,[E 'Capacitor'],'C1_12V',[420 2080 30 30],'c','C1_12','r','1e-4','vc_specify','on','vc_priority','High','vc','0');
ev_meas(mdl,'I','I12_Sensor',[500 2140],'I12');
ev_meas(mdl,'V','Vlv_Sensor',[580 2240],'Vlv');
ev_ssc(mdl,'Battery_12V','p','R0_12V','p'); ev_ssc(mdl,'R0_12V','n','R1_12V','p');
ev_ssc(mdl,'C1_12V','p','R1_12V','p'); ev_ssc(mdl,'C1_12V','n','R1_12V','n');
ev_ssc(mdl,'R1_12V','n','I12_Sensor','p');
ev_ssc(mdl,'Vlv_Sensor','p','I12_Sensor','n'); ev_ssc(mdl,'Vlv_Sensor','n','Battery_12V','n');
ev_add(mdl,'nesl_utility/Solver Configuration','Solver_Config_LV',[260 2320 40 30]);
ev_add(mdl,[E 'Electrical Reference'],'GND_LV',[340 2320 30 30]);
ev_ssc(mdl,'GND_LV','V','Battery_12V','n'); ev_ssc(mdl,'Solver_Config_LV','port','Battery_12V','n');
isrc(mdl,'DCDC_LV_Output',[660 2240],'I_dcdc',{'I12_Sensor','n'},{'Battery_12V','n'},true);
% low voltage loads : relay (switch) + equivalent resistance
prevP = {'I12_Sensor','n'}; prevN = {'Battery_12V','n'};     % loads chain along the bus bars
L = {'Headlights',120,[700 1180]; 'Tail_and_DRL_Lamps',40,[1 1500]; 'Brake_Lamps',45,'brake_lamp'; ...
     'Infotainment_Cluster',90,[1 1500]; 'ECUs_BMS_VCU',110,[0 1500]; ...
     'Electric_Power_Steering',350,[30 45; 150 165; 300 320; 500 520; 650 660; 900 915; 1050 1065]; ...
     'Wipers',90,[800 950]; 'Coolant_Pumps',130,[1 1500]; 'Radiator_Fan',300,'fan_on'; ...
     'HVAC_Blower',180,[20 1180]; 'Horn',60,[250 252; 700 702]; 'Seats_USB_Misc',80,[100 1180]; ...
     'Brake_Vacuum_Pump',150,'brake_lamp'};
for i = 1:size(L,1)
    nm = L{i,1}; x = 760 + 100*(i-1);
    if ischar(L{i,3})
        cmd = L{i,3};
    else
        iv = L{i,3}; bp = 0; tb = 0;
        for k = 1:size(iv,1)
            if iv(k,1) == 0, tb(1) = 1; else, bp(end+1) = iv(k,1); tb(end+1) = 1; end %#ok<AGROW>
            if iv(k,2) < 1500, bp(end+1) = iv(k,2); tb(end+1) = 0; end %#ok<AGROW>
        end
        if numel(bp) == 1, bp = [0 1500]; tb = [tb tb]; end
        cmd = ['on_' nm];
        tag(mdl, Lu(mdl,['Sched_' nm],mat2str(bp),mat2str(tb),'@t','Flat'), cmd);
    end
    sw(mdl,['SW_' nm],[x 2200],cmd);
    ev_add(mdl,[E 'Resistor'],nm,[x 2300 30 40],'R',sprintf('14^2/%g',L{i,2}),'Orientation','down');
    ev_ssc(mdl,prevP{:},['SW_' nm],'p'); ev_ssc(mdl,['SW_' nm],'n',nm,'p'); ev_ssc(mdl,prevN{:},nm,'n');
    prevP = {['SW_' nm],'p'}; prevN = {nm,'n'};
end
s12 = op(mdl,'simulink/Continuous/Integrator','SOC12_Counter',{Gn(mdl,'dSOC12','-1/(3600*Q12)','@I12')},'InitialCondition','SOC12_0');
tag(mdl,s12,'SOC12'); tag(mdl, Gn(mdl,'SOC12_percent','100',s12), 'SOC12_pct');
tag(mdl, Su(mdl,'LV_Load_Current','++','@I12','@I_dcdc'), 'I_lv_load');
end

function charger(mdl)
% on-board AC charger (averaged; switching version: ev_obc_pfc_charger)
i = Pr(mdl,'OBC_Output_Current','**','@I_req','@chg_mode'); tag(mdl,i,'I_obc');
tag(mdl, Gn(mdl,'Grid_kW','1e-3/eta_obc', Pr(mdl,'OBC_Output_Power','**',i,'@Vdc_f')), 'P_grid_kW');
cport(mdl,'DCp','Left',[1630 1600]); cport(mdl,'DCn','Right',[1630 1750]);
isrc(mdl,'OnBoard_Charger_Output',[1780 1650],'I_obc',{'DCp','port'},{'DCn','port'},true);
op(mdl,'simulink/Sinks/Display','Grid_Power_kW',{'@P_grid_kW'});
end

function thermal(mdl)
% battery temperature, chiller / heater thermostat, motor temperature, fan
i2 = op(mdl,'simulink/Math Operations/Math Function','I_squared',{'@Ibat'},'Operator','square');
q = Gn(mdl,'Joule_Heat','R0b+R1b',i2);
chill = op(mdl,'simulink/Discontinuities/Relay','Chiller_Thermostat',{'@T_bat'},'OnSwitchValue','35','OffSwitchValue','33','OnOutputValue','1','OffOutputValue','0');
heat = op(mdl,'simulink/Discontinuities/Relay','Heater_Thermostat',{Gn(mdl,'neg_T','-1','@T_bat')},'OnSwitchValue','-15','OffSwitchValue','-18','OnOutputValue','1','OffOutputValue','0');
tag(mdl, Su(mdl,'BatThermal_Elec_W','++', Gn(mdl,'Chiller_W','Qchill/COP',chill), Gn(mdl,'Heater_W','Qheat',heat)), 'P_bth');
amb = Gn(mdl,'UA_ambient','UAb', Su(mdl,'T_amb_diff','+-', K(mdl,'T_ambient','Tamb'), '@T_bat'));
net = Su(mdl,'Battery_Net_Heat','++-+', q, amb, Pr(mdl,'Cooling_W','***',Gn(mdl,'Qc','Qchill',chill),'@ready',K(mdl,'one_c','1')), Gn(mdl,'Qh','Qheat',heat));
tag(mdl, In(mdl,'Battery_Temperature', Gn(mdl,'by_Cth_bat','1/Cth_bat',net), 'Tbat0'), 'T_bat');
pe = Pr(mdl,'Motor_Elec_Power','**','@Vdc_f','@Imot');
pm = Pr(mdl,'Motor_Mech_Power','**','@T_mot','@w_f');
tag(mdl, Gn(mdl,'Motor_kW','1e-3',pe), 'P_mot_kW');
loss = op(mdl,'simulink/Math Operations/Abs','Motor_Losses',{Su(mdl,'Elec_minus_Mech','+-',pe,pm)});
mt = op(mdl,'simulink/Continuous/Integrator','Motor_Temperature',{},'InitialCondition','42');
cool = Gn(mdl,'Motor_UA','120', Su(mdl,'T_mot_diff','+-', mt, K(mdl,'T_coolant','40')));
ev_sl(mdl, Gn(mdl,'by_Cth_mot','1/3e4', Su(mdl,'Motor_Net_Heat','+-',loss,cool)), 'Motor_Temperature/1');
tag(mdl,mt,'T_motor');
fm = op(mdl,'simulink/Discontinuities/Relay','Fan_Thermostat',{mt},'OnSwitchValue','52','OffSwitchValue','48','OnOutputValue','1','OffOutputValue','0');
tag(mdl, Pr(mdl,'Fan_Command','**', Lg(mdl,'Fan_Request','OR',fm,chill), '@ready'), 'fan_on');
end

function dashboard_calc(mdl)
pb = Pr(mdl,'Battery_Power','**','@Vpack','@Ibat'); tag(mdl, Gn(mdl,'Batt_kW','1e-3',pb), 'P_batt_kW');
nchg = Lg(mdl,'Driving_Phase','NOT','@chg_mode');
net = In(mdl,'Energy_Drive', Gn(mdl,'J_to_kWh_1','1/3.6e6', Pr(mdl,'Drive_Power','**',pb,nchg)), '0'); tag(mdl,net,'E_net');
reg = Mm(mdl,'Charging_part','max', Pr(mdl,'Neg_Power','**', Gn(mdl,'minus_one','-1',pb), nchg), K(mdl,'zero_reg','0'));
tag(mdl, In(mdl,'Energy_Regen', Gn(mdl,'J_to_kWh_2','1/3.6e6',reg), '0'), 'E_regen');
tag(mdl, In(mdl,'Energy_Charge', Gn(mdl,'J_to_kWh_3','1/3.6e6', Pr(mdl,'Charge_Power','**','@Vdc_f','@I_obc')), '0'), 'E_chg');
tag(mdl, In(mdl,'Energy_HVacc', Gn(mdl,'kW_to_kWh_1','1/3600','@P_hvacc_kW'), '0'), 'E_acc');
tag(mdl, In(mdl,'Energy_DCDC', Gn(mdl,'kW_to_kWh_2','1/3600','@P_dcdc_kW'), '0'), 'E_lv');
d = In(mdl,'Odometer_km', Gn(mdl,'ms_to_kms','1e-3', op(mdl,'simulink/Math Operations/Abs','Abs_vf',{'@v_f'})), '0'); tag(mdl,d,'dist_km');
whk = Pr(mdl,'Wh_per_km','*/', Gn(mdl,'kWh_to_Wh','1000',net), Mm(mdl,'dist_floor','max',d,K(mdl,'d_min','0.05'))); tag(mdl,whk,'whkm');
use = op(mdl,'simulink/Signal Routing/Switch','Use_Measured',{ ...
    Mm(mdl,'whk_floor','max',whk,K(mdl,'whk_min','80')), Cmp(mdl,'Enough_distance','>','0.5',d), K(mdl,'whk_default','150')}, ...
    'Criteria','u2 > Threshold','Threshold','0.5');
tag(mdl, Pr(mdl,'Remaining_Range','**/', Gn(mdl,'usable_Wh','0.95*Epack*1000','@SOC'), K(mdl,'one_r','1'), use), 'range_km');
end

function dashboard_displays(mdl)
d = {'v_kmh','Speed_km_h'; 'SOC_pct','Battery_SOC_percent'; 'range_km','Range_km'; 'whkm','Consumption_Wh_km'; ...
     'dist_km','Distance_km'; 'Vlv','LV_Bus_Volts'; 'T_bat','Battery_Temp_C'; 'fault','BMS_Fault_Code'};
for i = 1:size(d,1)
    f = names('F'); ev_from(mdl,f,[1800 110+60*(i-1)],d{i,1});
    ev_add(mdl,'simulink/Sinks/Display',d{i,2},[1900 100+60*(i-1) 100 35]); ev_sl(mdl,[f '/1'],[d{i,2} '/1']);
end
end

% ================================================================== report
function msg = report(out, p, rot)
g = @(s) ev_get(out,s);
[t,v] = g('v_kmh'); [tr,vr] = g('v_ref'); vr = interp1(uq(tr),vr(uqi(tr)),t,'linear','extrap');
k = t > 1 & t < 1180;
rmse = sqrt(trapz(t(k),(v(k)-vr(k)).^2)/(t(find(k,1,'last'))-t(find(k,1))));
at = @(s,tt) atime(out,s,tt);
[ti,ib] = g('Ibat'); [~,vdc] = g('Vdc'); %#ok<ASGLU>
[~,pm] = g('P_mot_kW'); [~,vlv] = g('Vlv'); [tl,~] = g('Vlv');
[~,tbat] = g('T_bat'); [~,tmot] = g('T_motor'); [~,flt] = g('fault'); [~,fz] = g('Fz_front');
msg = sprintf(['gear setting %s | speed tracking rms error %.2f km/h, max speed %.1f km/h | distance %.2f km | ' ...
    'drive energy %.2f kWh = %.0f Wh/km (regen recovered %.2f kWh, HV accessories %.2f kWh, DC-DC %.2f kWh) | ' ...
    'SOC %.1f %% -> %.1f %% after drive -> %.1f %% after charging (+%.2f kWh) | peak motor power %.0f kW, min %.0f kW | ' ...
    'precharge peak current %.1f A, DC link %.0f V at 0.6 s | LV bus %.2f to %.2f V (t>2 s), 12 V SOC %.1f -> %.1f %% | ' ...
    'max battery %.1f degC, max motor %.1f degC | fault code max %d | front tyre load at start %.0f N | ' ...
    '12 V load current %.0f A at 10 s, %.0f A at 40 s (steering on), %.0f A at 850 s'], ...
    strrep(rot,'sdl.enum.shaftOutputDirection.',''), rmse, max(v), at('dist_km',p.Tstop), ...
    at('E_net',1190), 1000*at('E_net',1190)/at('dist_km',1190), at('E_regen',1190), at('E_acc',1190), at('E_lv',1190), ...
    100*p.SOC0, at('SOC_pct',1190), at('SOC_pct',p.Tstop), at('E_chg',p.Tstop), max(pm), min(pm), ...
    max(ib(ti<0.6)), at('Vdc',0.6), min(vlv(tl>2)), max(vlv(tl>2)), 70, at('SOC12_pct',p.Tstop), ...
    max(tbat), max(tmot), round(max(flt)), fz(min(numel(fz),50)), ...
    at('I12',10)+at('I_dcdc',10), at('I12',40)+at('I_dcdc',40), at('I12',850)+at('I_dcdc',850));
end

function y = uq(t), [y,~] = unique(t); end
function i = uqi(t), [~,i] = unique(t); end
function y = atime(out, s, tt)
[t,x] = ev_get(out,s); [t,i] = unique(t); x = x(i);
y = interp1(t, x, min(tt,t(end)));
end
