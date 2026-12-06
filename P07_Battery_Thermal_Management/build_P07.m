function build_P07(list)
%BUILD_P07 Liquid thermal management of a 480 V / 150 Ah traction battery
%  4 modules (thermal masses) on cold plates in series with the coolant flow,
%  pump, radiator + fan, chiller, PTC heater and temperature-based derating.
%  hot_nocooling : 40 degC day, hard driving + fast charge, cooling disabled
%  hot_liquid    : same duty with the thermal management controller active
%  cold_heating  : -10 degC cold start with PTC coolant heating
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here,'..','common'));
cd(here)
res = fullfile(here,'results'); if ~isfolder(res), mkdir(res); end
logFile = fullfile(res,'build_log.txt');
if nargin < 1
    list = {'hot_nocooling','hot_liquid','cold_heating'};
    if isfile(logFile), delete(logFile); end
end
for i = 1:numel(list)
    ev_run(['btms_' list{i}], @() one(list{i},res), logFile);
end
disp('BUILD_P07 DONE')
end

function msg = one(kind, res)
mdl = ['btms_' kind];
p.Mmod = 90; p.cp = 1000; p.Rpack = 0.12;
p.rt_T = [-20 -10 0 10 25 45 70]; p.rt_f = [2.6 2.0 1.5 1.2 1.0 0.9 0.9];
p.R_plate = 0.015; p.R_air = 0.2;
p.Mc = 0.5; p.cpc = 3400; p.Mres = 4; p.mdot_max = 0.2;
p.UA0 = 40; p.UAfan = 160; p.Qchill = 3000; p.Qptc = 4000;
p.der_T = [-30 -10 0 10 45 55 60 80]; p.der_k = [0.3 0.45 0.7 1 1 0.5 0.1 0.1];
pat = [200 80 250 50 150 120];
p.t_I = [0:60:1140 1200 1500 3000]; p.v_I = [repmat(pat,1,3) pat(1:2) 0 150 0];
p.Tstop = 3600;
switch kind
    case 'hot_nocooling', p.T0 = 38; p.Tamb = 40; p.enable = 0;
    case 'hot_liquid',    p.T0 = 38; p.Tamb = 40; p.enable = 1;
    case 'cold_heating',  p.T0 = -10; p.Tamb = -10; p.enable = 1;
end
p.T0K = p.T0 + 273.15; p.TambK = p.Tamb + 273.15;
ev_new(mdl, p.Tstop, 2, 'variable');
ev_vars(mdl, p);
network(mdl);
control(mdl);
T = {'T1','T2','T3','T4'};
panels = {'Ipack', T, {'Tc_in','Tc_out'}, 'mdot', {'fan','chiller','heater'}, 'derate'};
ev_scope(mdl,'Scope_Thermal',[1850 80],panels);
ev_log(mdl,[1750 420],[T {'Ipack','Tc_in','Tc_out','mdot','fan','chiller','heater','derate','E_aux'}],1);
ev_title(mdl,[600 20],sprintf('Battery thermal management : %s',kind));
ev_finish(mdl,res);
out = sim(mdl);
[t,T1] = ev_get(out,'T1'); [~,T4] = ev_get(out,'T4'); [~,E] = ev_get(out,'E_aux'); [~,d] = ev_get(out,'derate');
msg = sprintf('start %g degC | max T1=%.1f, T4=%.1f degC | spread max %.1f K | end T4=%.1f degC | thermal system energy %.2f kWh | min derate factor %.2f', ...
    p.T0, max(T1), max(T4), max(abs(T4-T1)), T4(end), E(end), min(d));
ev_plot(out,panels,fullfile(res,[mdl '_response.png']),mdl,[0 t(end)]);
close_system(mdl,0);
end

% ------------------------------------------------------ thermal circuit
function network(mdl)
TE = 'fl_lib/Thermal/Thermal Elements/';
HS = 'fl_lib/Thermal/Thermal Sources/Controlled Heat Flow Rate Source';
TS = 'fl_lib/Thermal/Thermal Sensors/Temperature Sensor';
ev_add(mdl,[TE 'Thermal Reference'],'Zero_Kelvin',[120 900 30 30]);
ev_add(mdl,'fl_lib/Thermal/Thermal Sources/Temperature Source','Ambient_Air',[220 880 40 40],'temperature','TambK');
ev_add(mdl,'nesl_utility/Solver Configuration','Solver_Config',[40 900 40 30]);
ev_ssc(mdl,'Solver_Config','port','Zero_Kelvin','H');
% pack current (demand x temperature derating) and R(T)
ev_add(mdl,'simulink/Sources/Clock','Time',[30 40 25 25]);
ev_add(mdl,'simulink/Lookup Tables/1-D Lookup Table','Current_Demand',[80 35 55 35], ...
    'BreakpointsForDimension1','t_I','Table','v_I','InterpMethod','Flat','ExtrapMethod','Clip');
ev_from(mdl,'F_der',[80 90],'derate');
ev_add(mdl,'simulink/Math Operations/Product','Derated_Current',[170 40 30 40]);
ev_goto(mdl,'G_I',[230 52],'Ipack');
ev_sl(mdl,'Time/1','Current_Demand/1'); ev_sl(mdl,'Current_Demand/1','Derated_Current/1');
ev_sl(mdl,'F_der/1','Derated_Current/2'); ev_sl(mdl,'Derated_Current/1','G_I/1');
for k = 1:4
    s = num2str(k); x = 350 + 330*(k-1);
    % battery module: Joule heat, thermal mass, leak to air
    ev_from(mdl,['F_I' s],[x-40 100],'Ipack');
    ev_add(mdl,'simulink/Math Operations/Math Function',['I2_' s],[x+30 95 30 30],'Operator','square');
    ev_from(mdl,['F_T' s],[x-40 150],['T' s]);
    ev_add(mdl,'simulink/Lookup Tables/1-D Lookup Table',['R_of_T' s],[x+30 145 50 35], ...
        'BreakpointsForDimension1','rt_T','Table','rt_f','ExtrapMethod','Clip');
    ev_add(mdl,'simulink/Math Operations/Product',['Joule' s],[x+110 110 30 40]);
    ev_add(mdl,'simulink/Math Operations/Gain',['Quarter' s],[x+160 117 60 30],'Gain','Rpack/4');
    ev_s2ps(mdl,['Qm_PS' s],[x+240 123],'W');
    ev_sl(mdl,['F_I' s '/1'],['I2_' s '/1']); ev_sl(mdl,['F_T' s '/1'],['R_of_T' s '/1']);
    ev_sl(mdl,['I2_' s '/1'],['Joule' s '/1']); ev_sl(mdl,['R_of_T' s '/1'],['Joule' s '/2']);
    ev_sl(mdl,['Joule' s '/1'],['Quarter' s '/1']); ev_sl(mdl,['Quarter' s '/1'],['Qm_PS' s '/1']);
    ev_add(mdl,HS,['Q_module' s],[x 260 40 40]);
    ev_add(mdl,[TE 'Thermal Mass'],['Module' s],[x+90 220 40 40],'mass','Mmod','sp_heat','cp', ...
        'T_specify','on','T_priority','High','T','T0K');
    ev_add(mdl,[TE 'Thermal Resistance'],['R_air' s],[x+180 250 40 40],'resistance','R_air');
    ev_add(mdl,[TE 'Thermal Resistance'],['Cold_Plate' s],[x+90 340 40 40],'resistance','R_plate','Orientation','down');
    ev_ssc(mdl,['Qm_PS' s],'output',['Q_module' s],'S');
    ev_ssc(mdl,['Q_module' s],'A','Zero_Kelvin','H'); ev_ssc(mdl,['Q_module' s],'B',['Module' s],'M');
    ev_ssc(mdl,['R_air' s],'A',['Module' s],'M'); ev_ssc(mdl,['R_air' s],'B','Ambient_Air','A');
    ev_ssc(mdl,['Cold_Plate' s],'A',['Module' s],'M');
    ev_add(mdl,TS,['TS' s],[x+180 160 40 40]);
    ev_ssc(mdl,['TS' s],'A',['Module' s],'M'); ev_ssc(mdl,['TS' s],'B','Zero_Kelvin','H');
    temp_out(mdl,['TS' s],[x+235 175],['T' s],s);
    % coolant segment under the module
    ev_add(mdl,[TE 'Thermal Mass'],['Coolant' s],[x+90 440 40 40],'mass','Mc','sp_heat','cpc', ...
        'T_specify','on','T_priority','High','T','T0K');
    ev_ssc(mdl,['Cold_Plate' s],'B',['Coolant' s],'M');
    ev_add(mdl,TS,['TCS' s],[x+180 440 40 40]);
    ev_ssc(mdl,['TCS' s],'A',['Coolant' s],'M'); ev_ssc(mdl,['TCS' s],'B','Zero_Kelvin','H');
    temp_out(mdl,['TCS' s],[x+235 455],['Tc' s],['c' s]);
    % advection : mdot*cp*(T_upstream - T_segment)
    if k == 1, up = 'Tc_in'; else, up = ['Tc' num2str(k-1)]; end
    ev_from(mdl,['F_up' s],[x-60 530],up); ev_from(mdl,['F_own' s],[x-60 570],['Tc' s]);
    ev_from(mdl,['F_md' s],[x-60 610],'mdot');
    ev_add(mdl,'simulink/Math Operations/Sum',['dTc' s],[x+30 545 25 25],'Inputs','+-');
    ev_add(mdl,'simulink/Math Operations/Product',['Adv' s],[x+80 560 30 40]);
    ev_add(mdl,'simulink/Math Operations/Gain',['cp_' s],[x+130 565 45 30],'Gain','cpc');
    ev_s2ps(mdl,['Qa_PS' s],[x+200 571],'W');
    ev_sl(mdl,['F_up' s '/1'],['dTc' s '/1']); ev_sl(mdl,['F_own' s '/1'],['dTc' s '/2']);
    ev_sl(mdl,['dTc' s '/1'],['Adv' s '/1']); ev_sl(mdl,['F_md' s '/1'],['Adv' s '/2']);
    ev_sl(mdl,['Adv' s '/1'],['cp_' s '/1']); ev_sl(mdl,['cp_' s '/1'],['Qa_PS' s '/1']);
    ev_add(mdl,HS,['Q_flow' s],[x 460 40 40]);
    ev_ssc(mdl,['Qa_PS' s],'output',['Q_flow' s],'S');
    ev_ssc(mdl,['Q_flow' s],'A','Zero_Kelvin','H'); ev_ssc(mdl,['Q_flow' s],'B',['Coolant' s],'M');
end
% reservoir with radiator, chiller and PTC heater
ev_add(mdl,[TE 'Thermal Mass'],'Reservoir',[620 880 40 40],'mass','Mres','sp_heat','cpc', ...
    'T_specify','on','T_priority','High','T','T0K');
ev_add(mdl,TS,'TS_res',[720 880 40 40]);
ev_ssc(mdl,'TS_res','A','Reservoir','M'); ev_ssc(mdl,'TS_res','B','Zero_Kelvin','H');
temp_out(mdl,'TS_res',[780 895],'Tc_in','res');
ev_from(mdl,'F_out',[60 740],'Tc4'); ev_goto(mdl,'G_out',[140 740],'Tc_out'); ev_sl(mdl,'F_out/1','G_out/1');
% return flow
ev_from(mdl,'F_r4',[260 700],'Tc4'); ev_from(mdl,'F_rin',[260 735],'Tc_in'); ev_from(mdl,'F_rmd',[260 770],'mdot');
ev_add(mdl,'simulink/Math Operations/Sum','dT_return',[350 710 25 25],'Inputs','+-');
ev_add(mdl,'simulink/Math Operations/Product','Return_Flow',[400 720 30 40]);
ev_add(mdl,'simulink/Math Operations/Gain','cp_ret',[450 725 45 30],'Gain','cpc');
ev_sl(mdl,'F_r4/1','dT_return/1'); ev_sl(mdl,'F_rin/1','dT_return/2'); ev_sl(mdl,'dT_return/1','Return_Flow/1');
ev_sl(mdl,'F_rmd/1','Return_Flow/2'); ev_sl(mdl,'Return_Flow/1','cp_ret/1');
% radiator  Q = (UA0 + UAfan*fan) * (Tres - Tamb), only when it rejects heat
ev_from(mdl,'F_res',[260 810],'Tc_in'); ev_from(mdl,'F_fan',[260 845],'fan'); ev_from(mdl,'F_en',[260 880],'pump_on');
ev_add(mdl,'simulink/Math Operations/Bias','minus_Tamb',[340 807 60 28],'Bias','-Tamb');
ev_add(mdl,'simulink/Discontinuities/Saturation','Only_Reject',[420 807 35 28],'UpperLimit','200','LowerLimit','0');
ev_add(mdl,'simulink/Math Operations/Gain','Fan_UA',[340 843 60 28],'Gain','UAfan');
ev_add(mdl,'simulink/Math Operations/Bias','Base_UA',[420 843 50 28],'Bias','UA0');
ev_add(mdl,'simulink/Math Operations/Product','Q_radiator',[500 820 30 60],'Inputs','3');
ev_sl(mdl,'F_res/1','minus_Tamb/1'); ev_sl(mdl,'minus_Tamb/1','Only_Reject/1');
ev_sl(mdl,'F_fan/1','Fan_UA/1'); ev_sl(mdl,'Fan_UA/1','Base_UA/1');
ev_sl(mdl,'Only_Reject/1','Q_radiator/1'); ev_sl(mdl,'Base_UA/1','Q_radiator/2'); ev_sl(mdl,'F_en/1','Q_radiator/3');
ev_from(mdl,'F_chl',[260 940],'chiller'); ev_add(mdl,'simulink/Math Operations/Gain','Q_chiller',[340 937 60 28],'Gain','Qchill');
ev_from(mdl,'F_htr',[260 975],'heater'); ev_add(mdl,'simulink/Math Operations/Gain','Q_heater',[340 972 60 28],'Gain','Qptc');
ev_sl(mdl,'F_chl/1','Q_chiller/1'); ev_sl(mdl,'F_htr/1','Q_heater/1');
ev_add(mdl,'simulink/Math Operations/Sum','Reservoir_Heat',[560 760 30 80],'Inputs','+--+');
ev_sl(mdl,'cp_ret/1','Reservoir_Heat/1'); ev_sl(mdl,'Q_radiator/1','Reservoir_Heat/2');
ev_sl(mdl,'Q_chiller/1','Reservoir_Heat/3'); ev_sl(mdl,'Q_heater/1','Reservoir_Heat/4');
ev_s2ps(mdl,'Qres_PS',[620 790],'W'); ev_sl(mdl,'Reservoir_Heat/1','Qres_PS/1');
ev_add(mdl,HS,'Q_reservoir',[520 900 40 40]);
ev_ssc(mdl,'Qres_PS','output','Q_reservoir','S');
ev_ssc(mdl,'Q_reservoir','A','Zero_Kelvin','H'); ev_ssc(mdl,'Q_reservoir','B','Reservoir','M');
end

function temp_out(mdl, sensor, pos, tag, id)
ev_p2s(mdl,['PS_T' id],pos,'K');
ev_ssc(mdl,sensor,'T',['PS_T' id],'input');
ev_add(mdl,'simulink/Math Operations/Bias',['degC_' id],[pos(1)+30 pos(2)-5 55 28],'Bias','-273.15');
ev_goto(mdl,['G_T' id],[pos(1)+30 pos(2)-35],tag);
ev_sl(mdl,['PS_T' id '/1'],['degC_' id '/1']); ev_sl(mdl,['degC_' id '/1'],['G_T' id '/1']);
end

% ------------------------------------------------------------ controller
function control(mdl)
y = 1080;
RL = 'simulink/Discontinuities/Relay';
ev_add(mdl,'simulink/Signal Routing/Mux','T_Mux',[200 y 5 120],'Inputs','4');
for k = 1:4
    ev_from(mdl,sprintf('Fc_T%d',k),[100 y+30*(k-1)+5],sprintf('T%d',k));
    ev_sl(mdl,sprintf('Fc_T%d/1',k),sprintf('T_Mux/%d',k));
end
ev_add(mdl,'simulink/Math Operations/MinMax','T_max',[260 y+10 35 30],'Function','max','Inputs','1');
ev_add(mdl,'simulink/Math Operations/MinMax','T_min',[260 y+70 35 30],'Function','min','Inputs','1');
ev_sl(mdl,'T_Mux/1','T_max/1'); ev_sl(mdl,'T_Mux/1','T_min/1');
ev_add(mdl,'simulink/Sources/Constant','Cooling_Enable',[260 y+150 40 25],'Value','enable');
% fan, chiller and heater thermostats with hysteresis
ev_add(mdl,RL,'Fan_Thermostat',[380 y 40 35],'OnSwitchValue','35','OffSwitchValue','32','OnOutputValue','1','OffOutputValue','0');
ev_add(mdl,RL,'Chiller_Thermostat',[380 y+60 40 35],'OnSwitchValue','37','OffSwitchValue','33','OnOutputValue','1','OffOutputValue','0');
ev_add(mdl,'simulink/Math Operations/Gain','Neg_Tmin',[330 y+122 30 28],'Gain','-1');
ev_add(mdl,RL,'Heater_Thermostat',[380 y+118 40 35],'OnSwitchValue','-10','OffSwitchValue','-15','OnOutputValue','1','OffOutputValue','0');
ev_sl(mdl,'T_max/1','Fan_Thermostat/1'); ev_sl(mdl,'T_max/1','Chiller_Thermostat/1');
ev_sl(mdl,'T_min/1','Neg_Tmin/1'); ev_sl(mdl,'Neg_Tmin/1','Heater_Thermostat/1');
names = {'Fan','Chiller','Heater'}; tag = {'fan','chiller','heater'};
src = {'Fan_Thermostat/1','Chiller_Thermostat/1','Heater_Thermostat/1'};
for i = 1:3
    ev_add(mdl,'simulink/Math Operations/Product',[names{i} '_Cmd'],[480 y+60*(i-1) 30 35]);
    ev_goto(mdl,['G_' tag{i}],[540 y+60*(i-1)+8],tag{i});
    ev_sl(mdl,src{i},[names{i} '_Cmd/1']); ev_sl(mdl,'Cooling_Enable/1',[names{i} '_Cmd/2']);
    ev_sl(mdl,[names{i} '_Cmd/1'],['G_' tag{i} '/1']);
end
% pump : proportional above 25 degC, minimum flow while heating
ev_add(mdl,'simulink/Math Operations/Bias','Above_25',[380 y+200 55 28],'Bias','-25');
ev_add(mdl,'simulink/Math Operations/Gain','Pump_P',[460 y+200 40 28],'Gain','1/12');
ev_add(mdl,'simulink/Discontinuities/Saturation','Pump_Sat',[520 y+200 35 28],'UpperLimit','1','LowerLimit','0');
ev_from(mdl,'F_h2',[460 y+250],'heater');
ev_add(mdl,'simulink/Math Operations/MinMax','Pump_Max',[580 y+205 35 45],'Function','max','Inputs','2');
ev_add(mdl,'simulink/Math Operations/Product','Pump_Cmd',[640 y+200 30 40]);
ev_add(mdl,'simulink/Math Operations/Gain','mdot_scale',[690 y+205 70 30],'Gain','mdot_max');
ev_add(mdl,'simulink/Continuous/Transfer Fcn','Pump_Lag',[790 y+202 60 36],'Numerator','[1]','Denominator','[5 1]');
ev_goto(mdl,'G_mdot',[880 y+210],'mdot');
ev_sl(mdl,'T_max/1','Above_25/1'); ev_sl(mdl,'Above_25/1','Pump_P/1'); ev_sl(mdl,'Pump_P/1','Pump_Sat/1');
ev_sl(mdl,'Pump_Sat/1','Pump_Max/1'); ev_sl(mdl,'F_h2/1','Pump_Max/2'); ev_sl(mdl,'Pump_Max/1','Pump_Cmd/1');
ev_sl(mdl,'Cooling_Enable/1','Pump_Cmd/2'); ev_sl(mdl,'Pump_Cmd/1','mdot_scale/1');
ev_sl(mdl,'mdot_scale/1','Pump_Lag/1'); ev_sl(mdl,'Pump_Lag/1','G_mdot/1');
ev_add(mdl,'simulink/Sources/Constant','Pump_Valve',[690 y+260 40 25],'Value','enable');
ev_goto(mdl,'G_pon',[760 y+262],'pump_on'); ev_sl(mdl,'Pump_Valve/1','G_pon/1');
% current derating from the hottest / coldest module
ev_add(mdl,'simulink/Lookup Tables/1-D Lookup Table','Derate_Hot',[380 y+310 50 35], ...
    'BreakpointsForDimension1','der_T','Table','der_k','ExtrapMethod','Clip');
ev_add(mdl,'simulink/Lookup Tables/1-D Lookup Table','Derate_Cold',[380 y+370 50 35], ...
    'BreakpointsForDimension1','der_T','Table','der_k','ExtrapMethod','Clip');
ev_add(mdl,'simulink/Math Operations/MinMax','Derate_Min',[480 y+330 35 55],'Function','min','Inputs','2');
ev_add(mdl,'simulink/Continuous/State-Space','Derate_Lag',[550 y+340 60 36],'A','-0.5','B','0.5','C','1','D','0','InitialCondition','1');
ev_goto(mdl,'G_der',[640 y+348],'derate');
ev_sl(mdl,'T_max/1','Derate_Hot/1'); ev_sl(mdl,'T_min/1','Derate_Cold/1');
ev_sl(mdl,'Derate_Hot/1','Derate_Min/1'); ev_sl(mdl,'Derate_Cold/1','Derate_Min/2');
ev_sl(mdl,'Derate_Min/1','Derate_Lag/1'); ev_sl(mdl,'Derate_Lag/1','G_der/1');
% electrical energy used by the thermal system (kWh)
ev_from(mdl,'Fe_md',[900 y+300],'mdot'); ev_from(mdl,'Fe_fan',[900 y+335],'fan');
ev_from(mdl,'Fe_chl',[900 y+370],'chiller'); ev_from(mdl,'Fe_htr',[900 y+405],'heater');
ev_add(mdl,'simulink/Math Operations/Gain','P_pump',[980 y+297 60 28],'Gain','120/mdot_max');
ev_add(mdl,'simulink/Math Operations/Gain','P_fan',[980 y+332 60 28],'Gain','300');
ev_add(mdl,'simulink/Math Operations/Gain','P_chiller',[980 y+367 60 28],'Gain','Qchill/2.5');
ev_add(mdl,'simulink/Math Operations/Gain','P_ptc',[980 y+402 60 28],'Gain','Qptc');
ev_add(mdl,'simulink/Math Operations/Sum','P_aux',[1080 y+320 30 100],'Inputs','++++');
ev_add(mdl,'simulink/Continuous/Integrator','Energy',[1140 y+350 35 35]);
ev_add(mdl,'simulink/Math Operations/Gain','J_to_kWh',[1200 y+353 70 28],'Gain','1/3.6e6');
ev_goto(mdl,'G_E',[1300 y+357],'E_aux');
ev_sl(mdl,'Fe_md/1','P_pump/1'); ev_sl(mdl,'Fe_fan/1','P_fan/1'); ev_sl(mdl,'Fe_chl/1','P_chiller/1'); ev_sl(mdl,'Fe_htr/1','P_ptc/1');
ev_sl(mdl,'P_pump/1','P_aux/1'); ev_sl(mdl,'P_fan/1','P_aux/2'); ev_sl(mdl,'P_chiller/1','P_aux/3'); ev_sl(mdl,'P_ptc/1','P_aux/4');
ev_sl(mdl,'P_aux/1','Energy/1'); ev_sl(mdl,'Energy/1','J_to_kWh/1'); ev_sl(mdl,'J_to_kWh/1','G_E/1');
end
