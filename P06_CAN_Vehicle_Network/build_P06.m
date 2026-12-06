function build_P06
%BUILD_P06 Four electronic control units talking over CAN
%  BMS (ID 0x100), Motor Controller (ID 0x200), Vehicle Control Unit (ID 0x300)
%  and Dashboard.  Signals are scaled to integers, packed into 8-byte frames
%  with Vehicle Network Toolbox CAN Pack / Unpack blocks.  Every frame carries
%  an alive counter; the BMS goes silent from 45 to 50 s to show limp-home.
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here,'..','common'));
cd(here)
res = fullfile(here,'results'); if ~isfolder(res), mkdir(res); end
logFile = fullfile(res,'build_log.txt');
if isfile(logFile), delete(logFile); end
ev_run('can_vehicle_network', @() one(res), logFile);
disp('BUILD_P06 DONE')
end

function msg = one(res)
mdl = 'can_vehicle_network';
p.Ts = 0.01; p.Tstop = 100;
p.m = 1500; p.G = 9; p.rw = 0.3; p.F0 = 160; p.Faero = 0.42; p.Fbrk = 5000;
p.Pmax = 80e3; p.Tpk = 250; p.Tregen = 150; p.Paux = 1000; p.Qah = 150; p.Rpk = 0.08; p.eta = 0.92;
p.t_acc = [0 2 20 30 38 60 75 90]; p.v_acc = [0 0.45 0.2 0 0.6 0.3 0 0];
p.t_brk = [0 30 38 75 90]; p.v_brk = [0 0.35 0 0.45 0.2];
p.t_bms = [0 45 50]; p.v_bms = [1 0 1];
load_system('canlib');
ev_new(mdl, p.Tstop, p.Ts);
ev_vars(mdl, p);
driver(mdl);
plant(mdl);
bms_ecu(mdl);
mc_ecu(mdl);
vcu_ecu(mdl);
dashboard(mdl);
panels = {'speed_kmh',{'T_cmd','T_motor'},'SOC',{'Vpack','Ipack'},'state',{'bms_timeout','bms_tx'}};
ev_scope(mdl,'Scope_Vehicle',[1500 80],panels);
ev_log(mdl,[1500 420],{'speed_kmh','T_cmd','T_motor','SOC','Vpack','Ipack','state','bms_timeout','bms_tx','d_speed','d_soc','d_power'},1);
ev_title(mdl,[600 20],'CAN vehicle network : BMS - Motor Controller - VCU - Dashboard');
ev_finish(mdl,res);
out = sim(mdl);
[t,v] = ev_get(out,'speed_kmh'); [~,soc] = ev_get(out,'SOC'); [~,st] = ev_get(out,'state');
[~,dv] = ev_get(out,'d_speed'); [~,to] = ev_get(out,'bms_timeout'); [~,I] = ev_get(out,'Ipack');
k = find(to > 0.5 & t > 40, 1);
msg = sprintf(['max speed %.1f km/h | SOC %.2f -> %.2f %% | dashboard speed error max %.2f km/h | ' ...
    'BMS timeout detected at %.2f s (BMS silent from 45 s) -> limp state %d | regen current min %.0f A'], ...
    max(v), soc(1), soc(end), max(abs(v(t>1)-dv(t>1))), t(k), max(st(t>45 & t<50)), min(I));
ev_plot(out,panels,fullfile(res,[mdl '_response.png']),mdl,[0 p.Tstop]);
close_system(mdl,0);
end

% ------------------------------------------------------------ driver, plant
function driver(mdl)
ev_add(mdl,'simulink/Sources/Clock','Time',[30 60 25 25]);
LUT = 'simulink/Lookup Tables/1-D Lookup Table';
names = {'Accel_Pedal','t_acc','v_acc','acc'; 'Brake_Pedal','t_brk','v_brk','brake'; 'BMS_Power_OK','t_bms','v_bms','bms_tx'};
for i = 1:3
    y = 40 + 60*(i-1);
    ev_add(mdl,LUT,names{i,1},[100 y 55 35],'BreakpointsForDimension1',names{i,2},'Table',names{i,3},'InterpMethod','Flat','ExtrapMethod','Clip');
    ev_sl(mdl,'Time/1',[names{i,1} '/1']);
    ev_goto(mdl,['G_' names{i,4}],[190 y+8],names{i,4}); ev_sl(mdl,[names{i,1} '/1'],['G_' names{i,4} '/1']);
end
end

function sys = subsys(mdl, name, pos, in, out)
sys = [mdl '/' name];
add_block('built-in/Subsystem',sys,'Position',[pos(1) pos(2) pos(1)+pos(3) pos(2)+pos(4)]);
for k = 1:numel(in)
    add_block('built-in/Inport',[sys '/' in{k}],'Position',[30 60+70*(k-1) 60 74+70*(k-1)]);
end
for k = 1:numel(out)
    add_block('built-in/Outport',[sys '/' out{k}],'Position',[1100 60+70*(k-1) 1130 74+70*(k-1)]);
end
end

function feed(mdl, name, tags, y)
for k = 1:numel(tags)
    ev_from(mdl,['F_' name '_' tags{k}],[330 y+26*(k-1)],tags{k});
    ev_sl(mdl,['F_' name '_' tags{k} '/1'],sprintf('%s/%d',name,k));
end
end

function emit(mdl, name, tags, y)
for k = 1:numel(tags)
    ev_goto(mdl,['G_' name '_' tags{k}],[800 y+26*(k-1)],tags{k});
    ev_sl(mdl,sprintf('%s/%d',name,k),['G_' name '_' tags{k} '/1']);
end
end

function plant(mdl)
in = {'T_motor_cmd','brake'}; out = {'speed_kmh','rpm','SOC','Vpack','Ipack','Tcell','T_motor','Tmot_temp'};
sys = subsys(mdl,'Vehicle_Plant',[450 40 160 200],in,out);
feed(mdl,'Vehicle_Plant',{'T_rx','brake'},60);
emit(mdl,'Vehicle_Plant',out,40);
G = 'simulink/Math Operations/Gain'; S = 'simulink/Math Operations/Sum';
P = 'simulink/Math Operations/Product'; DI = 'simulink/Discrete/Discrete-Time Integrator';
C = 'simulink/Sources/Constant'; SAT = 'simulink/Discontinuities/Saturation';
DF = 'simulink/Discrete/Discrete Transfer Fcn'; MF = 'simulink/Math Operations/Math Function';
% motor torque response (50 ms)
ev_add(sys,DF,'Motor_Lag',[120 40 70 40],'Numerator','[Ts/(0.05+Ts)]','Denominator','[1 -0.05/(0.05+Ts)]','SampleTime','Ts');
ev_sl(sys,'T_motor_cmd/1','Motor_Lag/1'); ev_sl(sys,'Motor_Lag/1','T_motor/1');
% longitudinal dynamics
ev_add(sys,G,'Wheel_Force',[220 45 60 30],'Gain','G/rw');
ev_add(sys,MF,'v_sq',[220 200 30 30],'Operator','square');
ev_add(sys,G,'Aero',[270 200 50 30],'Gain','Faero');
ev_add(sys,'simulink/Math Operations/Bias','Rolling',[340 200 50 30],'Bias','F0');
ev_add(sys,'simulink/Math Operations/Sign','Moving',[220 250 30 30]);
ev_add(sys,P,'Resist',[420 210 30 35]);
ev_add(sys,G,'Friction_Brake',[120 110 60 30],'Gain','Fbrk');
ev_add(sys,P,'Brake_Force',[420 110 30 35]);
ev_add(sys,S,'Net_Force',[500 60 25 70],'Inputs','+--');
ev_add(sys,G,'inv_mass',[550 80 50 30],'Gain','1/m');
ev_add(sys,DI,'Velocity',[630 75 40 40],'SampleTime','Ts','LimitOutput','on','UpperSaturationLimit','60','LowerSaturationLimit','0');
ev_add(sys,G,'to_kmh',[720 40 40 28],'Gain','3.6');
ev_add(sys,G,'to_rpm',[720 90 70 28],'Gain','G/rw*30/pi');
ev_sl(sys,'Motor_Lag/1','Wheel_Force/1'); ev_sl(sys,'Velocity/1','v_sq/1'); ev_sl(sys,'v_sq/1','Aero/1');
ev_sl(sys,'Aero/1','Rolling/1'); ev_sl(sys,'Velocity/1','Moving/1'); ev_sl(sys,'Rolling/1','Resist/1'); ev_sl(sys,'Moving/1','Resist/2');
ev_sl(sys,'brake/1','Friction_Brake/1'); ev_sl(sys,'Friction_Brake/1','Brake_Force/1'); ev_sl(sys,'Moving/1','Brake_Force/2');
ev_sl(sys,'Wheel_Force/1','Net_Force/1'); ev_sl(sys,'Resist/1','Net_Force/2'); ev_sl(sys,'Brake_Force/1','Net_Force/3');
ev_sl(sys,'Net_Force/1','inv_mass/1'); ev_sl(sys,'inv_mass/1','Velocity/1');
ev_sl(sys,'Velocity/1','to_kmh/1'); ev_sl(sys,'Velocity/1','to_rpm/1');
ev_sl(sys,'to_kmh/1','speed_kmh/1'); ev_sl(sys,'to_rpm/1','rpm/1');
% battery : power -> current -> SOC, voltage, temperature
ev_add(sys,G,'rpm_to_w',[220 330 50 30],'Gain','pi/30');
ev_add(sys,P,'P_mech',[300 330 30 35]);
ev_add(sys,SAT,'Motoring',[370 310 35 28],'UpperLimit','inf','LowerLimit','0');
ev_add(sys,SAT,'Regen',[370 355 35 28],'UpperLimit','0','LowerLimit','-inf');
ev_add(sys,G,'div_eta',[430 310 50 28],'Gain','1/eta'); ev_add(sys,G,'mul_eta',[430 355 50 28],'Gain','eta');
ev_add(sys,C,'Aux',[430 400 40 22],'Value','Paux');
ev_add(sys,S,'P_batt',[520 330 25 60],'Inputs','+++');
ev_add(sys,P,'I_batt',[580 340 30 40],'Inputs','*/');
ev_add(sys,'simulink/Discrete/Unit Delay','V_prev',[580 420 35 28],'SampleTime','Ts','InitialCondition','480');
ev_add(sys,G,'dSOC',[650 345 90 28],'Gain','-100/(3600*Qah)');
ev_add(sys,DI,'SOC_Int',[770 340 40 40],'SampleTime','Ts','InitialCondition','80');
ev_add(sys,G,'OCV_slope',[850 340 60 28],'Gain','0.672');
ev_add(sys,'simulink/Math Operations/Bias','OCV_base',[930 340 50 28],'Bias','446.4');
ev_add(sys,G,'IR',[650 420 40 28],'Gain','Rpk');
ev_add(sys,S,'V_term',[1000 360 25 25],'Inputs','+-');
ev_sl(sys,'to_rpm/1','rpm_to_w/1'); ev_sl(sys,'rpm_to_w/1','P_mech/1'); ev_sl(sys,'Motor_Lag/1','P_mech/2');
ev_sl(sys,'P_mech/1','Motoring/1'); ev_sl(sys,'P_mech/1','Regen/1'); ev_sl(sys,'Motoring/1','div_eta/1'); ev_sl(sys,'Regen/1','mul_eta/1');
ev_sl(sys,'div_eta/1','P_batt/1'); ev_sl(sys,'mul_eta/1','P_batt/2'); ev_sl(sys,'Aux/1','P_batt/3');
ev_sl(sys,'P_batt/1','I_batt/1'); ev_sl(sys,'V_prev/1','I_batt/2'); ev_sl(sys,'I_batt/1','dSOC/1'); ev_sl(sys,'dSOC/1','SOC_Int/1');
ev_sl(sys,'SOC_Int/1','OCV_slope/1'); ev_sl(sys,'OCV_slope/1','OCV_base/1'); ev_sl(sys,'I_batt/1','IR/1');
ev_sl(sys,'OCV_base/1','V_term/1'); ev_sl(sys,'IR/1','V_term/2'); ev_sl(sys,'V_term/1','V_prev/1');
ev_sl(sys,'SOC_Int/1','SOC/1'); ev_sl(sys,'V_term/1','Vpack/1'); ev_sl(sys,'I_batt/1','Ipack/1');
% temperatures (first-order)
ev_add(sys,MF,'I_sq',[650 480 30 30],'Operator','square');
ev_add(sys,G,'Cell_heat',[700 480 60 28],'Gain','0.0006');
ev_add(sys,DF,'Cell_Therm',[800 475 80 40],'Numerator','[Ts/(60+Ts)]','Denominator','[1 -60/(60+Ts)]','SampleTime','Ts');
ev_add(sys,'simulink/Math Operations/Bias','Cell_amb',[910 480 50 28],'Bias','30');
ev_add(sys,'simulink/Math Operations/Abs','T_abs',[650 540 30 28]);
ev_add(sys,G,'Mot_heat',[700 540 60 28],'Gain','0.3');
ev_add(sys,DF,'Mot_Therm',[800 535 80 40],'Numerator','[Ts/(40+Ts)]','Denominator','[1 -40/(40+Ts)]','SampleTime','Ts');
ev_add(sys,'simulink/Math Operations/Bias','Mot_amb',[910 540 50 28],'Bias','35');
ev_sl(sys,'I_batt/1','I_sq/1'); ev_sl(sys,'I_sq/1','Cell_heat/1'); ev_sl(sys,'Cell_heat/1','Cell_Therm/1');
ev_sl(sys,'Cell_Therm/1','Cell_amb/1'); ev_sl(sys,'Cell_amb/1','Tcell/1');
ev_sl(sys,'Motor_Lag/1','T_abs/1'); ev_sl(sys,'T_abs/1','Mot_heat/1'); ev_sl(sys,'Mot_heat/1','Mot_Therm/1');
ev_sl(sys,'Mot_Therm/1','Mot_amb/1'); ev_sl(sys,'Mot_amb/1','Tmot_temp/1');
end

% ------------------------------------------------------------ CAN framing
function packer(sys, id, sigs, aliveEnable)
% sigs : n-by-4 cell {inport name, resolution, offset, number of bytes (1 or 2)}
G = 'simulink/Math Operations/Gain'; S = 'simulink/Math Operations/Sum';
n = size(sigs,1);
ev_add(sys,'simulink/Signal Routing/Mux','Frame_Bytes',[700 40 5 480],'Inputs','8');
byte = 0;
for k = 1:n
    s = num2str(k); y = 40 + 80*(k-1); nb = sigs{k,4};
    ev_add(sys,'simulink/Math Operations/Bias',['Off' s],[110 y 60 28],'Bias',num2str(-sigs{k,3},10));
    ev_add(sys,G,['Res' s],[190 y 50 28],'Gain',num2str(1/sigs{k,2},10));
    ev_add(sys,'simulink/Math Operations/Rounding Function',['Rnd' s],[260 y 40 28],'Operator','round');
    ev_add(sys,'simulink/Discontinuities/Saturation',['Sat' s],[320 y 35 28],'UpperLimit',num2str(256^nb-1),'LowerLimit','0');
    ev_sl(sys,[sigs{k,1} '/1'],['Off' s '/1']); ev_sl(sys,['Off' s '/1'],['Res' s '/1']);
    ev_sl(sys,['Res' s '/1'],['Rnd' s '/1']); ev_sl(sys,['Rnd' s '/1'],['Sat' s '/1']);
    if nb == 2
        ev_add(sys,G,['Div' s],[380 y 50 28],'Gain','1/256');
        ev_add(sys,'simulink/Math Operations/Rounding Function',['Hi' s],[450 y 40 28],'Operator','floor');
        ev_add(sys,G,['Mul' s],[520 y+35 40 28],'Gain','256');
        ev_add(sys,S,['Lo' s],[600 y+30 20 20],'Inputs','+-');
        ev_sl(sys,['Sat' s '/1'],['Div' s '/1']); ev_sl(sys,['Div' s '/1'],['Hi' s '/1']);
        ev_sl(sys,['Hi' s '/1'],['Mul' s '/1']); ev_sl(sys,['Sat' s '/1'],['Lo' s '/1']); ev_sl(sys,['Mul' s '/1'],['Lo' s '/2']);
        ev_sl(sys,['Hi' s '/1'],sprintf('Frame_Bytes/%d',byte+1)); ev_sl(sys,['Lo' s '/1'],sprintf('Frame_Bytes/%d',byte+2));
    else
        ev_sl(sys,['Sat' s '/1'],sprintf('Frame_Bytes/%d',byte+1));
    end
    byte = byte + nb;
end
for b = byte+1:7
    ev_add(sys,'simulink/Sources/Constant',sprintf('Pad%d',b),[640 40+60*(b-1) 25 20],'Value','0','SampleTime','Ts');
    ev_sl(sys,sprintf('Pad%d/1',b),sprintf('Frame_Bytes/%d',b));
end
% alive counter in byte 8 (stops counting when the ECU is silent)
ev_add(sys,'simulink/Discrete/Unit Delay','Count_Mem',[420 560 35 28],'SampleTime','Ts');
ev_add(sys,S,'Count_Up',[480 560 20 20],'Inputs','++');
ev_add(sys,'simulink/Math Operations/Math Function','Count_Mod',[530 552 35 35],'Operator','mod');
ev_add(sys,'simulink/Sources/Constant','C256',[480 610 30 20],'Value','256','SampleTime','Ts');
if isempty(aliveEnable)
    ev_add(sys,'simulink/Sources/Constant','Step1',[420 610 30 20],'Value','1','SampleTime','Ts'); en = 'Step1/1';
else
    en = [aliveEnable '/1'];
end
ev_sl(sys,'Count_Mem/1','Count_Up/1'); ev_sl(sys,en,'Count_Up/2'); ev_sl(sys,'Count_Up/1','Count_Mod/1');
ev_sl(sys,'C256/1','Count_Mod/2'); ev_sl(sys,'Count_Mod/1','Count_Mem/1'); ev_sl(sys,'Count_Mod/1','Frame_Bytes/8');
ev_add(sys,'simulink/Signal Attributes/Data Type Conversion','to_uint8',[750 260 55 30],'OutDataTypeStr','uint8');
ev_add(sys,'canlib/CAN Pack','CAN_Pack',[850 245 120 60],'MsgIdentifier',num2str(id),'MsgLength','8','MsgName',sprintf('MSG_%03X',id));
ev_sl(sys,'Frame_Bytes/1','to_uint8/1'); ev_sl(sys,'to_uint8/1','CAN_Pack/1');
end

function unpacker(sys, prefix, port, id, sigs, y0)
% decodes frame PORT into signals  <prefix>_k  and an alive-timeout flag <prefix>_to
G = 'simulink/Math Operations/Gain'; S = 'simulink/Math Operations/Sum';
UD = 'simulink/Discrete/Unit Delay';
ev_add(sys,'canlib/CAN Unpack',[prefix '_Unpack'],[110 y0 120 60],'MsgIdentifier',num2str(id),'MsgLength','8','MsgName',sprintf('MSG_%03X',id));
ev_add(sys,'simulink/Signal Attributes/Data Type Conversion',[prefix '_dbl'],[260 y0+15 55 30],'OutDataTypeStr','double');
ev_add(sys,'simulink/Signal Routing/Demux',[prefix '_Bytes'],[340 y0-20 5 240],'Outputs','8');
ev_sl(sys,[port '/1'],[prefix '_Unpack/1']); ev_sl(sys,[prefix '_Unpack/1'],[prefix '_dbl/1']); ev_sl(sys,[prefix '_dbl/1'],[prefix '_Bytes/1']);
n = size(sigs,1); used = false(1,8); used(8) = true; byte = 0;
for k = 1:n
    s = [prefix num2str(k)]; y = y0 - 20 + 55*(k-1); nb = sigs{k,3};
    ev_add(sys,G,['R' s],[470 y+3 55 24],'Gain',num2str(sigs{k,1},10));
    ev_add(sys,'simulink/Math Operations/Bias',['B' s],[550 y+3 60 24],'Bias',num2str(sigs{k,2},10));
    if nb == 2
        ev_add(sys,G,['H' s],[370 y 40 24],'Gain','256');
        ev_add(sys,S,['W' s],[430 y+5 20 20],'Inputs','++');
        ev_sl(sys,sprintf('%s_Bytes/%d',prefix,byte+1),['H' s '/1']); ev_sl(sys,['H' s '/1'],['W' s '/1']);
        ev_sl(sys,sprintf('%s_Bytes/%d',prefix,byte+2),['W' s '/2']); ev_sl(sys,['W' s '/1'],['R' s '/1']);
    else
        ev_sl(sys,sprintf('%s_Bytes/%d',prefix,byte+1),['R' s '/1']);
    end
    ev_sl(sys,['R' s '/1'],['B' s '/1']);
    used(byte+1:byte+nb) = true; byte = byte + nb;
end
for b = find(~used)
    nm = sprintf('%s_T%d',prefix,b);
    ev_add(sys,'simulink/Sinks/Terminator',nm,[370 y0-20+30*(b-1) 15 15]);
    ev_sl(sys,sprintf('%s_Bytes/%d',prefix,b),[nm '/1']);
end
% timeout : alive counter unchanged for more than 100 ms
y = y0 + 230;
ev_add(sys,UD,[prefix '_Prev'],[370 y 35 28],'SampleTime','Ts');
ev_add(sys,'simulink/Logic and Bit Operations/Relational Operator',[prefix '_Same'],[430 y 35 30],'Operator','==');
ev_add(sys,'simulink/Signal Attributes/Data Type Conversion',[prefix '_SameN'],[490 y 55 28],'OutDataTypeStr','double');
ev_add(sys,S,[prefix '_Inc'],[570 y+5 20 20],'Inputs','++');
ev_add(sys,'simulink/Sources/Constant',[prefix '_One'],[520 y+45 25 20],'Value','1','SampleTime','Ts');
ev_add(sys,'simulink/Math Operations/Product',[prefix '_Age'],[620 y 30 30]);
ev_add(sys,UD,[prefix '_AgeMem'],[620 y+45 35 28],'SampleTime','Ts');
ev_add(sys,'simulink/Logic and Bit Operations/Compare To Constant',[prefix '_Late'],[690 y 60 30],'relop','>','const','10');
ev_add(sys,'simulink/Signal Attributes/Data Type Conversion',[prefix '_Flag'],[780 y 55 28],'OutDataTypeStr','double');
ev_sl(sys,[prefix '_Bytes/8'],[prefix '_Prev/1']); ev_sl(sys,[prefix '_Bytes/8'],[prefix '_Same/1']); ev_sl(sys,[prefix '_Prev/1'],[prefix '_Same/2']);
ev_sl(sys,[prefix '_Same/1'],[prefix '_SameN/1']); ev_sl(sys,[prefix '_AgeMem/1'],[prefix '_Inc/1']); ev_sl(sys,[prefix '_One/1'],[prefix '_Inc/2']);
ev_sl(sys,[prefix '_Inc/1'],[prefix '_Age/1']); ev_sl(sys,[prefix '_SameN/1'],[prefix '_Age/2']);
ev_sl(sys,[prefix '_Age/1'],[prefix '_AgeMem/1']); ev_sl(sys,[prefix '_Age/1'],[prefix '_Late/1']); ev_sl(sys,[prefix '_Late/1'],[prefix '_Flag/1']);
end

% ------------------------------------------------------------------- ECUs
function bms_ecu(mdl)
sys = subsys(mdl,'BMS_ECU',[450 290 160 120],{'SOC','Vpack','Ipack','Tcell','bms_tx'},{'CAN_0x100'});
set_param([sys '/CAN_0x100'],'Position',[1100 268 1130 282]);
feed(mdl,'BMS_ECU',{'SOC','Vpack','Ipack','Tcell','bms_tx'},290);
packer(sys,256,{'SOC',0.01,0,2; 'Vpack',0.1,0,2; 'Ipack',0.1,-1000,2; 'Tcell',1,-40,1},'bms_tx');
ev_sl(sys,'CAN_Pack/1','CAN_0x100/1');
end

function mc_ecu(mdl)
sys = subsys(mdl,'Motor_Controller_ECU',[450 460 160 100],{'rpm','T_motor','Tmot_temp','CAN_0x300'},{'CAN_0x200','T_rx'});
set_param([sys '/CAN_0x200'],'Position',[1100 268 1130 282]);
set_param([sys '/T_rx'],'Position',[1100 760 1130 774]);
tags = {'rpm','T_motor','Tmot_temp'};
for k = 1:3
    ev_from(mdl,['F_MC_' tags{k}],[330 460+26*(k-1)],tags{k});
    ev_sl(mdl,['F_MC_' tags{k} '/1'],sprintf('Motor_Controller_ECU/%d',k));
end
ev_goto(mdl,'G_Trx',[800 530],'T_rx'); ev_sl(mdl,'Motor_Controller_ECU/2','G_Trx/1');
packer(sys,512,{'rpm',1,0,2; 'T_motor',0.1,-1000,2; 'Tmot_temp',1,-40,1},'');
ev_sl(sys,'CAN_Pack/1','CAN_0x200/1');
unpacker(sys,'cmd','CAN_0x300',768,{0.1,-1000,2; 1,0,1},660);
ev_sl(sys,'Bcmd1/1','T_rx/1');
ev_add(sys,'simulink/Sinks/Terminator','Tm_state',[650 720 15 15]); ev_sl(sys,'Bcmd2/1','Tm_state/1');
ev_add(sys,'simulink/Sinks/Terminator','Tm_flag',[870 895 15 15]); ev_sl(sys,'cmd_Flag/1','Tm_flag/1');
end

function vcu_ecu(mdl)
sys = subsys(mdl,'Vehicle_Control_Unit',[450 620 160 130],{'CAN_0x100','CAN_0x200','acc','brake'},{'CAN_0x300','T_cmd','state','bms_timeout'});
set_param([sys '/CAN_0x300'],'Position',[1100 1268 1130 1282]);
set_param([sys '/T_cmd'],'Position',[1100 960 1130 974]);
set_param([sys '/state'],'Position',[1100 1080 1130 1094]);
set_param([sys '/bms_timeout'],'Position',[1100 330 1130 344]);
ev_sl(mdl,'BMS_ECU/1','Vehicle_Control_Unit/1'); ev_sl(mdl,'Motor_Controller_ECU/1','Vehicle_Control_Unit/2');
ev_sl(mdl,'Vehicle_Control_Unit/1','Motor_Controller_ECU/4');
ev_from(mdl,'F_VCU_acc',[330 700],'acc'); ev_from(mdl,'F_VCU_brk',[330 726],'brake');
ev_sl(mdl,'F_VCU_acc/1','Vehicle_Control_Unit/3'); ev_sl(mdl,'F_VCU_brk/1','Vehicle_Control_Unit/4');
tags = {'T_cmd','state','bms_timeout'};
for k = 1:3
    ev_goto(mdl,['G_VCU_' tags{k}],[800 650+26*(k-1)],tags{k});
    ev_sl(mdl,sprintf('Vehicle_Control_Unit/%d',k+1),['G_VCU_' tags{k} '/1']);
end
unpacker(sys,'bms','CAN_0x100',256,{0.01,0,2; 0.1,0,2; 0.1,-1000,2; 1,-40,1},120);
unpacker(sys,'mc','CAN_0x200',512,{1,0,2; 0.1,-1000,2; 1,-40,1},520);
for nm = {'Bbms2','Bbms3','Bmc2','Bmc3'}
    ev_add(sys,'simulink/Sinks/Terminator',['Tx_' nm{1}],[650 ypos(nm{1}) 15 15]); ev_sl(sys,[nm{1} '/1'],['Tx_' nm{1} '/1']);
end
ev_sl(sys,'bms_Flag/1','bms_timeout/1');
G = 'simulink/Math Operations/Gain'; P = 'simulink/Math Operations/Product';
C = 'simulink/Sources/Constant'; SW = 'simulink/Signal Routing/Switch';
MM = 'simulink/Math Operations/MinMax'; CMP = 'simulink/Logic and Bit Operations/Compare To Constant';
CONV = 'simulink/Signal Attributes/Data Type Conversion'; S = 'simulink/Math Operations/Sum';
% available motor torque = min(peak torque, power limit / speed)
ev_add(sys,G,'w_mot',[110 900 50 28],'Gain','pi/30');
ev_add(sys,'simulink/Discontinuities/Saturation','w_floor',[190 900 35 28],'UpperLimit','inf','LowerLimit','1');
ev_add(sys,C,'P_max',[190 860 40 22],'Value','Pmax','SampleTime','Ts');
ev_add(sys,P,'T_power',[260 870 30 40],'Inputs','*/');
ev_add(sys,C,'T_peak',[260 930 40 22],'Value','Tpk','SampleTime','Ts');
ev_add(sys,MM,'T_avail',[330 890 35 45],'Function','min','Inputs','2');
ev_add(sys,P,'T_drive',[410 900 30 40]);
ev_sl(sys,'Bmc1/1','w_mot/1'); ev_sl(sys,'w_mot/1','w_floor/1'); ev_sl(sys,'P_max/1','T_power/1'); ev_sl(sys,'w_floor/1','T_power/2');
ev_sl(sys,'T_power/1','T_avail/1'); ev_sl(sys,'T_peak/1','T_avail/2'); ev_sl(sys,'acc/1','T_drive/1'); ev_sl(sys,'T_avail/1','T_drive/2');
% derating from BMS data : low SOC or hot cells halve the torque
ev_add(sys,CMP,'Low_SOC',[260 990 60 28],'relop','<','const','15');
ev_add(sys,CMP,'Hot_Cells',[260 1035 60 28],'relop','>','const','50');
ev_add(sys,'simulink/Logic and Bit Operations/Logical Operator','Derate',[350 1005 30 45],'Operator','OR');
ev_add(sys,C,'Half',[350 1070 25 20],'Value','0.5','SampleTime','Ts'); ev_add(sys,C,'Full',[350 960 25 20],'Value','1','SampleTime','Ts');
ev_add(sys,SW,'Derate_Gain',[420 990 30 70],'Criteria','u2 ~= 0');
ev_add(sys,P,'T_limited',[480 920 30 40]);
ev_sl(sys,'Bbms1/1','Low_SOC/1'); ev_sl(sys,'Bbms4/1','Hot_Cells/1'); ev_sl(sys,'Low_SOC/1','Derate/1'); ev_sl(sys,'Hot_Cells/1','Derate/2');
ev_sl(sys,'Half/1','Derate_Gain/1'); ev_sl(sys,'Derate/1','Derate_Gain/2'); ev_sl(sys,'Full/1','Derate_Gain/3');
ev_sl(sys,'T_drive/1','T_limited/1'); ev_sl(sys,'Derate_Gain/1','T_limited/2');
% regenerative braking, blocked when the battery is nearly full or vehicle slow
ev_add(sys,G,'Regen_Torque',[260 1120 60 28],'Gain','-Tregen');
ev_add(sys,CMP,'Can_Charge',[260 1165 60 28],'relop','<','const','95');
ev_add(sys,CMP,'Rolling',[260 1210 60 28],'relop','>','const','300');
ev_add(sys,CONV,'Chg_n',[340 1165 55 28],'OutDataTypeStr','double'); ev_add(sys,CONV,'Roll_n',[340 1210 55 28],'OutDataTypeStr','double');
ev_add(sys,P,'T_regen',[430 1130 30 60],'Inputs','3');
ev_sl(sys,'brake/1','Regen_Torque/1'); ev_sl(sys,'Bbms1/1','Can_Charge/1'); ev_sl(sys,'Bmc1/1','Rolling/1');
ev_sl(sys,'Can_Charge/1','Chg_n/1'); ev_sl(sys,'Rolling/1','Roll_n/1');
ev_sl(sys,'Regen_Torque/1','T_regen/1'); ev_sl(sys,'Chg_n/1','T_regen/2'); ev_sl(sys,'Roll_n/1','T_regen/3');
ev_add(sys,CMP,'Braking',[480 1220 60 28],'relop','>','const','0.02');
ev_sl(sys,'brake/1','Braking/1');
ev_add(sys,SW,'Drive_or_Regen',[570 940 30 80],'Criteria','u2 ~= 0');
ev_sl(sys,'T_regen/1','Drive_or_Regen/1'); ev_sl(sys,'Braking/1','Drive_or_Regen/2'); ev_sl(sys,'T_limited/1','Drive_or_Regen/3');
% limp-home on loss of communication
ev_add(sys,'simulink/Logic and Bit Operations/Logical Operator','Comm_Lost',[650 1050 30 45],'Operator','OR');
ev_sl(sys,'bms_Flag/1','Comm_Lost/1'); ev_sl(sys,'mc_Flag/1','Comm_Lost/2');
ev_add(sys,'simulink/Discontinuities/Saturation','Limp_Limit',[650 990 35 30],'UpperLimit','40','LowerLimit','0');
ev_add(sys,SW,'Limp_Switch',[750 940 30 80],'Criteria','u2 ~= 0');
ev_sl(sys,'Drive_or_Regen/1','Limp_Limit/1'); ev_sl(sys,'Limp_Limit/1','Limp_Switch/1');
ev_sl(sys,'Comm_Lost/1','Limp_Switch/2'); ev_sl(sys,'Drive_or_Regen/1','Limp_Switch/3'); ev_sl(sys,'Limp_Switch/1','T_cmd/1');
% drive state : 1 drive, 2 regen, 3 limp
ev_add(sys,CONV,'Brk_n',[750 1100 55 28],'OutDataTypeStr','double');
ev_add(sys,'simulink/Math Operations/Bias','State_DR',[830 1100 50 28],'Bias','1');
ev_add(sys,C,'Limp_State',[830 1060 25 20],'Value','3','SampleTime','Ts');
ev_add(sys,SW,'State_Switch',[920 1055 30 80],'Criteria','u2 ~= 0');
ev_sl(sys,'Braking/1','Brk_n/1'); ev_sl(sys,'Brk_n/1','State_DR/1');
ev_sl(sys,'Limp_State/1','State_Switch/1'); ev_sl(sys,'Comm_Lost/1','State_Switch/2'); ev_sl(sys,'State_DR/1','State_Switch/3');
ev_sl(sys,'State_Switch/1','state/1');
% transmit command frame 0x300
add_block('built-in/Subsystem',[sys '/VCU_Tx'],'Position',[980 1240 1060 1310]);
tx = [sys '/VCU_Tx'];
add_block('built-in/Inport',[tx '/T'],'Position',[30 60 60 74]);
add_block('built-in/Inport',[tx '/st'],'Position',[30 140 60 154]);
add_block('built-in/Outport',[tx '/msg'],'Position',[1000 268 1030 282]);
packer(tx,768,{'T',0.1,-1000,2; 'st',1,0,1},'');
ev_sl(tx,'CAN_Pack/1','msg/1');
ev_sl(sys,'Limp_Switch/1','VCU_Tx/1'); ev_sl(sys,'State_Switch/1','VCU_Tx/2'); ev_sl(sys,'VCU_Tx/1','CAN_0x300/1');
end

function y = ypos(nm)
switch nm
    case 'Bbms2', y = 160; case 'Bbms3', y = 215; case 'Bmc2', y = 560; otherwise, y = 615;
end
end

function dashboard(mdl)
sys = subsys(mdl,'Dashboard_ECU',[450 800 160 90],{'CAN_0x100','CAN_0x200'},{'d_speed','d_soc','d_power'});
ev_sl(mdl,'BMS_ECU/1','Dashboard_ECU/1'); ev_sl(mdl,'Motor_Controller_ECU/1','Dashboard_ECU/2');
tags = {'d_speed','d_soc','d_power'};
for k = 1:3
    ev_goto(mdl,['G_D_' tags{k}],[800 805+30*(k-1)],tags{k});
    ev_sl(mdl,sprintf('Dashboard_ECU/%d',k),['G_D_' tags{k} '/1']);
    ev_from(mdl,['F_Disp_' tags{k}],[900 805+45*(k-1)],tags{k});
    ev_add(mdl,'simulink/Sinks/Display',['Display_' tags{k}],[980 800+45*(k-1) 90 30]);
    ev_sl(mdl,['F_Disp_' tags{k} '/1'],['Display_' tags{k} '/1']);
end
unpacker(sys,'bms','CAN_0x100',256,{0.01,0,2; 0.1,0,2; 0.1,-1000,2; 1,-40,1},120);
unpacker(sys,'mc','CAN_0x200',512,{1,0,2; 0.1,-1000,2; 1,-40,1},520);
ev_add(sys,'simulink/Math Operations/Gain','kmh',[700 520 80 28],'Gain','rw*pi/30*3.6/G');
ev_add(sys,'simulink/Math Operations/Product','P_calc',[700 180 30 40]);
ev_add(sys,'simulink/Math Operations/Gain','to_kW',[770 185 50 28],'Gain','1e-3');
ev_sl(sys,'Bmc1/1','kmh/1'); ev_sl(sys,'kmh/1','d_speed/1'); ev_sl(sys,'Bbms1/1','d_soc/1');
ev_sl(sys,'Bbms2/1','P_calc/1'); ev_sl(sys,'Bbms3/1','P_calc/2'); ev_sl(sys,'P_calc/1','to_kW/1'); ev_sl(sys,'to_kW/1','d_power/1');
n = 0;
for nm = {'Bbms4/1','Bmc2/1','Bmc3/1','bms_Flag/1','mc_Flag/1'}
    n = n+1; t = sprintf('Td%d',n);
    ev_add(sys,'simulink/Sinks/Terminator',t,[900 560+30*n 15 15]); ev_sl(sys,nm{1},[t '/1']);
end
end
