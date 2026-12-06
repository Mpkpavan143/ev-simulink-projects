function build_P03(list)
%BUILD_P03 Speed control methods of a 7.5 kW, 400 V, 50 Hz, 4-pole induction motor
%  stator_voltage   : variable voltage, fixed frequency (fan load)
%  vf_open          : open-loop V/f control
%  vf_closed        : closed-loop V/f with slip regulation
%  rotor_resistance : wound-rotor machine, external rotor resistance steps
%  foc              : indirect field oriented (vector) control
%  dtc              : direct torque control
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here,'..','common'));
cd(here)
res = fullfile(here,'results'); if ~isfolder(res), mkdir(res); end
logFile = fullfile(res,'build_log.txt');
if nargin < 1      % full build starts a fresh log; partial rebuilds append to it
    list = {'stator_voltage','vf_open','vf_closed','rotor_resistance','foc','dtc'};
    if isfile(logFile), delete(logFile); end
end
[src, sen] = ev_signs();
for i = 1:numel(list)
    ev_run(['im_' list{i}], @() one(list{i},res,src,sen), logFile);
end
disp('BUILD_P03 DONE')
end

function p = motor_data()
p.Vll = 400; p.fn = 50; p.pp = 2; p.Prated = 7500;
p.Rs = 0.7384; p.Lls = 0.003045; p.Rr = 0.7402; p.Llr = 0.003045; p.Lm = 0.1241;
p.Lr = p.Lm + p.Llr; p.Jm = 0.1;
p.Vdc = 600; p.fsw = 5000; p.Ts = 5e-6;
p.Vpk = p.Vll*sqrt(2)/sqrt(3);          % rated phase peak voltage
p.Vboost = 10;
end

function msg = one(method, res, src, sen)
mdl = ['im_' method];
p = motor_data();
p.kfan = 0; p.TL_t = [0 1]; p.TL_v = [0 0];
switch method
    case 'stator_voltage'
        p.Tstop = 2.4; p.kfan = 45/150^2;
        p.va_t = [0 0.5 1.3 1.35 1.85 1.9 2.4]; p.va_v = [0.15 1 1 0.7 0.7 0.5 0.5];
    case 'vf_open'
        p.Tstop = 2.4;
        p.f_t = [0 0.8 1.2 1.8 2.4]; p.f_v = [1 25 25 50 50];
        p.TL_t = [0 1.99 2.0 2.4]; p.TL_v = [5 5 30 30];
    case 'vf_closed'
        p.Tstop = 2.6;
        p.n_t = [0 0.8 1.3 1.6 2.6]; p.n_v = [0 700 700 1200 1200];
        p.TL_t = [0 1.99 2.0 2.6]; p.TL_v = [5 5 30 30];
        p.Kp = 0.35; p.Ki = 3; p.wslip_max = 2*pi*4;
    case 'rotor_resistance'
        p.Tstop = 4.0; p.Ts = 5e-5;
        p.Re_t = [0 1.599 1.6 2.399 2.4 3.199 3.2 4]; p.Re_v = [8 8 4 4 1.5 1.5 0.01 0.01];
        p.TL_t = [0 0.2 0.8 4]; p.TL_v = [0 0 30 30];
    case {'foc','dtc'}
        p.Tstop = 2.6;
        p.n_t = [0 0.4 0.9 1.5 1.9 2.6]; p.n_v = [0 0 1000 1000 -500 -500];
        p.TL_t = [0 1.19 1.2 2.6]; p.TL_v = [0 0 25 25];
        p.Kp = 3; p.Ki = 25; p.Tmax = 65;
        p.psir = 0.96; p.id_ref = p.psir/p.Lm; p.hb = 0.8; p.Tc = 10e-6;
        p.Kt = 1.5*p.pp*(p.Lm/p.Lr)*p.psir; p.tau_r = p.Lr/p.Rr;
        if strcmp(method,'dtc')
            p.psis = 1.0; p.dpsi = 0.01; p.dT = 1.5; p.Tc = 20e-6;
            p.g_obs = 40; p.sigLs = (p.Lm+p.Lls) - p.Lm^2/p.Lr;
            p.psi_t = [0 0.3 2.6]; p.psi_v = [0.05 1 1];
            [p.tabA,p.tabB,p.tabC] = dtc_tables();
            p.TL_t = [0 1.19 1.2 1.49 1.5 2.6]; p.TL_v = [0 0 25 25 25 25];
        end
end
ev_new(mdl, p.Tstop, p.Ts);
ev_vars(mdl, p);
if strcmp(method,'rotor_resistance')
    grid_wound_circuit(mdl);
else
    inverter_motor_circuit(mdl);
end
mechanical(mdl, src, sen, strcmp(method,'rotor_resistance'));
if ~strcmp(method,'rotor_resistance'), controller(mdl, method); end
switch method
    case 'rotor_resistance', extra = {'Rext'};
    case 'stator_voltage',   extra = {'ma'};
    case 'vf_open',          extra = {'f_cmd'};
    case 'vf_closed',        extra = {'n_ref','f_cmd'};
    case 'foc',              extra = {'n_ref','T_ref'};
    case 'dtc',              extra = {'n_ref','T_ref','flux'};
end
sc = {'rpm','Te','ia',extra{end}};
if any(strcmp(method,{'vf_closed','foc','dtc'})), sc{1} = {'n_ref','rpm'}; end
ev_scope(mdl,'Scope_Motor',[1500 80],sc);
if strcmp(method,'rotor_resistance'), dec = 4; else, dec = 25; end
ev_log(mdl,[1450 400],[{'rpm','Te','TL','ia'},extra],dec);
ev_title(mdl,[600 20],sprintf('Induction motor speed control : %s',method));
ev_finish(mdl,res);
out = sim(mdl);
[t,n] = ev_get(out,'rpm'); [~,Te] = ev_get(out,'Te'); [~,ia] = ev_get(out,'ia');
avg = @(x,a,b) mean(x(t>a & t<b));
msg = '';
switch method
    case 'stator_voltage'
        msg = sprintf('speed at 100%%/70%%/50%% voltage = %.0f / %.0f / %.0f rpm', avg(n,1.2,1.3),avg(n,1.75,1.85),avg(n,2.3,2.4));
    case 'vf_open'
        msg = sprintf('speed at 25 Hz=%.0f rpm (sync 750), 50 Hz=%.0f rpm (sync 1500), 50 Hz loaded 30 Nm=%.0f rpm', avg(n,1.05,1.2),avg(n,1.9,1.98),avg(n,2.3,2.4));
    case 'vf_closed'
        msg = sprintf('ref 700 -> %.1f rpm, ref 1200 -> %.1f rpm, 1200 with 30 Nm -> %.1f rpm', avg(n,1.1,1.2),avg(n,1.9,1.98),avg(n,2.5,2.6));
    case 'rotor_resistance'
        msg = sprintf('speed with Rext 8/4/1.5/0 ohm at 30 Nm = %.0f / %.0f / %.0f / %.0f rpm', avg(n,1.45,1.58),avg(n,2.25,2.38),avg(n,3.05,3.18),avg(n,3.85,4.0));
    case {'foc','dtc'}
        msg = sprintf('ref 1000 -> %.1f rpm (no load), %.1f rpm (25 Nm, Te=%.1f), ref -500 -> %.1f rpm; max |ia|=%.1f A, mean ia (1.1-1.19 s)=%.2f A', ...
            avg(n,1.1,1.19),avg(n,1.4,1.49),avg(Te,1.4,1.49),avg(n,2.5,2.6),max(abs(ia)),avg(ia,1.1,1.19));
end
ev_plot(out,{sc{1},{'Te','TL'},'ia',extra{end}},fullfile(res,[mdl '_response.png']),mdl,[0 p.Tstop]);
close_system(mdl,0);
end

% ------------------------------------------------------- inverter + machine
function inverter_motor_circuit(mdl)
IGBT = 'ee_lib/Semiconductors & Converters/IGBT (Ideal, Switching)';
ev_add(mdl,'fl_lib/Electrical/Electrical Sources/DC Voltage Source','DC_Link',[40 220 40 40],'v0','Vdc','Orientation','down');
sw = {'S1','S4'; 'S3','S6'; 'S5','S2'}; ph = 'abc';
for k = 1:3
    x = 280 + 160*(k-1);
    for j = 1:2
        n = sw{k,j}; y = 120 + 200*(j-1);
        ev_add(mdl,IGBT,n,[x y 40 60],'diode_param','ee.enum.semiconductors.protectionDiode.nodynamics','Vth','0.5','Ron','0.01');
        ev_from(mdl,['G_' n],[x-110 y+5],n); ev_s2ps(mdl,['C_' n],[x-42 y+6],'V');
        ev_sl(mdl,['G_' n '/1'],['C_' n '/1']); ev_ssc(mdl,['C_' n],'output',n,'G');
    end
    ev_ssc(mdl,'DC_Link','p',sw{k,1},'C'); ev_ssc(mdl,sw{k,2},'E','DC_Link','n');
    ev_ssc(mdl,sw{k,1},'E',sw{k,2},'C');
    ev_meas(mdl,'I',['I' ph(k) '_Sensor'],[760 140+110*(k-1)],['i' ph(k)]);
    ev_ssc(mdl,sw{k,1},'E',['I' ph(k) '_Sensor'],'p');
end
ev_add(mdl,'ee_lib/Connectors & References/Phase Splitter','Phase_Splitter',[940 230 40 100],'Orientation','left');
for k = 1:3, ev_ssc(mdl,['I' ph(k) '_Sensor'],'n','Phase_Splitter',ph(k)); end
ev_meas(mdl,'V','Vab_Sensor',[760 480],'vab'); ev_meas(mdl,'V','Vbc_Sensor',[940 480],'vbc');
ev_ssc(mdl,'S1','E','Vab_Sensor','p'); ev_ssc(mdl,'S3','E','Vab_Sensor','n');
ev_ssc(mdl,'S3','E','Vbc_Sensor','p'); ev_ssc(mdl,'S5','E','Vbc_Sensor','n');
add_machine(mdl,'ee_lib/Electromechanical/Asynchronous/Induction Machine Squirrel Cage',[1040 230 90 100]);
ev_ssc(mdl,'Phase_Splitter','N','Motor','N1');
ev_add(mdl,'ee_lib/Connectors & References/Floating Neutral (Three-Phase)','Star_Point',[1180 360 40 30]);
ev_ssc(mdl,'Motor','N2','Star_Point','N');
ev_solver(mdl,[40 440],'DC_Link','n','Ts');
end

function add_machine(mdl, lib, pos)
ev_add(mdl,lib,'Motor',pos,'SRated','Prated','VRated','Vll','FRated','fn','nPolePairs','pp', ...
    'Rs','Rs','Xls','2*pi*fn*Lls','Rrd','Rr','Xlrd','2*pi*fn*Llr','Xm','2*pi*fn*Lm', ...
    'connection_option','ee.enum.Connection.wye');
end

function grid_wound_circuit(mdl)
ev_add(mdl,'ee_lib/Sources/Voltage Source (Three-Phase)','Grid_400V_50Hz',[200 230 60 80],'vline_rms','Vll','freq','fn');
ev_add(mdl,'fl_lib/Electrical/Electrical Elements/Electrical Reference','GND_Grid',[100 340 30 30]);
ev_ssc(mdl,'Grid_400V_50Hz','n','GND_Grid','V');
ev_add(mdl,'ee_lib/Sensors & Transducers/Current Sensor (Three-Phase)','I_Sensor',[400 240 60 60]);
ev_ssc(mdl,'Grid_400V_50Hz','N','I_Sensor','N1');
ev_p2s(mdl,'Iabc_PS',[500 170],'A'); ev_ssc(mdl,'I_Sensor','I_output','Iabc_PS','input');
ev_add(mdl,'simulink/Signal Routing/Demux','Demux_I',[560 150 5 60],'Outputs','3');
ev_goto(mdl,'Go_ia',[610 150],'ia'); ev_sl(mdl,'Iabc_PS/1','Demux_I/1'); ev_sl(mdl,'Demux_I/1','Go_ia/1');
for k = 2:3
    ev_add(mdl,'simulink/Sinks/Terminator',sprintf('T%d',k),[610 150+25*(k-1) 18 18]);
    ev_sl(mdl,sprintf('Demux_I/%d',k),sprintf('T%d/1',k));
end
add_machine(mdl,'ee_lib/Electromechanical/Asynchronous/Induction Machine Wound Rotor',[1040 230 90 110]);
ev_ssc(mdl,'I_Sensor','N2','Motor','N1');
ev_add(mdl,'ee_lib/Connectors & References/Floating Neutral (Three-Phase)','Stator_Star',[1200 380 40 30]);
ev_ssc(mdl,'Motor','N2','Stator_Star','N');
ev_add(mdl,'ee_lib/Connectors & References/Floating Neutral (Three-Phase)','Rotor_Star',[940 440 40 30]);
ev_ssc(mdl,'Motor','N2r','Rotor_Star','N');
ev_add(mdl,'ee_lib/Connectors & References/Phase Splitter','Rotor_Slip_Rings',[900 520 40 100],'Orientation','right');
ev_ssc(mdl,'Motor','N1r','Rotor_Slip_Rings','N');
ev_add(mdl,'simulink/Sources/Clock','Time_R',[500 640 25 25]);
ev_add(mdl,'simulink/Lookup Tables/1-D Lookup Table','Rext_Profile',[560 635 50 35], ...
    'BreakpointsForDimension1','Re_t','Table','Re_v','ExtrapMethod','Clip');
ev_sl(mdl,'Time_R/1','Rext_Profile/1');
ev_goto(mdl,'Go_R',[640 640],'Rext'); ev_sl(mdl,'Rext_Profile/1','Go_R/1');
ev_from(mdl,'Fr_R',[700 700],'Rext'); ev_s2ps(mdl,'R_PS',[780 700],'Ohm'); ev_sl(mdl,'Fr_R/1','R_PS/1');
ph = 'abc';
for k = 1:3
    n = ['R_ext_' ph(k)];
    ev_add(mdl,'fl_lib/Electrical/Electrical Elements/Variable Resistor',n,[1040 480+80*(k-1) 40 40]);
    ev_ssc(mdl,'R_PS','output',n,'R'); ev_ssc(mdl,'Rotor_Slip_Rings',ph(k),n,'p');
end
ev_ssc(mdl,'R_ext_a','n','R_ext_b','n'); ev_ssc(mdl,'R_ext_b','n','R_ext_c','n');
ev_ssc(mdl,'R_ext_c','n','GND_Grid','V');   % the isolated rotor circuit needs a reference
ev_add(mdl,'nesl_utility/Solver Configuration','Solver_Config',[100 420 40 30], ...
    'UseLocalSolver','on','LocalSolverSampleTime','Ts');
ev_ssc(mdl,'Solver_Config','port','GND_Grid','V');
end

% --------------------------------------------------------------- mechanical
function mechanical(mdl, src, sen, ~)
ev_add(mdl,'fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor','Torque_Sensor',[1220 220 40 40]);
ev_add(mdl,'fl_lib/Mechanical/Rotational Elements/Inertia','Rotor_Load_Inertia',[1340 150 40 40],'inertia','Jm');
ev_add(mdl,'fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational Motion Sensor','Speed_Sensor',[1340 260 40 40]);
ev_add(mdl,'fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source','Load_Torque',[1340 360 40 40]);
ev_add(mdl,'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference','Frame',[1260 440 30 30]);
ev_ssc(mdl,'Motor','R','Torque_Sensor','R'); ev_ssc(mdl,'Motor','C','Frame','W');
ev_ssc(mdl,'Torque_Sensor','C','Rotor_Load_Inertia','I');
ev_ssc(mdl,'Speed_Sensor','R','Rotor_Load_Inertia','I'); ev_ssc(mdl,'Speed_Sensor','C','Frame','W');
ev_ssc(mdl,'Load_Torque','R','Rotor_Load_Inertia','I'); ev_ssc(mdl,'Load_Torque','C','Frame','W');
ev_p2s(mdl,'W_PS',[1420 250],'rad/s'); ev_ssc(mdl,'Speed_Sensor','W','W_PS','input');
ev_goto(mdl,'Go_wm',[1470 250],'wm'); ev_sl(mdl,'W_PS/1','Go_wm/1');
ev_p2s(mdl,'T_PS',[1260 160],'N*m'); ev_ssc(mdl,'Torque_Sensor','T','T_PS','input');
ev_add(mdl,'simulink/Math Operations/Gain','T_sign',[1300 100 30 25],'Gain',num2str(sen));
ev_goto(mdl,'Go_Te',[1360 102],'Te'); ev_sl(mdl,'T_PS/1','T_sign/1'); ev_sl(mdl,'T_sign/1','Go_Te/1');
ev_from(mdl,'Fm_wm',[900 760],'wm');
ev_add(mdl,'simulink/Math Operations/Gain','to_rpm',[980 757 50 30],'Gain','30/pi');
ev_goto(mdl,'Go_rpm',[1060 762],'rpm'); ev_sl(mdl,'Fm_wm/1','to_rpm/1'); ev_sl(mdl,'to_rpm/1','Go_rpm/1');
% load torque = time profile + fan law (kfan*w*|w|), always opposing rotation
ev_add(mdl,'simulink/Sources/Clock','Time_TL',[900 830 25 25]);
ev_add(mdl,'simulink/Lookup Tables/1-D Lookup Table','Load_Profile',[980 825 50 35], ...
    'BreakpointsForDimension1','TL_t','Table','TL_v','ExtrapMethod','Clip');
ev_from(mdl,'Fm_wm2',[900 890],'wm');
ev_add(mdl,'simulink/Discrete/Unit Delay','w_sample',[970 887 30 25],'SampleTime','1e-4');
ev_add(mdl,'simulink/Math Operations/Abs','abs_w',[1030 920 30 25]);
ev_add(mdl,'simulink/Math Operations/Product','w_absw',[1090 890 30 30]);
ev_add(mdl,'simulink/Math Operations/Gain','Fan_k',[1140 890 40 30],'Gain','kfan');
ev_add(mdl,'simulink/Math Operations/Sum','TL_total',[1210 850 25 25],'Inputs','++');
ev_add(mdl,'simulink/Math Operations/Gain','Oppose',[1260 848 40 30],'Gain',num2str(-src));
ev_s2ps(mdl,'TL_PS',[1330 855],'N*m');
ev_goto(mdl,'Go_TL',[1260 800],'TL');
ev_sl(mdl,'Time_TL/1','Load_Profile/1'); ev_sl(mdl,'Fm_wm2/1','w_sample/1');
ev_sl(mdl,'w_sample/1','abs_w/1'); ev_sl(mdl,'w_sample/1','w_absw/1'); ev_sl(mdl,'abs_w/1','w_absw/2');
ev_sl(mdl,'w_absw/1','Fan_k/1'); ev_sl(mdl,'Load_Profile/1','TL_total/1'); ev_sl(mdl,'Fan_k/1','TL_total/2');
ev_sl(mdl,'TL_total/1','Oppose/1'); ev_sl(mdl,'Oppose/1','TL_PS/1'); ev_sl(mdl,'TL_total/1','Go_TL/1');
ev_ssc(mdl,'TL_PS','output','Load_Torque','S');
end

% --------------------------------------------------------------- controllers
function controller(mdl, method)
sys = [mdl '/Controller'];
add_block('built-in/Subsystem',sys,'Position',[300 700 480 980]);
switch method
    case 'stator_voltage', in = {}; mon = {'ma'};
    case 'vf_open',        in = {}; mon = {'f_cmd'};
    case 'vf_closed',      in = {'wm'}; mon = {'n_ref','f_cmd'};
    case 'foc',            in = {'wm','ia','ib','ic'}; mon = {'n_ref','T_ref'};
    case 'dtc',            in = {'wm','ia','ib','ic','vab','vbc'}; mon = {'n_ref','T_ref','flux'};
end
outs = [{'S1','S2','S3','S4','S5','S6'}, mon];
for k = 1:numel(in)
    add_block('built-in/Inport',[sys '/' in{k}],'Position',[30 600+60*(k-1) 60 614+60*(k-1)]);
    ev_from(mdl,['Fc_' in{k}],[180 710+35*(k-1)],in{k});
    ev_sl(mdl,['Fc_' in{k} '/1'],sprintf('Controller/%d',k));
end
for k = 1:numel(outs)
    add_block('built-in/Outport',[sys '/' outs{k}],'Position',[1500 40+60*(k-1) 1530 54+60*(k-1)]);
    ev_goto(mdl,['Gc_' outs{k}],[540 700+32*(k-1)],outs{k});
    ev_sl(mdl,sprintf('Controller/%d',k),['Gc_' outs{k} '/1']);
end
LUT = 'simulink/Lookup Tables/1-D Lookup Table';
CLK = 'simulink/Sources/Clock';
switch method
    case 'stator_voltage'
        ev_add(sys,CLK,'Time',[40 60 25 25]);
        ev_add(sys,LUT,'Voltage_Command',[120 55 60 35],'BreakpointsForDimension1','va_t','Table','va_v','ExtrapMethod','Clip');
        ev_add(sys,'simulink/Math Operations/Gain','Peak_Volts',[230 55 60 35],'Gain','Vpk');
        ev_add(sys,CLK,'Time2',[40 160 25 25]);
        ev_add(sys,'simulink/Math Operations/Gain','Angle_50Hz',[120 155 60 35],'Gain','2*pi*fn');
        ev_sl(sys,'Time/1','Voltage_Command/1'); ev_sl(sys,'Voltage_Command/1','Peak_Volts/1');
        ev_sl(sys,'Time2/1','Angle_50Hz/1'); ev_sl(sys,'Voltage_Command/1','ma/1');
        svpwm(sys,'Peak_Volts/1','Angle_50Hz/1');
    case {'vf_open','vf_closed'}
        ev_add(sys,CLK,'Time',[40 60 25 25]);
        if strcmp(method,'vf_open')
            ev_add(sys,LUT,'Frequency_Command',[120 55 60 35],'BreakpointsForDimension1','f_t','Table','f_v','ExtrapMethod','Clip');
            ev_sl(sys,'Time/1','Frequency_Command/1');
            fsrc = 'Frequency_Command/1';
        else
            ev_add(sys,LUT,'Speed_Command_rpm',[120 55 60 35],'BreakpointsForDimension1','n_t','Table','n_v','ExtrapMethod','Clip');
            ev_add(sys,'simulink/Math Operations/Gain','rpm_to_rad',[220 57 50 30],'Gain','pi/30');
            ev_add(sys,'simulink/Math Operations/Sum','Speed_Error',[310 60 25 25],'Inputs','+-');
            ev_add(sys,'simulink/Continuous/PID Controller','Slip_PI',[370 52 50 40],'Controller','PI','P','Kp*pp','I','Ki*pp', ...
                'LimitOutput','on','UpperSaturationLimit','wslip_max','LowerSaturationLimit','-wslip_max','AntiWindupMode','clamping');
            ev_add(sys,'simulink/Math Operations/Gain','Pole_Pairs',[370 130 50 30],'Gain','pp');
            ev_add(sys,'simulink/Math Operations/Sum','Stator_Freq',[460 60 25 25],'Inputs','++');
            ev_add(sys,'simulink/Math Operations/Gain','to_Hz',[520 57 50 30],'Gain','1/(2*pi)');
            ev_sl(sys,'Time/1','Speed_Command_rpm/1'); ev_sl(sys,'Speed_Command_rpm/1','rpm_to_rad/1');
            ev_add(sys,'simulink/Discrete/Unit Delay','Speed_Sample',[120 200 35 30],'SampleTime','1e-4');
            ev_sl(sys,'wm/1','Speed_Sample/1');
            ev_sl(sys,'rpm_to_rad/1','Speed_Error/1'); ev_sl(sys,'Speed_Sample/1','Speed_Error/2');
            ev_sl(sys,'Speed_Error/1','Slip_PI/1'); ev_sl(sys,'Speed_Sample/1','Pole_Pairs/1');
            ev_sl(sys,'Slip_PI/1','Stator_Freq/1'); ev_sl(sys,'Pole_Pairs/1','Stator_Freq/2');
            ev_sl(sys,'Stator_Freq/1','to_Hz/1'); ev_sl(sys,'Speed_Command_rpm/1','n_ref/1');
            fsrc = 'to_Hz/1';
        end
        ev_sl(sys,fsrc,'f_cmd/1');
        % V/f law with low-speed boost
        ev_add(sys,'simulink/Math Operations/Abs','Abs_f',[620 150 30 25]);
        ev_add(sys,'simulink/Math Operations/Gain','V_per_Hz',[680 147 80 30],'Gain','(Vpk-Vboost)/fn');
        ev_add(sys,'simulink/Math Operations/Bias','Boost',[790 147 50 30],'Bias','Vboost');
        ev_add(sys,'simulink/Discontinuities/Saturation','V_Limit',[870 147 35 30],'UpperLimit','Vpk','LowerLimit','0');
        ev_add(sys,'simulink/Math Operations/Gain','to_rad_s',[620 220 50 30],'Gain','2*pi');
        ev_add(sys,'simulink/Continuous/Integrator','Angle',[700 220 35 35]);
        ev_sl(sys,fsrc,'Abs_f/1'); ev_sl(sys,'Abs_f/1','V_per_Hz/1'); ev_sl(sys,'V_per_Hz/1','Boost/1');
        ev_sl(sys,'Boost/1','V_Limit/1'); ev_sl(sys,fsrc,'to_rad_s/1'); ev_sl(sys,'to_rad_s/1','Angle/1');
        svpwm(sys,'V_Limit/1','Angle/1');
    case {'foc','dtc'}
        ev_add(sys,CLK,'Time',[40 40 25 25]);
        ev_add(sys,LUT,'Speed_Command_rpm',[120 35 60 35],'BreakpointsForDimension1','n_t','Table','n_v','ExtrapMethod','Clip');
        ev_add(sys,'simulink/Math Operations/Gain','rpm_to_rad',[210 37 50 30],'Gain','pi/30');
        ev_add(sys,'simulink/Math Operations/Sum','Speed_Error',[300 40 25 25],'Inputs','+-');
        ev_add(sys,'simulink/Continuous/PID Controller','Speed_PI',[360 32 50 40],'Controller','PI','P','Kp','I','Ki', ...
            'LimitOutput','on','UpperSaturationLimit','Tmax','LowerSaturationLimit','-Tmax','AntiWindupMode','clamping');
        ev_sl(sys,'Time/1','Speed_Command_rpm/1'); ev_sl(sys,'Speed_Command_rpm/1','rpm_to_rad/1');
        ev_sl(sys,'rpm_to_rad/1','Speed_Error/1'); ev_sl(sys,'wm/1','Speed_Error/2');
        ev_sl(sys,'Speed_Error/1','Speed_PI/1');
        ev_sl(sys,'Speed_Command_rpm/1','n_ref/1'); ev_sl(sys,'Speed_PI/1','T_ref/1');
        if strcmp(method,'foc'), foc_core(sys); else, dtc_core(sys); end
end
end

function svpwm(sys, vSrc, angSrc)
% space-vector PWM (min-max zero sequence) built from basic blocks
SIN = 'simulink/Math Operations/Trigonometric Function';
shift = {'0','-2*pi/3','2*pi/3'}; ph = 'abc';
for k = 1:3
    y = 320 + 90*(k-1);
    ev_add(sys,'simulink/Math Operations/Bias',['Shift_' ph(k)],[120 y 70 30],'Bias',shift{k});
    ev_add(sys,SIN,['Sin_' ph(k)],[230 y 35 30],'Operator','sin');
    ev_add(sys,'simulink/Math Operations/Product',['Amp_' ph(k)],[310 y 30 30]);
    ev_sl(sys,angSrc,['Shift_' ph(k) '/1']); ev_sl(sys,['Shift_' ph(k) '/1'],['Sin_' ph(k) '/1']);
    ev_sl(sys,['Sin_' ph(k) '/1'],['Amp_' ph(k) '/1']); ev_sl(sys,vSrc,['Amp_' ph(k) '/2']);
end
ev_add(sys,'simulink/Math Operations/MinMax','Max_v',[400 600 35 60],'Function','max','Inputs','3');
ev_add(sys,'simulink/Math Operations/MinMax','Min_v',[400 690 35 60],'Function','min','Inputs','3');
for k = 1:3
    ev_sl(sys,['Amp_' ph(k) '/1'],sprintf('Max_v/%d',k)); ev_sl(sys,['Amp_' ph(k) '/1'],sprintf('Min_v/%d',k));
end
ev_add(sys,'simulink/Math Operations/Sum','MaxMin',[480 650 25 25],'Inputs','++');
ev_add(sys,'simulink/Math Operations/Gain','ZeroSeq',[540 647 40 30],'Gain','-0.5');
ev_sl(sys,'Max_v/1','MaxMin/1'); ev_sl(sys,'Min_v/1','MaxMin/2'); ev_sl(sys,'MaxMin/1','ZeroSeq/1');
ev_add(sys,'simulink/Sources/Repeating Sequence','Carrier',[600 600 50 40],'rep_seq_t','[0 0.25 0.75 1]/fsw','rep_seq_y','[0 1 -1 0]');
legs = [1 4; 3 6; 5 2];
for k = 1:3
    y = 320 + 90*(k-1);
    ev_add(sys,'simulink/Math Operations/Sum',['Ref_' ph(k)],[640 y 25 25],'Inputs','++');
    ev_add(sys,'simulink/Math Operations/Gain',['Norm_' ph(k)],[700 y 60 30],'Gain','2/Vdc');
    ev_add(sys,'simulink/Logic and Bit Operations/Relational Operator',['Cmp_' ph(k)],[800 y 35 30],'Operator','>=');
    ev_sl(sys,['Amp_' ph(k) '/1'],['Ref_' ph(k) '/1']); ev_sl(sys,'ZeroSeq/1',['Ref_' ph(k) '/2']);
    ev_sl(sys,['Ref_' ph(k) '/1'],['Norm_' ph(k) '/1']); ev_sl(sys,['Norm_' ph(k) '/1'],['Cmp_' ph(k) '/1']);
    ev_sl(sys,'Carrier/1',['Cmp_' ph(k) '/2']);
    leg(sys,ph(k),['Cmp_' ph(k) '/1'],legs(k,:),y);
end
end

function leg(sys, ph, srcPort, sw, y)
CONV = 'simulink/Signal Attributes/Data Type Conversion';
ev_add(sys,'simulink/Logic and Bit Operations/Logical Operator',['Not_' ph],[1280 y+40 35 28],'Operator','NOT');
ev_add(sys,CONV,['Up_' ph],[1370 y 60 28],'OutDataTypeStr','double');
ev_add(sys,CONV,['Lo_' ph],[1370 y+40 60 28],'OutDataTypeStr','double');
ev_sl(sys,srcPort,['Up_' ph '/1']); ev_sl(sys,srcPort,['Not_' ph '/1']); ev_sl(sys,['Not_' ph '/1'],['Lo_' ph '/1']);
ev_sl(sys,['Up_' ph '/1'],sprintf('S%d/1',sw(1))); ev_sl(sys,['Lo_' ph '/1'],sprintf('S%d/1',sw(2)));
end

function foc_core(sys)
G = 'simulink/Math Operations/Gain'; P = 'simulink/Math Operations/Product';
S = 'simulink/Math Operations/Sum'; TR = 'simulink/Math Operations/Trigonometric Function';
ev_add(sys,G,'iq_ref',[470 37 60 30],'Gain','1/Kt');
ev_add(sys,'simulink/Sources/Constant','id_ref_const',[470 100 60 25],'Value','id_ref');
ev_add(sys,G,'Slip_Speed',[560 37 90 30],'Gain','1/(tau_r*id_ref)');
ev_add(sys,G,'Elec_Speed',[560 150 50 30],'Gain','pp');
ev_add(sys,S,'we',[690 100 25 25],'Inputs','++');
ev_add(sys,'simulink/Continuous/Integrator','theta_e',[750 95 35 35]);
ev_sl(sys,'Speed_PI/1','iq_ref/1'); ev_sl(sys,'iq_ref/1','Slip_Speed/1'); ev_sl(sys,'wm/1','Elec_Speed/1');
ev_sl(sys,'Slip_Speed/1','we/1'); ev_sl(sys,'Elec_Speed/1','we/2'); ev_sl(sys,'we/1','theta_e/1');
shift = {'0','-2*pi/3','2*pi/3'}; ph = 'abc'; legs = [1 4; 3 6; 5 2];
for k = 1:3
    y = 280 + 130*(k-1); a = ph(k);
    ev_add(sys,'simulink/Math Operations/Bias',['th_' a],[140 y 70 30],'Bias',shift{k});
    ev_add(sys,TR,['cos_' a],[250 y 35 30],'Operator','cos');
    ev_add(sys,TR,['sin_' a],[250 y+50 35 30],'Operator','sin');
    ev_add(sys,P,['d_' a],[340 y 30 30]); ev_add(sys,P,['q_' a],[340 y+50 30 30]);
    ev_add(sys,S,['iref_' a],[420 y+25 25 25],'Inputs','+-');
    ev_add(sys,'simulink/Discrete/Unit Delay',['ADC_' a],[420 y+75 35 28],'SampleTime','Tc');
    ev_add(sys,S,['err_' a],[510 y+30 25 25],'Inputs','+-');
    ev_add(sys,'simulink/Discontinuities/Relay',['Hyst_' a],[590 y+25 40 35], ...
        'OnSwitchValue','hb','OffSwitchValue','-hb','OnOutputValue','1','OffOutputValue','0');
    ev_add(sys,'simulink/Discrete/Unit Delay',['Gate_' a],[680 y+27 35 30],'SampleTime','Tc');
    ev_sl(sys,'theta_e/1',['th_' a '/1']); ev_sl(sys,['th_' a '/1'],['cos_' a '/1']); ev_sl(sys,['th_' a '/1'],['sin_' a '/1']);
    ev_sl(sys,'id_ref_const/1',['d_' a '/1']); ev_sl(sys,['cos_' a '/1'],['d_' a '/2']);
    ev_sl(sys,'iq_ref/1',['q_' a '/1']); ev_sl(sys,['sin_' a '/1'],['q_' a '/2']);
    ev_sl(sys,['d_' a '/1'],['iref_' a '/1']); ev_sl(sys,['q_' a '/1'],['iref_' a '/2']);
    ev_sl(sys,['i' a '/1'],['ADC_' a '/1']); ev_sl(sys,['iref_' a '/1'],['err_' a '/1']); ev_sl(sys,['ADC_' a '/1'],['err_' a '/2']);
    ev_sl(sys,['err_' a '/1'],['Hyst_' a '/1']); ev_sl(sys,['Hyst_' a '/1'],['Gate_' a '/1']);
    leg(sys,a,['Gate_' a '/1'],legs(k,:),y);
end
end

function dtc_core(sys)
G = 'simulink/Math Operations/Gain'; P = 'simulink/Math Operations/Product';
S = 'simulink/Math Operations/Sum'; INT = 'simulink/Continuous/Integrator';
RL = 'simulink/Discontinuities/Relay';
% Clarke transform of measured currents and line voltages
ev_add(sys,S,'ib_minus_ic',[140 300 25 25],'Inputs','+-');
ev_add(sys,G,'i_beta',[200 297 60 30],'Gain','1/sqrt(3)');
ev_add(sys,S,'v_alpha_sum',[140 380 25 25],'Inputs','++');
ev_add(sys,G,'two_vab',[80 360 30 25],'Gain','2');
ev_add(sys,G,'v_alpha',[200 377 50 30],'Gain','1/3');
ev_add(sys,G,'v_beta',[200 440 60 30],'Gain','1/sqrt(3)');
ev_sl(sys,'ib/1','ib_minus_ic/1'); ev_sl(sys,'ic/1','ib_minus_ic/2'); ev_sl(sys,'ib_minus_ic/1','i_beta/1');
ev_sl(sys,'vab/1','two_vab/1'); ev_sl(sys,'two_vab/1','v_alpha_sum/1'); ev_sl(sys,'vbc/1','v_alpha_sum/2');
ev_sl(sys,'v_alpha_sum/1','v_alpha/1'); ev_sl(sys,'vbc/1','v_beta/1');
% stator flux estimator  psi = integral(v - Rs*i)
ev_add(sys,G,'Rs_ia',[300 290 40 28],'Gain','Rs'); ev_add(sys,G,'Rs_ib',[300 460 40 28],'Gain','Rs');
ev_add(sys,S,'emf_a',[370 340 25 25],'Inputs','+-+'); ev_add(sys,S,'emf_b',[370 430 25 25],'Inputs','+-+');
ev_add(sys,INT,'psi_alpha',[430 335 35 35]); ev_add(sys,INT,'psi_beta',[430 425 35 35]);
ev_sl(sys,'ia/1','Rs_ia/1'); ev_sl(sys,'i_beta/1','Rs_ib/1');
ev_sl(sys,'v_alpha/1','emf_a/1'); ev_sl(sys,'Rs_ia/1','emf_a/2'); ev_sl(sys,'v_beta/1','emf_b/1'); ev_sl(sys,'Rs_ib/1','emf_b/2');
ev_sl(sys,'emf_a/1','psi_alpha/1'); ev_sl(sys,'emf_b/1','psi_beta/1');
% hybrid observer : the rotor "current model" slowly corrects integrator drift
ab = 'ab'; isrc = {'ia/1','i_beta/1'}; psrc = {'psi_alpha/1','psi_beta/1'};
ev_add(sys,G,'we_obs',[120 900 40 28],'Gain','pp');
ev_sl(sys,'wm/1','we_obs/1');
for k = 1:2
    y = 960 + 150*(k-1); a = ab(k);
    ev_add(sys,G,['Lm_tr_' a],[200 y 60 28],'Gain','Lm/tau_r');
    ev_add(sys,G,['inv_tr_' a],[400 y+60 60 28],'Gain','1/tau_r');
    ev_add(sys,P,['cross_' a],[300 y+30 30 30]);
    ev_add(sys,S,['dpr_' a],[360 y 25 25],'Inputs',['+-' char('+'*(k==2) + '-'*(k==1))]);
    ev_add(sys,INT,['psi_r_' a],[430 y-5 35 35]);
    ev_add(sys,G,['sLs_' a],[500 y+50 60 28],'Gain','sigLs');
    ev_add(sys,G,['kr_' a],[500 y 60 28],'Gain','Lm/Lr');
    ev_add(sys,S,['psi_cm_' a],[600 y+20 25 25],'Inputs','++');
    ev_add(sys,S,['obs_err_' a],[660 y+20 25 25],'Inputs','+-');
    ev_add(sys,G,['g_obs_' a],[720 y+18 50 28],'Gain','g_obs');
    ev_sl(sys,isrc{k},['Lm_tr_' a '/1']); ev_sl(sys,['Lm_tr_' a '/1'],['dpr_' a '/1']);
    ev_sl(sys,['inv_tr_' a '/1'],['dpr_' a '/2']); ev_sl(sys,['cross_' a '/1'],['dpr_' a '/3']);
    ev_sl(sys,['dpr_' a '/1'],['psi_r_' a '/1']); ev_sl(sys,['psi_r_' a '/1'],['inv_tr_' a '/1']);
    ev_sl(sys,isrc{k},['sLs_' a '/1']); ev_sl(sys,['psi_r_' a '/1'],['kr_' a '/1']);
    ev_sl(sys,['kr_' a '/1'],['psi_cm_' a '/1']); ev_sl(sys,['sLs_' a '/1'],['psi_cm_' a '/2']);
    ev_sl(sys,['psi_cm_' a '/1'],['obs_err_' a '/1']); ev_sl(sys,psrc{k},['obs_err_' a '/2']);
    ev_sl(sys,['obs_err_' a '/1'],['g_obs_' a '/1']); ev_sl(sys,['g_obs_' a '/1'],['emf_' a '/3']);
    ev_sl(sys,'we_obs/1',['cross_' a '/1']);
end
ev_sl(sys,'psi_r_b/1','cross_a/2'); ev_sl(sys,'psi_r_a/1','cross_b/2');
% torque, flux magnitude and sector
ev_add(sys,P,'psiA_iB',[520 270 30 30]); ev_add(sys,P,'psiB_iA',[520 320 30 30]);
ev_add(sys,S,'cross',[590 295 25 25],'Inputs','+-'); ev_add(sys,G,'Torque_Est',[640 292 70 30],'Gain','1.5*pp');
ev_sl(sys,'psi_alpha/1','psiA_iB/1'); ev_sl(sys,'i_beta/1','psiA_iB/2');
ev_sl(sys,'psi_beta/1','psiB_iA/1'); ev_sl(sys,'ia/1','psiB_iA/2');
ev_sl(sys,'psiA_iB/1','cross/1'); ev_sl(sys,'psiB_iA/1','cross/2'); ev_sl(sys,'cross/1','Torque_Est/1');
ev_add(sys,'simulink/Math Operations/Math Function','Flux_Mag',[540 390 40 40],'Operator','hypot');
ev_add(sys,'simulink/Math Operations/Trigonometric Function','Flux_Angle',[540 460 40 40],'Operator','atan2');
ev_sl(sys,'psi_alpha/1','Flux_Mag/1'); ev_sl(sys,'psi_beta/1','Flux_Mag/2');
ev_sl(sys,'psi_beta/1','Flux_Angle/1'); ev_sl(sys,'psi_alpha/1','Flux_Angle/2');
ev_sl(sys,'Flux_Mag/1','flux/1');
ev_add(sys,'simulink/Math Operations/Bias','Plus_30deg',[610 465 70 30],'Bias','pi/6+2*pi');
ev_add(sys,G,'per_60deg',[710 465 50 30],'Gain','3/pi');
ev_add(sys,'simulink/Math Operations/Rounding Function','Floor',[790 465 40 30],'Operator','floor');
ev_add(sys,'simulink/Sources/Constant','Six',[790 520 30 25],'Value','6');
ev_add(sys,'simulink/Math Operations/Math Function','Mod6',[860 465 35 35],'Operator','mod');
ev_add(sys,'simulink/Math Operations/Bias','Sector',[920 468 40 28],'Bias','1');
ev_sl(sys,'Flux_Angle/1','Plus_30deg/1'); ev_sl(sys,'Plus_30deg/1','per_60deg/1'); ev_sl(sys,'per_60deg/1','Floor/1');
ev_sl(sys,'Floor/1','Mod6/1'); ev_sl(sys,'Six/1','Mod6/2'); ev_sl(sys,'Mod6/1','Sector/1');
% comparators
ev_add(sys,'simulink/Sources/Clock','Time2',[600 560 25 25]);
ev_add(sys,'simulink/Lookup Tables/1-D Lookup Table','Flux_Ref',[660 555 50 35],'BreakpointsForDimension1','psi_t','Table','psi_v','ExtrapMethod','Clip');
ev_add(sys,S,'Flux_Err',[750 560 25 25],'Inputs','+-');
ev_add(sys,RL,'Flux_Hyst',[810 552 40 35],'OnSwitchValue','dpsi','OffSwitchValue','-dpsi','OnOutputValue','1','OffOutputValue','0');
ev_sl(sys,'Time2/1','Flux_Ref/1'); ev_sl(sys,'Flux_Ref/1','Flux_Err/1'); ev_sl(sys,'Flux_Mag/1','Flux_Err/2'); ev_sl(sys,'Flux_Err/1','Flux_Hyst/1');
ev_add(sys,S,'Torque_Err',[750 230 25 25],'Inputs','+-');
ev_add(sys,RL,'T_Up',[810 200 40 35],'OnSwitchValue','dT','OffSwitchValue','0','OnOutputValue','1','OffOutputValue','0');
ev_add(sys,G,'Neg',[810 260 30 28],'Gain','-1');
ev_add(sys,RL,'T_Down',[870 258 40 35],'OnSwitchValue','dT','OffSwitchValue','0','OnOutputValue','1','OffOutputValue','0');
ev_add(sys,S,'T_State',[950 225 25 25],'Inputs','+-');
ev_sl(sys,'Speed_PI/1','Torque_Err/1'); ev_sl(sys,'Torque_Est/1','Torque_Err/2');
ev_sl(sys,'Torque_Err/1','T_Up/1'); ev_sl(sys,'Torque_Err/1','Neg/1'); ev_sl(sys,'Neg/1','T_Down/1');
ev_sl(sys,'T_Up/1','T_State/1'); ev_sl(sys,'T_Down/1','T_State/2');
% row of switching table = 3*fluxState + torqueState + 2   (1..6)
ev_add(sys,G,'x3',[1000 550 30 28],'Gain','3');
ev_add(sys,S,'Row_Sum',[1050 300 25 25],'Inputs','++');
ev_add(sys,'simulink/Math Operations/Bias','Row',[1100 297 40 28],'Bias','2');
ev_sl(sys,'Flux_Hyst/1','x3/1'); ev_sl(sys,'x3/1','Row_Sum/1'); ev_sl(sys,'T_State/1','Row_Sum/2'); ev_sl(sys,'Row_Sum/1','Row/1');
% pre-magnetisation during the first 0.4 s (vector V1 under flux hysteresis)
ev_add(sys,'simulink/Sources/Clock','Time3',[600 650 25 25]);
ev_add(sys,'simulink/Logic and Bit Operations/Compare To Constant','Running',[660 648 60 30],'relop','>=','const','0.4');
ev_sl(sys,'Time3/1','Running/1');
ev_add(sys,'simulink/Sources/Constant','Zero',[1080 720 30 25],'Value','0');
tabs = {'tabA','tabB','tabC'}; ph = 'abc'; legs = [1 4; 3 6; 5 2]; pre = {'Flux_Hyst/1','Zero/1','Zero/1'};
for k = 1:3
    y = 330 + 110*(k-1); a = ph(k);
    ev_add(sys,'simulink/Lookup Tables/2-D Lookup Table',['Table_S' a],[1180 y-20 50 45], ...
        'BreakpointsForDimension1','1:6','BreakpointsForDimension2','1:6','Table',tabs{k}, ...
        'InterpMethod','Nearest','ExtrapMethod','Clip');
    ev_add(sys,'simulink/Signal Routing/Switch',['Mode_' a],[1260 y-30 30 60],'Criteria','u2 > Threshold','Threshold','0.5');
    ev_add(sys,'simulink/Discrete/Unit Delay',['Gate_' a],[1310 y-15 35 30],'SampleTime','Tc');
    ev_add(sys,'simulink/Signal Attributes/Data Type Conversion',['Run_' a],[1180 y+35 50 22],'OutDataTypeStr','double');
    ev_sl(sys,'Row/1',['Table_S' a '/1']); ev_sl(sys,'Sector/1',['Table_S' a '/2']);
    ev_sl(sys,['Table_S' a '/1'],['Mode_' a '/1']); ev_sl(sys,'Running/1',['Run_' a '/1']);
    ev_sl(sys,['Run_' a '/1'],['Mode_' a '/2']); ev_sl(sys,pre{k},['Mode_' a '/3']);
    ev_sl(sys,['Mode_' a '/1'],['Gate_' a '/1']);
    leg(sys,a,['Gate_' a '/1'],legs(k,:),y);
end
end

function [A,B,C] = dtc_tables()
% Takahashi switching table. rows: 1 flux-,T-  2 flux-,T0  3 flux-,T+
%                                  4 flux+,T-  5 flux+,T0  6 flux+,T+
V = [1 0 0; 1 1 0; 0 1 0; 0 1 1; 0 0 1; 1 0 1];
A = zeros(6); B = A; C = A;
w = @(k) mod(k-1,6)+1;
for n = 1:6
    odd = mod(n,2) == 1;
    if odd, zUp = [1 1 1]; zDn = [0 0 0]; else, zUp = [0 0 0]; zDn = [1 1 1]; end
    col = [V(w(n-2),:); zDn; V(w(n+2),:); V(w(n-1),:); zUp; V(w(n+1),:)];
    A(:,n) = col(:,1); B(:,n) = col(:,2); C(:,n) = col(:,3);
end
end
