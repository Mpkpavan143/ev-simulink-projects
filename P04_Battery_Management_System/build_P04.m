function build_P04(list)
%BUILD_P04 Battery Management System for a 6-series-cell module
%  Cells are circuits (OCV source + R0 + R1||C1) with a thermal network each.
%  bms_soc_balancing : drive discharge, rest, CC-CV charge, passive balancing,
%                      SOC by coulomb counting and by Extended Kalman Filter
%  bms_protection    : over-current, over-voltage, under-voltage and
%                      over-temperature faults with contactor trip and reset
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here,'..','common'));
cd(here)
res = fullfile(here,'results'); if ~isfolder(res), mkdir(res); end
logFile = fullfile(res,'build_log.txt');
if nargin < 1, list = {'soc_balancing','protection'}; end
if isfile(logFile), delete(logFile); end
for i = 1:numel(list)
    ev_run(['bms_' list{i}], @() one(list{i},res), logFile);
end
disp('BUILD_P04 DONE')
end

function msg = one(kind, res)
mdl = ['bms_' kind];
p.N = 6; p.R0 = 0.03; p.R1 = 0.015; p.C1 = 2000;
p.soc_bp = 0:0.1:1;
p.ocv = [3.0 3.45 3.6 3.68 3.73 3.77 3.82 3.88 3.95 4.07 4.2];
p.docv = gradient(p.ocv)/0.1;
p.Rbal = 33; p.mcell = 0.045; p.cp = 900; p.Acell = 0.0042; p.hconv = 10; p.Tamb = 298.15;
p.Icc = 1.5; p.Vcv = 4.2; p.Kp_chg = 10; p.Ki_chg = 0.5;
p.OV = 4.25; p.UV = 2.9; p.OCd = 9; p.OCc = -4.5; p.OT = 55;
p.Qk = 1e-8; p.Rk = 1e-2; p.P0 = 0.05; p.Ibias = 0.03;
if strcmp(kind,'soc_balancing')
    p.Q = 3; p.Ts = 1; p.Tstop = 7000; p.Tdel = 3; p.soc_guess = 0.70;
    p.SOC0 = [0.90 0.87 0.92 0.89 0.85 0.91];
    pat = [4.5 1.5 3 6 0 3];
    p.t_load = [0 100:60:1840 1900]; p.i_load = [0 repmat(pat,1,5) 0];
    p.t_chg = [0 2200]; p.v_chg = [0 1];
    p.t_byp = [0 1]; p.v_byp = [0 0];
    p.t_rst = [0 1]; p.v_rst = [0 0];
    p.t_q = [0 1]; p.v_q = [0 0];
else
    p.Q = 0.2; p.Ts = 0.1; p.Tstop = 480; p.Tdel = 0.5; p.soc_guess = 0.75;
    p.SOC0 = [0.93 0.92 0.94 0.92 0.91 0.93];
    p.t_load = [0 10 13 25 95 340]; p.i_load = [1 12 1 0 3 0];
    p.t_chg = [0 25 95]; p.v_chg = [0 1 0];
    p.t_byp = [0 25 95]; p.v_byp = [0 1 0];
    p.t_rst = [0 20 21 90 91 100 101 350 351]; p.v_rst = [0 1 0 1 0 1 0 1 0];
    p.t_q = [0 360]; p.v_q = [0 20];
    p.Icc = 2;
end
ev_new(mdl, p.Tstop, p.Ts, 'variable');
ev_vars(mdl, p);
cells(mdl, p.N);
pack(mdl);
bms(mdl, p.N);
V = arrayfun(@(k) sprintf('V%d',k),1:p.N,'UniformOutput',false);
S = arrayfun(@(k) sprintf('SOC%d',k),1:p.N,'UniformOutput',false);
B = arrayfun(@(k) sprintf('B%d',k),1:p.N,'UniformOutput',false);
if strcmp(kind,'soc_balancing')
    panels = {V, S, 'Ipack', {'SOC1','SOC_cc','SOC_ekf'}, B};
else
    panels = {V, 'Ipack', {'T1','T4'}, 'fault', 'K'};
end
ev_scope(mdl,'Scope_BMS',[2350 80],panels);
ev_log(mdl,[2300 420],[V S B {'Ipack','Vpack','SOC_cc','SOC_ekf','Ichg','T1','T4','K','fault'}],1);
ev_title(mdl,[900 20],sprintf('Battery Management System : %s',kind));
ev_finish(mdl,res);
out = sim(mdl);
if strcmp(kind,'soc_balancing')
    [t,s1] = ev_get(out,'SOC1'); soc = zeros(numel(t),p.N); soc(:,1) = s1;
    for k = 2:p.N, [~,soc(:,k)] = ev_get(out,S{k}); end
    [~,cc] = ev_get(out,'SOC_cc'); [~,ek] = ev_get(out,'SOC_ekf'); [~,f] = ev_get(out,'fault');
    spread = max(soc,[],2) - min(soc,[],2);
    i1 = find(t > 1000, 1);
    msg = sprintf(['SOC spread start %.1f%% -> end %.2f%% | cell1 true SOC at 1000 s %.3f, EKF %.3f, coulomb count %.3f | ' ...
        'end true %.3f, EKF %.3f, coulomb count %.3f | max fault code %g'], 100*spread(1), 100*spread(end), ...
        s1(i1), ek(i1), cc(i1), s1(end), ek(end), cc(end), max(f));
else
    [t,f] = ev_get(out,'fault'); [~,T4] = ev_get(out,'T4');
    idx = find([true; diff(f) ~= 0]);
    s = arrayfun(@(i) sprintf('t=%.1fs:code %d',t(i),round(f(i))), idx, 'UniformOutput', false);
    msg = sprintf('fault history: %s | max T4 = %.1f degC', strjoin(s',', '), max(T4));
end
ev_plot(out,panels,fullfile(res,[mdl '_response.png']),mdl,[0 p.Tstop]);
close_system(mdl,0);
end

% ----------------------------------------------------------------- cells
function cells(mdl, N)
E = 'fl_lib/Electrical/Electrical Elements/';
TH = 'fl_lib/Thermal/Thermal Elements/';
ev_add(mdl,[TH 'Thermal Reference'],'Thermal_Ref',[1500 1330 30 30]);
ev_add(mdl,'fl_lib/Thermal/Thermal Sources/Temperature Source','Ambient',[1640 1260 40 40],'temperature','Tamb');
ev_add(mdl,'nesl_utility/Solver Configuration','Solver_Config_Thermal',[1400 1330 40 30]);
ev_ssc(mdl,'Solver_Config_Thermal','port','Thermal_Ref','H');
for k = 1:N
    s = num2str(k); y = 100 + 190*(k-1);
    % true state of charge of this cell (plant)
    ev_from(mdl,['Fi' s],[30 y+45],['Ic' s]);
    ev_add(mdl,'simulink/Math Operations/Gain',['Coulomb' s],[110 y+40 70 30],'Gain','-1/(3600*Q)');
    ev_add(mdl,'simulink/Continuous/Integrator',['SOC_Int' s],[205 y+38 35 35],'InitialCondition',sprintf('SOC0(%d)',k), ...
        'LimitOutput','on','UpperSaturationLimit','1','LowerSaturationLimit','0');
    ev_add(mdl,'simulink/Lookup Tables/1-D Lookup Table',['OCV_Table' s],[270 y+38 50 35], ...
        'BreakpointsForDimension1','soc_bp','Table','ocv','ExtrapMethod','Clip');
    ev_goto(mdl,['Gs' s],[270 y],['SOC' s]);
    ev_s2ps(mdl,['OCV_PS' s],[350 y+46],'V');
    ev_sl(mdl,['Fi' s '/1'],['Coulomb' s '/1']); ev_sl(mdl,['Coulomb' s '/1'],['SOC_Int' s '/1']);
    ev_sl(mdl,['SOC_Int' s '/1'],['OCV_Table' s '/1']); ev_sl(mdl,['SOC_Int' s '/1'],['Gs' s '/1']);
    ev_sl(mdl,['OCV_Table' s '/1'],['OCV_PS' s '/1']);
    % cell circuit
    ev_add(mdl,'fl_lib/Electrical/Electrical Sources/Controlled Voltage Source',['OCV' s],[420 y+35 40 40]);
    ev_meas(mdl,'I',['Icell' s],[500 y+40],['Ic' s]);
    ev_add(mdl,[E 'Resistor'],['R0_' s],[680 y+42 40 30],'R','R0');
    ev_add(mdl,[E 'Resistor'],['R1_' s],[770 y+42 40 30],'R','R1');
    ev_add(mdl,[E 'Capacitor'],['C1_' s],[770 y+95 40 30],'c','C1','vc_specify','on','vc_priority','High','vc','0');
    ev_ssc(mdl,['OCV_PS' s],'output',['OCV' s],'vT');
    ev_ssc(mdl,['OCV' s],'p',['Icell' s],'p'); ev_ssc(mdl,['Icell' s],'n',['R0_' s],'p');
    ev_ssc(mdl,['R0_' s],'n',['R1_' s],'p'); ev_ssc(mdl,['C1_' s],'p',['R1_' s],'p');
    ev_ssc(mdl,['C1_' s],'n',['R1_' s],'n');
    if k > 1, ev_ssc(mdl,['OCV' s],'n',['R1_' num2str(k-1)],'n'); end
    % passive balancing branch
    ev_add(mdl,[E 'Resistor'],['R_bal' s],[890 y+42 40 30],'R','Rbal');
    ev_add(mdl,[E 'Switch'],['S_bal' s],[970 y+42 40 30],'R_closed','0.01','G_open','1e-8','Threshold','0.5');
    ev_from(mdl,['Fb' s],[880 y],['B' s]); ev_s2ps(mdl,['Bal_PS' s],[950 y],'1');
    ev_sl(mdl,['Fb' s '/1'],['Bal_PS' s '/1']); ev_ssc(mdl,['Bal_PS' s],'output',['S_bal' s],'vT');
    ev_ssc(mdl,['R_bal' s],'p',['R1_' s],'n'); ev_ssc(mdl,['R_bal' s],'n',['S_bal' s],'p');
    ev_ssc(mdl,['S_bal' s],'n',['OCV' s],'n');
    % cell voltage sensing
    ev_meas(mdl,'V',['Vcell' s],[1060 y+80],['V' s]);
    ev_ssc(mdl,['Vcell' s],'p',['R1_' s],'n'); ev_ssc(mdl,['Vcell' s],'n',['OCV' s],'n');
    % thermal network of the cell
    ev_from(mdl,['Fh' s],[1250 y+10],['Ic' s]);
    ev_add(mdl,'simulink/Math Operations/Math Function',['Sq' s],[1325 y+5 30 30],'Operator','square');
    ev_add(mdl,'simulink/Math Operations/Gain',['Loss' s],[1375 y+5 50 30],'Gain','R0+R1');
    ev_sl(mdl,['Fh' s '/1'],['Sq' s '/1']); ev_sl(mdl,['Sq' s '/1'],['Loss' s '/1']);
    hsrc = ['Loss' s '/1'];
    if k == 4
        ev_add(mdl,'simulink/Sources/Clock','Time_Q',[1250 y+60 25 25]);
        ev_add(mdl,'simulink/Lookup Tables/1-D Lookup Table','Internal_Short_Heat',[1320 y+55 50 35], ...
            'BreakpointsForDimension1','t_q','Table','v_q','InterpMethod','Flat','ExtrapMethod','Clip');
        ev_add(mdl,'simulink/Math Operations/Sum','Heat_Sum',[1450 y+8 25 25],'Inputs','++');
        ev_sl(mdl,'Time_Q/1','Internal_Short_Heat/1'); ev_sl(mdl,hsrc,'Heat_Sum/1');
        ev_sl(mdl,'Internal_Short_Heat/1','Heat_Sum/2'); hsrc = 'Heat_Sum/1';
    end
    ev_s2ps(mdl,['Heat_PS' s],[1500 y+12],'W'); ev_sl(mdl,hsrc,['Heat_PS' s '/1']);
    ev_add(mdl,'fl_lib/Thermal/Thermal Sources/Controlled Heat Flow Rate Source',['Q_cell' s],[1550 y+40 40 40]);
    ev_add(mdl,[TH 'Thermal Mass'],['Mass' s],[1640 y+20 40 40],'mass','mcell','sp_heat','cp', ...
        'T_specify','on','T_priority','High','T','Tamb');
    ev_add(mdl,[TH 'Convective Heat Transfer'],['Conv' s],[1720 y+60 40 40],'area','Acell','heat_tr_coeff','hconv');
    ev_add(mdl,'fl_lib/Thermal/Thermal Sensors/Temperature Sensor',['Tsens' s],[1640 y+100 40 40]);
    ev_ssc(mdl,['Heat_PS' s],'output',['Q_cell' s],'S');
    ev_ssc(mdl,['Q_cell' s],'A','Thermal_Ref','H'); ev_ssc(mdl,['Q_cell' s],'B',['Mass' s],'M');
    ev_ssc(mdl,['Conv' s],'A',['Mass' s],'M'); ev_ssc(mdl,['Conv' s],'B','Ambient','A');
    ev_ssc(mdl,['Tsens' s],'A',['Mass' s],'M'); ev_ssc(mdl,['Tsens' s],'B','Thermal_Ref','H');
    ev_p2s(mdl,['T_PS' s],[1720 y+130],'K'); ev_ssc(mdl,['Tsens' s],'T',['T_PS' s],'input');
    ev_add(mdl,'simulink/Math Operations/Bias',['degC' s],[1770 y+125 55 30],'Bias','-273.15');
    ev_goto(mdl,['Gt' s],[1850 y+130],['T' s]);
    ev_sl(mdl,['T_PS' s '/1'],['degC' s '/1']); ev_sl(mdl,['degC' s '/1'],['Gt' s '/1']);
end
end

% ------------------------------------------------------- pack, load, charger
function pack(mdl)
E = 'fl_lib/Electrical/Electrical Elements/';
CCS = 'fl_lib/Electrical/Electrical Sources/Controlled Current Source';
y = 1300;
ev_add(mdl,[E 'Switch'],'Main_Contactor',[420 y 40 30],'R_closed','0.002','G_open','1e-8','Threshold','0.5');
ev_from(mdl,'F_K',[330 y-50],'K'); ev_s2ps(mdl,'K_PS',[420 y-48],'1');
ev_sl(mdl,'F_K/1','K_PS/1'); ev_ssc(mdl,'K_PS','output','Main_Contactor','vT');
ev_meas(mdl,'I','Pack_Current',[520 y],'Ipack');
ev_meas(mdl,'V','Pack_Voltage',[300 y+80],'Vpack');
ev_add(mdl,[E 'Resistor'],'R_bus',[700 y+60 40 30],'R','1e4','Orientation','down');
ev_add(mdl,CCS,'Load',[820 y+60 40 40]);
ev_add(mdl,CCS,'Charger',[980 y+60 40 40]);
ev_ssc(mdl,'Main_Contactor','p','R1_6','n'); ev_ssc(mdl,'Main_Contactor','n','Pack_Current','p');
ev_ssc(mdl,'Pack_Voltage','p','R1_6','n'); ev_ssc(mdl,'Pack_Voltage','n','OCV1','n');
ev_ssc(mdl,'Pack_Current','n','R_bus','p'); ev_ssc(mdl,'R_bus','n','OCV1','n');
% current source arrow runs tail -> head
ev_ssc(mdl,'Load','tail','R_bus','p'); ev_ssc(mdl,'Load','head','OCV1','n');
ev_ssc(mdl,'Charger','tail','OCV1','n'); ev_ssc(mdl,'Charger','head','R_bus','p');
ev_add(mdl,'simulink/Sources/Clock','Time_P',[620 y+180 25 25]);
names = {'Load_Profile','t_load','i_load','Iload'; 'Charge_Request','t_chg','v_chg','chg'; ...
         'CV_Bypass_Fault','t_byp','v_byp','bypass'; 'Fault_Reset','t_rst','v_rst','rst'};
for i = 1:4
    ev_add(mdl,'simulink/Lookup Tables/1-D Lookup Table',names{i,1},[700 y+150+55*(i-1) 55 35], ...
        'BreakpointsForDimension1',names{i,2},'Table',names{i,3},'InterpMethod','Flat','ExtrapMethod','Clip');
    ev_sl(mdl,'Time_P/1',[names{i,1} '/1']);
    ev_goto(mdl,['G_' names{i,4}],[790 y+157+55*(i-1)],names{i,4});
    ev_sl(mdl,[names{i,1} '/1'],['G_' names{i,4} '/1']);
end
ev_from(mdl,'F_Iload',[830 y-10],'Iload'); ev_from(mdl,'F_K2',[830 y+20],'K');
ev_add(mdl,'simulink/Math Operations/Product','Load_Enable',[910 y-8 30 40]);
ev_s2ps(mdl,'Load_PS',[960 y],'A');
ev_sl(mdl,'F_Iload/1','Load_Enable/1'); ev_sl(mdl,'F_K2/1','Load_Enable/2');
ev_sl(mdl,'Load_Enable/1','Load_PS/1'); ev_ssc(mdl,'Load_PS','output','Load','iT');
ev_from(mdl,'F_Ichg',[1010 y],'Ichg'); ev_s2ps(mdl,'Chg_PS',[1090 y],'A');
ev_sl(mdl,'F_Ichg/1','Chg_PS/1'); ev_ssc(mdl,'Chg_PS','output','Charger','iT');
ev_solver(mdl,[40 1420],'OCV1','n','');
end

% -------------------------------------------------------------- BMS logic
function bms(mdl, N)
sys = [mdl '/BMS_Controller'];
add_block('built-in/Subsystem',sys,'Position',[2000 80 2160 720]);
V = arrayfun(@(k) sprintf('V%d',k),1:N,'UniformOutput',false);
T = arrayfun(@(k) sprintf('T%d',k),1:N,'UniformOutput',false);
in = [V {'Ipack'} T {'chg','bypass','rst'}];
out = [arrayfun(@(k) sprintf('B%d',k),1:N,'UniformOutput',false) {'K','Ichg','SOC_cc','SOC_ekf','fault'}];
for k = 1:numel(in)
    add_block('built-in/Inport',[sys '/in_' in{k}],'Position',[30 40+55*(k-1) 60 54+55*(k-1)]);
    ev_from(mdl,['Fc_' in{k}],[1900 80+38*(k-1)],in{k});
    ev_sl(mdl,['Fc_' in{k} '/1'],sprintf('BMS_Controller/%d',k));
end
for k = 1:numel(out)
    add_block('built-in/Outport',[sys '/' out{k}],'Position',[2000 40+60*(k-1) 2030 54+60*(k-1)]);
    ev_goto(mdl,['Gc_' out{k}],[2200 80+55*(k-1)],out{k});
    ev_sl(mdl,sprintf('BMS_Controller/%d',k),['Gc_' out{k} '/1']);
end
UD = 'simulink/Discrete/Unit Delay'; S = 'simulink/Math Operations/Sum';
P = 'simulink/Math Operations/Product'; G = 'simulink/Math Operations/Gain';
C = 'simulink/Sources/Constant'; LOG = 'simulink/Logic and Bit Operations/Logical Operator';
CMP = 'simulink/Logic and Bit Operations/Compare To Constant';
CONV = 'simulink/Signal Attributes/Data Type Conversion';
RN = 'simulink/Sources/Random Number';
% ---- measurement front end (sensor noise + one sample ADC delay)
for k = 1:N
    y = 40 + 55*(k-1); s = num2str(k);
    ev_add(sys,RN,['Nv' s],[90 y+20 30 22],'Variance','1e-6','Seed',num2str(10+k),'SampleTime','Ts');
    ev_add(sys,S,['Sv' s],[150 y-3 20 20],'Inputs','++');
    ev_add(sys,UD,['ADC_V' s],[200 y-8 35 30],'SampleTime','Ts','InitialCondition',sprintf('interp1(soc_bp,ocv,SOC0(%d))',k));
    ev_sl(sys,['in_V' s '/1'],['Sv' s '/1']); ev_sl(sys,['Nv' s '/1'],['Sv' s '/2']); ev_sl(sys,['Sv' s '/1'],['ADC_V' s '/1']);
    y2 = 40 + 55*(N+k);
    ev_add(sys,UD,['ADC_T' s],[200 y2-8 35 30],'SampleTime','Ts','InitialCondition','25');
    ev_sl(sys,['in_T' s '/1'],['ADC_T' s '/1']);
end
y = 40 + 55*N;
ev_add(sys,RN,'Ni',[90 y+20 30 22],'Mean','Ibias','Variance','4e-4','Seed','41','SampleTime','Ts');
ev_add(sys,S,'Si',[150 y-3 20 20],'Inputs','++');
ev_add(sys,UD,'ADC_I',[200 y-8 35 30],'SampleTime','Ts');
ev_sl(sys,'in_Ipack/1','Si/1'); ev_sl(sys,'Ni/1','Si/2'); ev_sl(sys,'Si/1','ADC_I/1');
% ---- pack statistics
ev_add(sys,'simulink/Signal Routing/Mux','Vmux',[290 40 5 330],'Inputs',num2str(N));
ev_add(sys,'simulink/Signal Routing/Mux','Tmux',[290 420 5 330],'Inputs',num2str(N));
for k = 1:N
    ev_sl(sys,sprintf('ADC_V%d/1',k),sprintf('Vmux/%d',k)); ev_sl(sys,sprintf('ADC_T%d/1',k),sprintf('Tmux/%d',k));
end
ev_add(sys,'simulink/Math Operations/MinMax','Vmax',[330 80 35 30],'Function','max','Inputs','1');
ev_add(sys,'simulink/Math Operations/MinMax','Vmin',[330 140 35 30],'Function','min','Inputs','1');
ev_add(sys,'simulink/Math Operations/MinMax','Tmax',[330 560 35 30],'Function','max','Inputs','1');
ev_sl(sys,'Vmux/1','Vmax/1'); ev_sl(sys,'Vmux/1','Vmin/1'); ev_sl(sys,'Tmux/1','Tmax/1');
% ---- protection: debounce, latch, contactor
faults = {'OV','Vmax/1','>','OV',1; 'UV','Vmin/1','<','UV',2; 'OCd','ADC_I/1','>','OCd',4; ...
          'OCc','ADC_I/1','<','OCc',8; 'OT','Tmax/1','>','OT',16};
ev_add(sys,S,'Fault_Code',[1000 120 30 150],'Inputs','+++++');
ev_add(sys,LOG,'Any_Fault',[1000 320 35 150],'Operator','OR','Inputs','5');
for i = 1:5
    n = faults{i,1}; y = 80 + 110*(i-1);
    ev_add(sys,CMP,['Is_' n],[420 y 60 30],'relop',faults{i,3},'const',faults{i,4});
    ev_add(sys,CONV,['Num_' n],[500 y 55 30],'OutDataTypeStr','double');
    ev_add(sys,C,['One_' n],[500 y+45 25 20],'Value','1');
    ev_add(sys,S,['Inc_' n],[580 y+5 20 20],'Inputs','++');
    ev_add(sys,P,['Cnt_' n],[620 y 30 30]);
    ev_add(sys,UD,['Mem_' n],[620 y+45 35 28],'SampleTime','Ts');
    ev_add(sys,CMP,['Trip_' n],[680 y 70 30],'relop','>=','const','Tdel/Ts');
    ev_add(sys,LOG,['Set_' n],[775 y 30 40],'Operator','OR');
    ev_add(sys,LOG,['Latch_' n],[830 y 30 40],'Operator','AND');
    ev_add(sys,UD,['Held_' n],[830 y+55 35 28],'SampleTime','Ts','InitialCondition','false');
    ev_add(sys,CONV,['L_' n],[890 y+5 55 30],'OutDataTypeStr','double');
    ev_add(sys,G,['W_' n],[950 y+50 30 22],'Gain',num2str(faults{i,5}));
    ev_sl(sys,faults{i,2},['Is_' n '/1']); ev_sl(sys,['Is_' n '/1'],['Num_' n '/1']);
    ev_sl(sys,['One_' n '/1'],['Inc_' n '/2']); ev_sl(sys,['Mem_' n '/1'],['Inc_' n '/1']);
    ev_sl(sys,['Inc_' n '/1'],['Cnt_' n '/1']); ev_sl(sys,['Num_' n '/1'],['Cnt_' n '/2']);
    ev_sl(sys,['Cnt_' n '/1'],['Mem_' n '/1']); ev_sl(sys,['Cnt_' n '/1'],['Trip_' n '/1']);
    ev_sl(sys,['Trip_' n '/1'],['Set_' n '/1']); ev_sl(sys,['Held_' n '/1'],['Set_' n '/2']);
    ev_sl(sys,['Set_' n '/1'],['Latch_' n '/1']); ev_sl(sys,['Latch_' n '/1'],['Held_' n '/1']);
    ev_sl(sys,['Latch_' n '/1'],['L_' n '/1']); ev_sl(sys,['L_' n '/1'],['W_' n '/1']);
    ev_sl(sys,['W_' n '/1'],sprintf('Fault_Code/%d',i)); ev_sl(sys,['Latch_' n '/1'],sprintf('Any_Fault/%d',i));
end
ev_add(sys,CMP,'No_Reset',[700 660 60 30],'relop','<','const','0.5');
ev_sl(sys,'in_rst/1','No_Reset/1');
for i = 1:5, ev_sl(sys,'No_Reset/1',['Latch_' faults{i,1} '/2']); end
ev_add(sys,LOG,'Close_Contactor',[1060 380 35 30],'Operator','NOT');
ev_add(sys,CONV,'K_num',[1120 380 55 30],'OutDataTypeStr','double');
ev_sl(sys,'Any_Fault/1','Close_Contactor/1'); ev_sl(sys,'Close_Contactor/1','K_num/1');
ev_sl(sys,'K_num/1','K/1'); ev_sl(sys,'Fault_Code/1','fault/1');
% ---- CC-CV charger control
ev_add(sys,C,'V_CV',[420 700 40 25],'Value','Vcv');
ev_add(sys,S,'V_headroom',[490 705 20 20],'Inputs','+-');
ev_add(sys,'simulink/Discrete/Discrete PID Controller','CV_PI',[540 695 50 40],'Controller','PI','P','Kp_chg','I','Ki_chg', ...
    'SampleTime','Ts','LimitOutput','on','UpperSaturationLimit','Icc','LowerSaturationLimit','0','AntiWindupMode','clamping');
ev_add(sys,C,'I_forced',[540 760 40 25],'Value','Icc');
ev_add(sys,'simulink/Signal Routing/Switch','Bypass_Switch',[640 700 30 80],'Criteria','u2 > Threshold','Threshold','0.5');
ev_add(sys,P,'Charge_Gate',[1200 700 30 70],'Inputs','3');
ev_sl(sys,'V_CV/1','V_headroom/1'); ev_sl(sys,'Vmax/1','V_headroom/2'); ev_sl(sys,'V_headroom/1','CV_PI/1');
ev_sl(sys,'I_forced/1','Bypass_Switch/1'); ev_sl(sys,'in_bypass/1','Bypass_Switch/2'); ev_sl(sys,'CV_PI/1','Bypass_Switch/3');
ev_sl(sys,'Bypass_Switch/1','Charge_Gate/1'); ev_sl(sys,'in_chg/1','Charge_Gate/2'); ev_sl(sys,'K_num/1','Charge_Gate/3');
ev_sl(sys,'Charge_Gate/1','Ichg/1');
% ---- passive balancing (only while resting or charging)
ev_add(sys,CMP,'Not_Discharging',[420 830 70 30],'relop','<','const','0.2');
ev_sl(sys,'ADC_I/1','Not_Discharging/1');
for k = 1:N
    y = 880 + 70*(k-1); s = num2str(k);
    ev_add(sys,S,['dV' s],[420 y 20 20],'Inputs','+-');
    ev_add(sys,'simulink/Discontinuities/Relay',['Bal_Hyst' s],[480 y-8 40 35], ...
        'OnSwitchValue','0.013','OffSwitchValue','0.004','OnOutputValue','1','OffOutputValue','0');
    ev_add(sys,CONV,['Bal_Req' s],[550 y-5 55 28],'OutDataTypeStr','boolean');
    ev_add(sys,CMP,['High_Enough' s],[550 y+30 60 25],'relop','>','const','3.6');
    ev_add(sys,LOG,['Bal_AND' s],[650 y 30 45],'Operator','AND','Inputs','3');
    ev_add(sys,CONV,['Bal_Num' s],[720 y+8 55 28],'OutDataTypeStr','double');
    ev_sl(sys,['ADC_V' s '/1'],['dV' s '/1']); ev_sl(sys,'Vmin/1',['dV' s '/2']);
    ev_sl(sys,['dV' s '/1'],['Bal_Hyst' s '/1']); ev_sl(sys,['Bal_Hyst' s '/1'],['Bal_Req' s '/1']);
    ev_sl(sys,['ADC_V' s '/1'],['High_Enough' s '/1']);
    ev_sl(sys,['Bal_Req' s '/1'],['Bal_AND' s '/1']); ev_sl(sys,['High_Enough' s '/1'],['Bal_AND' s '/2']);
    ev_sl(sys,'Not_Discharging/1',['Bal_AND' s '/3']); ev_sl(sys,['Bal_AND' s '/1'],['Bal_Num' s '/1']);
    ev_sl(sys,['Bal_Num' s '/1'],['B' s '/1']);
end
% ---- SOC estimator 1 : coulomb counting (starts from a wrong guess)
x = 1250;
ev_add(sys,G,'CC_Gain',[x 880 90 30],'Gain','-Ts/(3600*Q)');
ev_add(sys,S,'CC_Sum',[x+120 885 20 20],'Inputs','++');
ev_add(sys,UD,'CC_State',[x+120 940 35 28],'SampleTime','Ts','InitialCondition','soc_guess');
ev_sl(sys,'ADC_I/1','CC_Gain/1'); ev_sl(sys,'CC_Gain/1','CC_Sum/1'); ev_sl(sys,'CC_State/1','CC_Sum/2');
ev_sl(sys,'CC_Sum/1','CC_State/1'); ev_sl(sys,'CC_Sum/1','SOC_cc/1');
% ---- SOC estimator 2 : Extended Kalman Filter on cell 1
y = 1100;
ev_add(sys,UD,'I_prev',[x y+80 35 28],'SampleTime','Ts');
ev_add(sys,G,'RC_a',[x y 90 28],'Gain','exp(-Ts/(R1*C1))');
ev_add(sys,G,'RC_b',[x y+40 90 28],'Gain','R1*(1-exp(-Ts/(R1*C1)))');
ev_add(sys,S,'V1_est',[x+130 y+10 20 20],'Inputs','++');
ev_add(sys,UD,'V1_State',[x+130 y-45 35 28],'SampleTime','Ts');
ev_sl(sys,'ADC_I/1','I_prev/1'); ev_sl(sys,'V1_State/1','RC_a/1'); ev_sl(sys,'I_prev/1','RC_b/1');
ev_sl(sys,'RC_a/1','V1_est/1'); ev_sl(sys,'RC_b/1','V1_est/2'); ev_sl(sys,'V1_est/1','V1_State/1');
ev_add(sys,UD,'SOC_State',[x y+150 35 28],'SampleTime','Ts','InitialCondition','soc_guess');
ev_add(sys,G,'Pred_Gain',[x y+200 90 28],'Gain','Ts/(3600*Q)');
ev_add(sys,S,'SOC_pred',[x+130 y+165 20 20],'Inputs','+-');
ev_sl(sys,'I_prev/1','Pred_Gain/1'); ev_sl(sys,'SOC_State/1','SOC_pred/1'); ev_sl(sys,'Pred_Gain/1','SOC_pred/2');
ev_add(sys,UD,'P_State',[x y+260 35 28],'SampleTime','Ts','InitialCondition','P0');
ev_add(sys,'simulink/Math Operations/Bias','P_pred',[x+70 y+260 50 28],'Bias','Qk');
ev_sl(sys,'P_State/1','P_pred/1');
LUT = 'simulink/Lookup Tables/1-D Lookup Table';
ev_add(sys,LUT,'OCV_Model',[x+220 y+150 50 35],'BreakpointsForDimension1','soc_bp','Table','ocv','ExtrapMethod','Clip');
ev_add(sys,LUT,'H_Slope',[x+220 y+210 50 35],'BreakpointsForDimension1','soc_bp','Table','docv','ExtrapMethod','Clip');
ev_sl(sys,'SOC_pred/1','OCV_Model/1'); ev_sl(sys,'SOC_pred/1','H_Slope/1');
ev_add(sys,G,'R0_drop',[x+220 y+80 50 28],'Gain','R0');
ev_add(sys,S,'V_pred',[x+330 y+120 20 60],'Inputs','+--');
ev_add(sys,S,'Innovation',[x+400 y+120 20 20],'Inputs','+-');
ev_sl(sys,'ADC_I/1','R0_drop/1'); ev_sl(sys,'OCV_Model/1','V_pred/1'); ev_sl(sys,'R0_drop/1','V_pred/2'); ev_sl(sys,'V1_est/1','V_pred/3');
ev_sl(sys,'ADC_V1/1','Innovation/1'); ev_sl(sys,'V_pred/1','Innovation/2');
ev_add(sys,P,'PH',[x+330 y+230 30 40]);
ev_add(sys,P,'HPH',[x+390 y+240 30 40]);
ev_add(sys,'simulink/Math Operations/Bias','S_cov',[x+450 y+247 50 28],'Bias','Rk');
ev_add(sys,P,'K_gain',[x+530 y+230 30 40],'Inputs','*/');
ev_sl(sys,'P_pred/1','PH/1'); ev_sl(sys,'H_Slope/1','PH/2'); ev_sl(sys,'PH/1','HPH/1'); ev_sl(sys,'H_Slope/1','HPH/2');
ev_sl(sys,'HPH/1','S_cov/1'); ev_sl(sys,'PH/1','K_gain/1'); ev_sl(sys,'S_cov/1','K_gain/2');
ev_add(sys,P,'Correction',[x+600 y+150 30 40]);
ev_add(sys,S,'SOC_corr',[x+660 y+165 20 20],'Inputs','++');
ev_add(sys,'simulink/Discontinuities/Saturation','SOC_Limit',[x+710 y+160 35 30],'UpperLimit','1','LowerLimit','0');
ev_sl(sys,'K_gain/1','Correction/1'); ev_sl(sys,'Innovation/1','Correction/2');
ev_sl(sys,'SOC_pred/1','SOC_corr/1'); ev_sl(sys,'Correction/1','SOC_corr/2'); ev_sl(sys,'SOC_corr/1','SOC_Limit/1');
ev_sl(sys,'SOC_Limit/1','SOC_State/1'); ev_sl(sys,'SOC_Limit/1','SOC_ekf/1');
ev_add(sys,P,'KH',[x+600 y+290 30 40]);
ev_add(sys,C,'Unity',[x+600 y+350 25 20],'Value','1');
ev_add(sys,S,'One_minus_KH',[x+660 y+310 20 20],'Inputs','+-');
ev_add(sys,P,'P_new',[x+710 y+290 30 40]);
ev_sl(sys,'K_gain/1','KH/1'); ev_sl(sys,'H_Slope/1','KH/2'); ev_sl(sys,'Unity/1','One_minus_KH/1');
ev_sl(sys,'KH/1','One_minus_KH/2'); ev_sl(sys,'One_minus_KH/1','P_new/1'); ev_sl(sys,'P_pred/1','P_new/2');
ev_sl(sys,'P_new/1','P_State/1');
end
