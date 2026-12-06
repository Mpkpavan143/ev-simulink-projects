function build_P02(list)
%BUILD_P02 Closed-loop interleaved DC-DC converters (voltage + current loops)
%  boost2 : 2-phase interleaved boost 200 V -> 480 V, 10 kW (+50% load step)
%  buck3  : 3-phase interleaved buck  480 V -> 200 V, 10 kW (+50% load step)
%  bidir2 : 2-phase bidirectional 200 V battery <-> 480 V bus (drive/regen)
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here,'..','common'));
cd(here)
res = fullfile(here,'results'); if ~isfolder(res), mkdir(res); end
logFile = fullfile(res,'build_log.txt');
if nargin < 1, list = {'boost2','buck3','bidir2'}; end
if isfile(logFile), delete(logFile); end
for i = 1:numel(list)
    ev_run(['ilc_' list{i}], @() one(list{i},res), logFile);
end
disp('BUILD_P02 DONE')
end

function msg = one(kind, res)
mdl = ['ilc_' kind];
p.fsw = 20000; p.Tstop = 0.2; p.tstep = 0.12; p.tramp = 0.03;
switch kind
    case 'boost2'
        p.N = 2; p.Vin = 200; p.Vref = 480; p.L = 500e-6; p.rL = 0.05; p.C = 1000e-6;
        p.Rload = 23; p.Rstep = 46; p.Ts = 1/(p.fsw*120);
        p.Kpi = 0.01; p.Kii = 10; p.Kpv = 1.5; p.Kiv = 150; p.Imax = 130; p.Imin = 0;
        p.ref_t = [0 p.tramp]; p.ref_v = [p.Vin p.Vref];
        p.ff_t = p.ref_t; p.ff_d = 1 - p.Vin./p.ref_v; p.Vc0 = p.Vin;
    case 'buck3'
        p.N = 3; p.Vin = 480; p.Vref = 200; p.L = 400e-6; p.rL = 0.05; p.C = 470e-6;
        p.Rload = 4; p.Rstep = 8; p.Ts = 1/(p.fsw*240);
        p.Kpi = 0.008; p.Kii = 7.5; p.Kpv = 1.5; p.Kiv = 450; p.Imax = 110; p.Imin = 0;
        p.ref_t = [0 p.tramp]; p.ref_v = [0 p.Vref];
        p.ff_t = p.ref_t; p.ff_d = p.ref_v/p.Vin; p.Vc0 = 0;
    case 'bidir2'
        p.N = 2; p.Vin = 200; p.Vref = 480; p.L = 500e-6; p.rL = 0.05; p.C = 1000e-6;
        p.Ibus = 20; p.Ts = 1/(p.fsw*120); p.Rbat = 0.05;
        p.Kpi = 0.01; p.Kii = 10; p.Kpv = 1.5; p.Kiv = 150; p.Imax = 130; p.Imin = -130;
        p.ref_t = [0 p.tramp]; p.ref_v = [p.Vref p.Vref];
        p.ff_t = p.ref_t; p.ff_d = 1 - p.Vin./p.ref_v; p.Vc0 = p.Vref;
        p.load_t = [0 0.04 0.041 p.tstep p.tstep+0.001 p.Tstop];
        p.load_i = [0 0 p.Ibus p.Ibus -p.Ibus -p.Ibus];
end
ev_new(mdl, p.Tstop, p.Ts);
ev_vars(mdl, p);
power_circuit(mdl, kind, p.N);
controller(mdl, kind, p.N);
iL = arrayfun(@(k) sprintf('IL%d',k), 1:p.N, 'UniformOutput', false);
ev_scope(mdl,'Scope_Voltage_Current',[1450 80],{{'Vref','Vo'},iL,'Iin'});
tags = [{'Vo','Vref','Iin','Io'}, iL, {'d1','g1','g2'}];
ev_log(mdl,[1400 400],tags,4);
ev_title(mdl,[550 20],sprintf('Closed-loop interleaved converter : %s',kind));
ev_finish(mdl,res);
out = sim(mdl);
[t,vo] = ev_get(out,'Vo'); [~,iin] = ev_get(out,'Iin'); [~,i1] = ev_get(out,'IL1'); [~,i2] = ev_get(out,'IL2');
a = t > p.tstep-0.01 & t < p.tstep; b = t > p.Tstop-0.01;
[~,io] = ev_get(out,'Io');
if strcmp(kind,'buck3'), itot = io; else, itot = iin; end   % total inductor current
msg = sprintf(['before step: Vo=%.2f V, Vo ripple=%.2f Vpp, phase ripple=%.1f App, total inductor current ripple=%.1f App | ' ...
    'end: Vo=%.2f V, IL1=%.2f A, IL2=%.2f A | worst dip/peak after step: %.1f / %.1f V'], ...
    mean(vo(a)), pp(vo(a)), pp(i1(a)), pp(itot(a)), mean(vo(b)), mean(i1(b)), mean(i2(b)), ...
    min(vo(t>p.tstep)), max(vo(t>p.tstep)));
ev_plot(out,{{'Vref','Vo'},iL,'Iin','Io'},fullfile(res,[mdl '_response.png']),mdl,[0 p.Tstop]);
if strcmp(kind,'buck3'), tn = 'Io'; else, tn = 'Iin'; end
ev_plot(out,{{'g1','g2'},iL,tn},fullfile(res,[mdl '_ripple.png']),[mdl ' : 180/120 degree interleaving'],[p.tstep-0.0003 p.tstep-0.0001]);
close_system(mdl,0);
end

function r = pp(x), r = max(x) - min(x); end

% ------------------------------------------------------------------ circuit
function power_circuit(mdl, kind, N)
MOS = 'ee_lib/Semiconductors & Converters/MOSFET (Ideal, Switching)';
DIO = 'ee_lib/Semiconductors & Converters/Diode';
RES = 'fl_lib/Electrical/Electrical Elements/Resistor';
IND = 'fl_lib/Electrical/Electrical Elements/Inductor';
CAP = 'fl_lib/Electrical/Electrical Elements/Capacitor';
VDC = 'fl_lib/Electrical/Electrical Sources/DC Voltage Source';
SWT = 'fl_lib/Electrical/Electrical Elements/Switch';
ev_add(mdl,VDC,'Source',[40 260 40 40],'v0','Vin','Orientation','down');
ev_meas(mdl,'I','Iin_Sensor',[110 70],'Iin');
if strcmp(kind,'bidir2')
    ev_add(mdl,RES,'R_battery',[60 160 30 30],'R','Rbat');
    ev_ssc(mdl,'Source','p','R_battery','p');
    ev_ssc(mdl,'R_battery','n','Iin_Sensor','p');
else
    ev_ssc(mdl,'Source','p','Iin_Sensor','p');
end
% output side
ev_add(mdl,CAP,'C_out',[960 260 40 40],'c','C','r','0.005','vc_specify','on','vc_priority','High','vc','Vc0','Orientation','down');
ev_meas(mdl,'V','Vo_Sensor',[1040 330],'Vo');
ev_meas(mdl,'I','Io_Sensor',[960 90],'Io');
for k = 1:N
    y = 110 + 220*(k-1);
    L = sprintf('L%d',k); S = sprintf('IL%d_Sensor',k);
    ev_add(mdl,IND,L,[260 y 40 30],'l','L','r','rL');
    ev_meas(mdl,'I',S,[340 y],sprintf('IL%d',k));
    switch kind
        case 'boost2'
            Q = sprintf('Q%d',k); D = sprintf('D%d',k);
            ev_add(mdl,MOS,Q,[560 y+70 40 60],'Rds','0.01','Vth','0.5');
            ev_add(mdl,DIO,D,[660 y 40 30],'Vf','0.8','Ron','0.01');
            gate(mdl,Q,[440 y+75],sprintf('g%d',k));
            ev_ssc(mdl,'Iin_Sensor','n',L,'p'); ev_ssc(mdl,L,'n',S,'p');
            ev_ssc(mdl,S,'n',Q,'D'); ev_ssc(mdl,Q,'S','Source','n');
            ev_ssc(mdl,S,'n',D,'p'); ev_ssc(mdl,D,'n','Io_Sensor','p');
        case 'buck3'
            Q = sprintf('Q%d',k); D = sprintf('D%d',k);
            ev_add(mdl,MOS,Q,[200 y-60 40 60],'Rds','0.01','Vth','0.5');
            ev_add(mdl,DIO,D,[270 y+80 40 30],'Vf','0.8','Ron','0.01','Orientation','up');
            gate(mdl,Q,[80 y-55],sprintf('g%d',k));
            ev_ssc(mdl,'Iin_Sensor','n',Q,'D'); ev_ssc(mdl,Q,'S',L,'p');
            ev_ssc(mdl,D,'n',Q,'S'); ev_ssc(mdl,D,'p','Source','n');
            ev_ssc(mdl,L,'n',S,'p'); ev_ssc(mdl,S,'n','Io_Sensor','p');
        case 'bidir2'
            QL = sprintf('QL%d',k); QH = sprintf('QH%d',k);
            ev_add(mdl,MOS,QL,[560 y+70 40 60],'Rds','0.01','Vth','0.5');
            ev_add(mdl,MOS,QH,[700 y-20 40 60],'Rds','0.01','Vth','0.5');
            gate(mdl,QL,[440 y+75],sprintf('g%d',k));
            gate(mdl,QH,[590 y-15],sprintf('gh%d',k));
            ev_ssc(mdl,'Iin_Sensor','n',L,'p'); ev_ssc(mdl,L,'n',S,'p');
            ev_ssc(mdl,S,'n',QL,'D'); ev_ssc(mdl,QL,'S','Source','n');
            ev_ssc(mdl,S,'n',QH,'S'); ev_ssc(mdl,QH,'D','Io_Sensor','p');
    end
end
ev_ssc(mdl,'Io_Sensor','n','C_out','p'); ev_ssc(mdl,'C_out','n','Source','n');
ev_ssc(mdl,'Vo_Sensor','p','C_out','p'); ev_ssc(mdl,'Vo_Sensor','n','Source','n');
% NOTE: Io is the current entering the output capacitor + load node
if strcmp(kind,'bidir2')
    ev_add(mdl,'fl_lib/Electrical/Electrical Sources/Controlled Current Source','Drive_Regen_Load',[1150 260 40 40],'Orientation','down');
    ev_add(mdl,'simulink/Sources/Clock','Time_L',[1060 190 25 25]);
    ev_add(mdl,'simulink/Lookup Tables/1-D Lookup Table','Bus_Current_Profile',[1100 185 50 35], ...
        'BreakpointsForDimension1','load_t','Table','load_i','ExtrapMethod','Clip');
    ev_s2ps(mdl,'Load_PS',[1180 195],'A');
    ev_sl(mdl,'Time_L/1','Bus_Current_Profile/1'); ev_sl(mdl,'Bus_Current_Profile/1','Load_PS/1');
    ev_ssc(mdl,'Load_PS','output','Drive_Regen_Load','iT');
    % arrow of the source: tail -> head, so tail on bus+ draws current from the bus
    ev_ssc(mdl,'Drive_Regen_Load','tail','C_out','p');
    ev_ssc(mdl,'Drive_Regen_Load','head','Source','n');
else
    ev_add(mdl,RES,'R_load',[1120 260 40 40],'R','Rload','Orientation','down');
    ev_add(mdl,RES,'R_extra',[1220 300 40 40],'R','Rstep','Orientation','down');
    ev_add(mdl,SWT,'Load_Step_Switch',[1220 220 40 40],'R_closed','0.001','Orientation','down');
    ev_add(mdl,'simulink/Sources/Step','Step_Time',[1140 160 30 30],'Time','tstep','Before','0','After','1','SampleTime','Ts');
    ev_s2ps(mdl,'Step_PS',[1190 166],'1');
    ev_sl(mdl,'Step_Time/1','Step_PS/1');
    ev_ssc(mdl,'Step_PS','output','Load_Step_Switch','vT');
    ev_ssc(mdl,'R_load','p','C_out','p'); ev_ssc(mdl,'R_load','n','Source','n');
    ev_ssc(mdl,'Load_Step_Switch','p','C_out','p');
    ev_ssc(mdl,'Load_Step_Switch','n','R_extra','p'); ev_ssc(mdl,'R_extra','n','Source','n');
end
ev_solver(mdl,[40 520],'Source','n','Ts');
end

function gate(mdl, sw, pos, tag)
ev_from(mdl,['G_' sw],pos,tag);
ev_s2ps(mdl,['C_' sw],[pos(1)+70 pos(2)+1],'V');
ev_sl(mdl,['G_' sw '/1'],['C_' sw '/1']);
ev_ssc(mdl,['C_' sw],'output',sw,'G');
end

% --------------------------------------------------------------- controller
function controller(mdl, kind, N)
sys = [mdl '/Controller'];
add_block('built-in/Subsystem',sys,'Position',[400 800 580 800+40*(N+1)]);
bidir = strcmp(kind,'bidir2');
add_block('built-in/Inport',[sys '/Vo'],'Position',[30 100 60 114]);
for k = 1:N
    add_block('built-in/Inport',[sys sprintf('/IL%d',k)],'Position',[30 220+150*(k-1) 60 234+150*(k-1)]);
end
names = arrayfun(@(k) sprintf('g%d',k),1:N,'UniformOutput',false);
if bidir, names = [names, arrayfun(@(k) sprintf('gh%d',k),1:N,'UniformOutput',false)]; end
names = [names, {'Vref','d1'}];
for k = 1:numel(names)
    add_block('built-in/Outport',[sys '/' names{k}],'Position',[1150 40+60*(k-1) 1180 54+60*(k-1)]);
    ev_goto(mdl,['Go_' names{k}],[640 800+32*(k-1)],names{k});
    ev_sl(mdl,sprintf('Controller/%d',k),['Go_' names{k} '/1']);
end
tags = [{'Vo'}, arrayfun(@(k) sprintf('IL%d',k),1:N,'UniformOutput',false)];
for k = 1:numel(tags)
    ev_from(mdl,['Fb_' tags{k}],[300 800+35*(k-1)],tags{k});
    ev_sl(mdl,['Fb_' tags{k} '/1'],sprintf('Controller/%d',k));
end
PID = 'simulink/Continuous/PID Controller';
LUT = 'simulink/Lookup Tables/1-D Lookup Table';
ev_add(sys,'simulink/Sources/Clock','Time',[30 20 25 25]);
ev_add(sys,LUT,'Vref_SoftStart',[110 15 50 35],'BreakpointsForDimension1','ref_t','Table','ref_v','ExtrapMethod','Clip');
ev_add(sys,LUT,'Duty_FeedForward',[110 160 50 35],'BreakpointsForDimension1','ff_t','Table','ff_d','ExtrapMethod','Clip');
ev_add(sys,'simulink/Discrete/Unit Delay','Vo_ADC',[110 92 35 30],'SampleTime','Ts','InitialCondition','Vc0');
ev_add(sys,'simulink/Math Operations/Sum','V_Error',[220 60 25 25],'Inputs','+-');
ev_add(sys,PID,'Voltage_PI',[280 52 50 40],'Controller','PI','P','Kpv','I','Kiv', ...
    'LimitOutput','on','UpperSaturationLimit','Imax','LowerSaturationLimit','Imin','AntiWindupMode','clamping');
ev_add(sys,'simulink/Math Operations/Gain','Share_Current',[370 57 45 30],'Gain','1/N');
ev_sl(sys,'Time/1','Vref_SoftStart/1'); ev_sl(sys,'Time/1','Duty_FeedForward/1');
ev_sl(sys,'Vref_SoftStart/1','V_Error/1'); ev_sl(sys,'Vo/1','Vo_ADC/1'); ev_sl(sys,'Vo_ADC/1','V_Error/2');
ev_sl(sys,'V_Error/1','Voltage_PI/1'); ev_sl(sys,'Voltage_PI/1','Share_Current/1');
ev_sl(sys,'Vref_SoftStart/1',sprintf('Vref/1'));
for k = 1:N
    y = 220 + 150*(k-1); s = num2str(k);
    ev_add(sys,'simulink/Discrete/Unit Delay',['Delay' s],[100 y-8 35 30],'SampleTime','Ts');
    ev_add(sys,'simulink/Discrete/Zero-Order Hold',['ADC' s],[170 y-8 35 30], ...
        'SampleTime',sprintf('[1/fsw, %d/(N*fsw)]',k-1));
    ev_add(sys,'simulink/Math Operations/Sum',['I_Error' s],[260 y-5 25 25],'Inputs','+-');
    ev_add(sys,PID,['Current_PI' s],[320 y-12 50 40],'Controller','PI','P','Kpi','I','Kii', ...
        'LimitOutput','on','UpperSaturationLimit','0.4','LowerSaturationLimit','-0.4','AntiWindupMode','clamping');
    ev_add(sys,'simulink/Math Operations/Sum',['Add_FF' s],[420 y-5 25 25],'Inputs','++');
    ev_add(sys,'simulink/Discontinuities/Saturation',['Duty_Limit' s],[480 y-8 35 30],'UpperLimit','0.95','LowerLimit','0');
    % phase-shifted triangular carrier : shift = (k-1)/N of a switching period
    ev_add(sys,'simulink/Sources/Repeating Sequence',['Saw' s],[330 y+55 50 35], ...
        'rep_seq_t','[0 1]/fsw','rep_seq_y','[0 1]');
    ev_add(sys,'simulink/Sources/Constant',['Shift' s],[330 y+100 50 22],'Value',sprintf('%d/N',k-1));
    ev_add(sys,'simulink/Math Operations/Sum',['Shifted' s],[420 y+65 25 25],'Inputs','+-');
    ev_add(sys,'simulink/Sources/Constant',['One' s],[420 y+105 25 22],'Value','1');
    ev_add(sys,'simulink/Math Operations/Math Function',['Wrap' s],[480 y+62 35 35],'Operator','mod');
    ev_add(sys,'simulink/Math Operations/Gain',['Two' s],[540 y+65 30 28],'Gain','2');
    ev_add(sys,'simulink/Math Operations/Bias',['MinusOne' s],[590 y+65 30 28],'Bias','-1');
    ev_add(sys,'simulink/Math Operations/Abs',['Triangle' s],[640 y+65 30 28]);
    ev_add(sys,'simulink/Logic and Bit Operations/Relational Operator',['PWM' s],[730 y 35 35],'Operator','>');
    ev_add(sys,'simulink/Signal Attributes/Data Type Conversion',['Gate' s],[830 y+2 60 30],'OutDataTypeStr','double');
    ev_sl(sys,sprintf('IL%d/1',k),['Delay' s '/1']); ev_sl(sys,['Delay' s '/1'],['ADC' s '/1']);
    ev_sl(sys,'Share_Current/1',['I_Error' s '/1']); ev_sl(sys,['ADC' s '/1'],['I_Error' s '/2']);
    ev_sl(sys,['I_Error' s '/1'],['Current_PI' s '/1']); ev_sl(sys,['Current_PI' s '/1'],['Add_FF' s '/1']);
    ev_sl(sys,'Duty_FeedForward/1',['Add_FF' s '/2']); ev_sl(sys,['Add_FF' s '/1'],['Duty_Limit' s '/1']);
    ev_sl(sys,['Saw' s '/1'],['Shifted' s '/1']); ev_sl(sys,['Shift' s '/1'],['Shifted' s '/2']);
    ev_sl(sys,['Shifted' s '/1'],['Wrap' s '/1']); ev_sl(sys,['One' s '/1'],['Wrap' s '/2']);
    ev_sl(sys,['Wrap' s '/1'],['Two' s '/1']); ev_sl(sys,['Two' s '/1'],['MinusOne' s '/1']);
    ev_sl(sys,['MinusOne' s '/1'],['Triangle' s '/1']);
    ev_sl(sys,['Duty_Limit' s '/1'],['PWM' s '/1']); ev_sl(sys,['Triangle' s '/1'],['PWM' s '/2']);
    ev_sl(sys,['PWM' s '/1'],['Gate' s '/1']); ev_sl(sys,['Gate' s '/1'],sprintf('g%d/1',k));
    if bidir
        ev_add(sys,'simulink/Logic and Bit Operations/Logical Operator',['Not' s],[830 y+50 35 30],'Operator','NOT');
        ev_add(sys,'simulink/Signal Attributes/Data Type Conversion',['GateH' s],[920 y+50 60 30],'OutDataTypeStr','double');
        ev_sl(sys,['PWM' s '/1'],['Not' s '/1']); ev_sl(sys,['Not' s '/1'],['GateH' s '/1']);
        ev_sl(sys,['GateH' s '/1'],sprintf('gh%d/1',k));
    end
end
ev_sl(sys,'Duty_Limit1/1','d1/1');
end
