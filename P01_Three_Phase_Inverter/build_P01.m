function build_P01(list)
%BUILD_P01 Build, simulate and check the three-phase inverter models.
%  build_P01            -> all methods
%  build_P01({'spwm'})  -> selected methods
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here,'..','common'));
cd(here)
res = fullfile(here,'results'); if ~isfolder(res), mkdir(res); end
logFile = fullfile(res,'build_log.txt');
if nargin < 1
    list = {'180deg','120deg','spwm','thipwm','svpwm','dpwm','trapezoidal', ...
            'single_pwm','multiple_pwm','she_pwm','hysteresis'};
end
if isfile(logFile), delete(logFile); end
for i = 1:numel(list)
    ev_run(['inv_' list{i}], @() one(list{i},res), logFile);
end
disp('BUILD_P01 DONE')
end

function msg = one(method, res)
mdl = ['inv_' method];
p.Vdc = 480; p.f0 = 50; p.fsw = 5000; p.Ts = 1e-6;
p.Rload = 10; p.Lload = 20e-3;
p.m = 0.9; p.np = 1; p.Iref = 15; p.hb = 0.5;
switch method
    case {'180deg','120deg'}, p.Ts = 1/(p.f0*19998);   % pulses land on solver steps
    case {'thipwm','svpwm','dpwm'}, p.m = 1.1;
    case 'single_pwm',   p.m = 0.8; p.np = 1;
    case 'multiple_pwm', p.m = 0.8; p.np = 6;
    case 'she_pwm'
        p.m = 0.8;
        [p.she_theta, p.she_state, p.she_alpha] = she_table(p.m);
end
ev_new(mdl, 0.1, p.Ts);
ev_vars(mdl, p);
power_circuit(mdl);
gate_generator(mdl, method);
tags = {'Vab','Van','Ia','Ib','Ic','Idc','S1','S2','S3','S4','S5','S6'};
ev_scope(mdl,'Scope_Output',[1300 80],{'Vab','Van',{'Ia','Ib','Ic'},'Idc'});
ev_scope(mdl,'Scope_Gates',[1300 320],{'S1','S2','S3','S4','S5','S6'});
ev_log(mdl,[1250 600],tags);
ev_title(mdl,[500 20],sprintf('Three-phase inverter, 480 V DC, RL load : %s',upper(method)));
ev_finish(mdl,res);
out = sim(mdl);
[t,vab] = ev_get(out,'Vab'); [~,van] = ev_get(out,'Van'); [~,ia] = ev_get(out,'Ia');
[Vab1,THDv] = ev_thd(t,vab,p.f0,2);
[Van1,~]    = ev_thd(t,van,p.f0,2);
[Ia1,THDi]  = ev_thd(t,ia,p.f0,2);
h5 = harm(t,van,p.f0,5); h7 = harm(t,van,p.f0,7);
msg = sprintf('Vab1=%.1f Vrms  THD_Vab=%.1f%%  Van1=%.1f Vrms  Ia1=%.2f Arms  THD_Ia=%.1f%%  Van_h5=%.1f%% Van_h7=%.1f%%', ...
    Vab1,THDv,Van1,Ia1,THDi,h5,h7);
ev_plot(out,{'Vab','Van',{'Ia','Ib','Ic'},'Idc'},fullfile(res,[mdl '_waveforms.png']),mdl,[0.06 0.1]);
ev_plot(out,{'S1','S3','S5','S4','S6','S2'},fullfile(res,[mdl '_gates.png']),[mdl ' gate pulses'],[0.06 0.08]);
close_system(mdl,0);
end

function r = harm(t,x,f0,h)
T = 2/f0; N = 40000; ti = t(end)-T+(0:N-1)'*T/N;
X = fft(interp1(t,x,ti,'linear')); r = 100*abs(X(2*h+1))/abs(X(3));
end

% ------------------------------------------------------------------ circuit
function power_circuit(mdl)
IGBT = 'ee_lib/Semiconductors & Converters/IGBT (Ideal, Switching)';
RES  = 'fl_lib/Electrical/Electrical Elements/Resistor';
IND  = 'fl_lib/Electrical/Electrical Elements/Inductor';
ev_add(mdl,'fl_lib/Electrical/Electrical Sources/DC Voltage Source','DC_Link_480V',[40 220 40 40], ...
    'v0','Vdc','Orientation','down');
ev_meas(mdl,'I','Idc_Sensor',[100 60],'Idc');
ev_ssc(mdl,'DC_Link_480V','p','Idc_Sensor','p');
sw = {'S1','S4'; 'S3','S6'; 'S5','S2'};
ph = 'abc';
for k = 1:3
    x = 330 + 180*(k-1);
    for j = 1:2
        n = sw{k,j}; y = 130 + 200*(j-1);
        ev_add(mdl,IGBT,n,[x y 40 60],'diode_param','ee.enum.semiconductors.protectionDiode.nodynamics', ...
            'Vth','0.5','Ron','0.01');
        ev_from(mdl,['G_' n],[x-115 y+5],n);
        ev_s2ps(mdl,['C_' n],[x-45 y+6],'V');
        ev_sl(mdl,['G_' n '/1'],['C_' n '/1']);
        ev_ssc(mdl,['C_' n],'output',n,'G');
    end
    ev_ssc(mdl,'Idc_Sensor','n',sw{k,1},'C');
    ev_ssc(mdl,sw{k,2},'E','DC_Link_480V','n');
    ev_ssc(mdl,sw{k,1},'E',sw{k,2},'C');
    y = 150 + 110*(k-1);
    ev_meas(mdl,'I',['I' ph(k) '_Sensor'],[830 y],['I' ph(k)]);
    ev_add(mdl,RES,['R' ph(k)],[1020 y 40 30],'R','Rload');
    ev_add(mdl,IND,['L' ph(k)],[1100 y 40 30],'l','Lload');
    ev_ssc(mdl,sw{k,1},'E',['I' ph(k) '_Sensor'],'p');
    ev_ssc(mdl,['I' ph(k) '_Sensor'],'n',['R' ph(k)],'p');
    ev_ssc(mdl,['R' ph(k)],'n',['L' ph(k)],'p');
end
ev_ssc(mdl,'La','n','Lb','n');
ev_ssc(mdl,'Lb','n','Lc','n');
ev_meas(mdl,'V','Vab_Sensor',[830 480],'Vab');
ev_meas(mdl,'V','Van_Sensor',[1040 480],'Van');
ev_ssc(mdl,'S1','E','Vab_Sensor','p');
ev_ssc(mdl,'S3','E','Vab_Sensor','n');
ev_ssc(mdl,'S1','E','Van_Sensor','p');
ev_ssc(mdl,'La','n','Van_Sensor','n');
ev_solver(mdl,[40 440],'DC_Link_480V','n','Ts');
end

% ------------------------------------------------------------ gate signals
function gate_generator(mdl, method)
sys = [mdl '/Gate_Generator'];
add_block('built-in/Subsystem',sys,'Position',[80 560 220 780]);
for k = 1:6
    n = sprintf('S%d',k);
    add_block('built-in/Outport',[sys '/' n],'Position',[900 40+70*(k-1) 930 54+70*(k-1)]);
    ev_goto(mdl,['Go_' n],[270 570+35*(k-1)],n);
    ev_sl(mdl,sprintf('Gate_Generator/%d',k),['Go_' n '/1']);
end
legs = [1 4; 3 6; 5 2];                 % [upper lower] switch of legs a,b,c
phs = {'0','-2*pi/3','2*pi/3'}; ph = 'abc';
SINE = 'simulink/Sources/Sine Wave';
switch method
    case {'180deg','120deg'}
        if strcmp(method,'180deg'), pw = '50'; else, pw = '100/3'; end
        for k = 1:6
            b = sprintf('Pulse_S%d',k);
            ev_add(sys,'simulink/Sources/Pulse Generator',b,[400 30+70*(k-1) 50 35], ...
                'PulseType','Time based','Amplitude','1','Period','1/f0','PulseWidth',pw, ...
                'PhaseDelay',sprintf('%d/(6*f0)',k-1));
            ev_sl(sys,[b '/1'],sprintf('S%d/1',k));
        end
        return
    case {'spwm','thipwm','svpwm','dpwm','trapezoidal'}
        ev_add(sys,'simulink/Sources/Repeating Sequence','Triangle_Carrier',[300 480 50 40], ...
            'rep_seq_t','[0 0.25 0.75 1]/fsw','rep_seq_y','[0 1 -1 0]');
        for k = 1:3
            y = 60 + 140*(k-1);
            if strcmp(method,'trapezoidal'), A = '1'; else, A = 'm'; end
            ev_add(sys,SINE,['Sine_' ph(k)],[40 y 40 35],'Amplitude',A,'Frequency','2*pi*f0', ...
                'Phase',phs{k},'SampleTime','0');
        end
        switch method
            case 'spwm'
                src = {'Sine_a/1','Sine_b/1','Sine_c/1'};
            case 'thipwm'
                ev_add(sys,SINE,'Third_Harmonic',[40 480 40 35],'Amplitude','m/6', ...
                    'Frequency','6*pi*f0','Phase','0','SampleTime','0');
                src = add_offset(sys,'Third_Harmonic/1');
            case {'svpwm','dpwm'}
                ev_add(sys,'simulink/Math Operations/MinMax','Max_abc',[140 440 35 60],'Function','max','Inputs','3');
                ev_add(sys,'simulink/Math Operations/MinMax','Min_abc',[140 520 35 60],'Function','min','Inputs','3');
                for k = 1:3
                    ev_sl(sys,['Sine_' ph(k) '/1'],sprintf('Max_abc/%d',k));
                    ev_sl(sys,['Sine_' ph(k) '/1'],sprintf('Min_abc/%d',k));
                end
                ev_add(sys,'simulink/Math Operations/Sum','Max_plus_Min',[210 500 25 25],'Inputs','++');
                ev_sl(sys,'Max_abc/1','Max_plus_Min/1'); ev_sl(sys,'Min_abc/1','Max_plus_Min/2');
                if strcmp(method,'svpwm')
                    ev_add(sys,'simulink/Math Operations/Gain','Zero_Sequence',[260 497 40 30],'Gain','-0.5');
                    ev_sl(sys,'Max_plus_Min/1','Zero_Sequence/1');
                else
                    ev_add(sys,'simulink/Sources/Constant','Plus_One',[140 600 25 25],'Value','1');
                    ev_add(sys,'simulink/Sources/Constant','Minus_One',[140 650 25 25],'Value','-1');
                    ev_add(sys,'simulink/Math Operations/Sum','Clamp_High',[210 600 25 25],'Inputs','+-');
                    ev_add(sys,'simulink/Math Operations/Sum','Clamp_Low',[210 650 25 25],'Inputs','+-');
                    ev_sl(sys,'Plus_One/1','Clamp_High/1'); ev_sl(sys,'Max_abc/1','Clamp_High/2');
                    ev_sl(sys,'Minus_One/1','Clamp_Low/1'); ev_sl(sys,'Min_abc/1','Clamp_Low/2');
                    ev_add(sys,'simulink/Signal Routing/Switch','Zero_Sequence',[300 590 35 90], ...
                        'Criteria','u2 >= Threshold','Threshold','0');
                    ev_sl(sys,'Clamp_High/1','Zero_Sequence/1');
                    ev_sl(sys,'Max_plus_Min/1','Zero_Sequence/2');
                    ev_sl(sys,'Clamp_Low/1','Zero_Sequence/3');
                end
                src = add_offset(sys,'Zero_Sequence/1');
            case 'trapezoidal'
                src = cell(1,3);
                for k = 1:3
                    y = 60 + 140*(k-1);
                    ev_add(sys,'simulink/Math Operations/Trigonometric Function',['Asin_' ph(k)],[110 y 35 35],'Operator','asin');
                    ev_add(sys,'simulink/Math Operations/Gain',['Slope_' ph(k)],[170 y 40 35],'Gain','1.5*2/pi');
                    ev_add(sys,'simulink/Discontinuities/Saturation',['Flat_' ph(k)],[240 y 35 35],'UpperLimit','1','LowerLimit','-1');
                    ev_add(sys,'simulink/Math Operations/Gain',['Index_' ph(k)],[310 y 35 35],'Gain','m');
                    ev_sl(sys,['Sine_' ph(k) '/1'],['Asin_' ph(k) '/1']);
                    ev_sl(sys,['Asin_' ph(k) '/1'],['Slope_' ph(k) '/1']);
                    ev_sl(sys,['Slope_' ph(k) '/1'],['Flat_' ph(k) '/1']);
                    ev_sl(sys,['Flat_' ph(k) '/1'],['Index_' ph(k) '/1']);
                    src{k} = ['Index_' ph(k) '/1'];
                end
        end
        for k = 1:3
            y = 60 + 140*(k-1); c = ['Compare_' ph(k)];
            ev_add(sys,'simulink/Logic and Bit Operations/Relational Operator',c,[450 y 35 35],'Operator','>=');
            ev_sl(sys,src{k},[c '/1']); ev_sl(sys,'Triangle_Carrier/1',[c '/2']);
            leg_out(sys,ph(k),[c '/1'],legs(k,:),y);
        end
    case {'single_pwm','multiple_pwm'}
        ev_add(sys,'simulink/Sources/Constant','Zero',[200 480 30 25],'Value','0');
        ev_add(sys,'simulink/Sources/Constant','Width_Level',[200 530 60 25],'Value','cos(m*pi/2)');
        for k = 1:3
            y = 60 + 140*(k-1);
            ev_add(sys,SINE,['Sine_' ph(k)],[40 y 40 30],'Amplitude','1','Frequency','2*pi*f0','Phase',phs{k},'SampleTime','0');
            ev_add(sys,SINE,['Notch_' ph(k)],[40 y+55 40 30],'Amplitude','1','Frequency','2*pi*f0*np', ...
                'Phase',['np*(' phs{k} ')'],'SampleTime','0');
            ev_add(sys,'simulink/Math Operations/Abs',['Abs_' ph(k)],[110 y+55 30 30]);
            ev_add(sys,'simulink/Logic and Bit Operations/Relational Operator',['Positive_' ph(k)],[300 y 35 30],'Operator','>=');
            ev_add(sys,'simulink/Logic and Bit Operations/Relational Operator',['Pulse_' ph(k)],[300 y+55 35 30],'Operator','>');
            ev_add(sys,'simulink/Logic and Bit Operations/Relational Operator',['Select_' ph(k)],[400 y+20 35 30],'Operator','==');
            ev_sl(sys,['Notch_' ph(k) '/1'],['Abs_' ph(k) '/1']);
            ev_sl(sys,['Sine_' ph(k) '/1'],['Positive_' ph(k) '/1']); ev_sl(sys,'Zero/1',['Positive_' ph(k) '/2']);
            ev_sl(sys,['Abs_' ph(k) '/1'],['Pulse_' ph(k) '/1']); ev_sl(sys,'Width_Level/1',['Pulse_' ph(k) '/2']);
            ev_sl(sys,['Positive_' ph(k) '/1'],['Select_' ph(k) '/1']); ev_sl(sys,['Pulse_' ph(k) '/1'],['Select_' ph(k) '/2']);
            leg_out(sys,ph(k),['Select_' ph(k) '/1'],legs(k,:),y);
        end
    case 'she_pwm'
        ev_add(sys,'simulink/Sources/Clock','Time',[30 480 25 25]);
        ev_add(sys,'simulink/Math Operations/Gain','Omega',[90 478 60 30],'Gain','2*pi*f0');
        ev_add(sys,'simulink/Sources/Constant','Two_Pi',[90 540 40 25],'Value','2*pi');
        ev_sl(sys,'Time/1','Omega/1');
        for k = 1:3
            y = 60 + 140*(k-1);
            ev_add(sys,'simulink/Sources/Constant',['Shift_' ph(k)],[90 y+45 50 25],'Value',phs{k});
            ev_add(sys,'simulink/Math Operations/Sum',['Angle_' ph(k)],[180 y 25 25],'Inputs','++');
            ev_add(sys,'simulink/Math Operations/Math Function',['Wrap_' ph(k)],[240 y 35 35],'Operator','mod');
            ev_add(sys,'simulink/Lookup Tables/1-D Lookup Table',['SHE_Table_' ph(k)],[320 y 60 40], ...
                'BreakpointsForDimension1','she_theta','Table','she_state', ...
                'InterpMethod','Flat','ExtrapMethod','Clip');
            ev_sl(sys,'Omega/1',['Angle_' ph(k) '/1']); ev_sl(sys,['Shift_' ph(k) '/1'],['Angle_' ph(k) '/2']);
            ev_sl(sys,['Angle_' ph(k) '/1'],['Wrap_' ph(k) '/1']); ev_sl(sys,'Two_Pi/1',['Wrap_' ph(k) '/2']);
            ev_sl(sys,['Wrap_' ph(k) '/1'],['SHE_Table_' ph(k) '/1']);
            leg_out(sys,ph(k),['SHE_Table_' ph(k) '/1'],legs(k,:),y);
        end
    case 'hysteresis'
        for k = 1:3
            y = 60 + 140*(k-1);
            add_block('built-in/Inport',[sys '/I' ph(k)],'Position',[30 y+60 60 y+74]);
            ev_add(sys,SINE,['Iref_' ph(k)],[40 y 40 35],'Amplitude','Iref','Frequency','2*pi*f0','Phase',phs{k},'SampleTime','0');
            ev_add(sys,'simulink/Discrete/Unit Delay',['Sample_' ph(k)],[120 y+52 35 30],'SampleTime','Ts');
            ev_add(sys,'simulink/Math Operations/Sum',['Error_' ph(k)],[210 y+5 25 25],'Inputs','+-');
            ev_add(sys,'simulink/Discontinuities/Relay',['Band_' ph(k)],[300 y 40 35], ...
                'OnSwitchValue','hb','OffSwitchValue','-hb','OnOutputValue','1','OffOutputValue','0');
            ev_sl(sys,['I' ph(k) '/1'],['Sample_' ph(k) '/1']);
            ev_sl(sys,['Iref_' ph(k) '/1'],['Error_' ph(k) '/1']);
            ev_sl(sys,['Sample_' ph(k) '/1'],['Error_' ph(k) '/2']);
            ev_sl(sys,['Error_' ph(k) '/1'],['Band_' ph(k) '/1']);
            leg_out(sys,ph(k),['Band_' ph(k) '/1'],legs(k,:),y);
            ev_from(mdl,['Fb_I' ph(k)],[10 600+60*(k-1)],['I' ph(k)]);
            ev_sl(mdl,['Fb_I' ph(k) '/1'],sprintf('Gate_Generator/%d',k));
        end
end
end

function src = add_offset(sys, offsetPort)
ph = 'abc'; src = cell(1,3);
for k = 1:3
    n = ['Ref_' ph(k)];
    ev_add(sys,'simulink/Math Operations/Sum',n,[370 60+140*(k-1) 25 25],'Inputs','++');
    ev_sl(sys,['Sine_' ph(k) '/1'],[n '/1']); ev_sl(sys,offsetPort,[n '/2']);
    src{k} = [n '/1'];
end
end

function leg_out(sys, ph, srcPort, sw, y)
% upper switch = signal, lower switch = NOT signal
CONV = 'simulink/Signal Attributes/Data Type Conversion';
ev_add(sys,'simulink/Logic and Bit Operations/Logical Operator',['Not_' ph],[560 y+55 35 30],'Operator','NOT');
ev_add(sys,CONV,['Upper_' ph],[680 y 60 30],'OutDataTypeStr','double');
ev_add(sys,CONV,['Lower_' ph],[680 y+55 60 30],'OutDataTypeStr','double');
ev_sl(sys,srcPort,['Upper_' ph '/1']);
ev_sl(sys,srcPort,['Not_' ph '/1']);
ev_sl(sys,['Not_' ph '/1'],['Lower_' ph '/1']);
ev_sl(sys,['Upper_' ph '/1'],sprintf('S%d/1',sw(1)));
ev_sl(sys,['Lower_' ph '/1'],sprintf('S%d/1',sw(2)));
end

% ------------------------------------------- selective harmonic elimination
function [theta, state, alpha] = she_table(m)
% Solve 3 switching angles: set fundamental = m, remove 5th and 7th harmonic.
opt = optimoptions('fsolve','Display','off','FunctionTolerance',1e-12,'StepTolerance',1e-12);
rng(1); alpha = []; polarity = 1;
for target = [m, -m]
    F = @(a) [(4/pi)*(1-2*cos(a(1))+2*cos(a(2))-2*cos(a(3))) - target
              1-2*cos(5*a(1))+2*cos(5*a(2))-2*cos(5*a(3))
              1-2*cos(7*a(1))+2*cos(7*a(2))-2*cos(7*a(3))];
    for n = 1:400
        a0 = sort(rand(3,1))*pi/2;
        a = fsolve(F,a0,opt);
        if norm(F(a)) < 1e-8 && all(diff([0;a;pi/2]) > 0.01)
            alpha = a; polarity = sign(target); break
        end
    end
    if ~isempty(alpha), break, end
end
assert(~isempty(alpha),'No SHE angle solution found');
N = 7200; theta = (0:N-1)'*2*pi/N;
q = mod(theta,pi); q(q > pi/2) = pi - q(q > pi/2);
v = (-1).^sum(q > alpha.',2);
v(theta >= pi) = -v(theta >= pi);
state = double(polarity*v > 0);
end
