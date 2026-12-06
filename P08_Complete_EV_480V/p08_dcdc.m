function msg = p08_dcdc(res)
%P08_DCDC Switching model of the vehicle's 480 V -> 14 V DC-DC converter
%  Phase-shifted full bridge, 50 kHz, isolation transformer (22:1),
%  full-bridge rectifier, LC output filter, closed-loop voltage control.
%  Load steps from 50 A to 150 A at 9 ms.
mdl = 'ev_dcdc_psfb';
p.Vin = 480; p.fs = 50e3; p.Ts = 2.5e-8; p.Tc = 2e-5; p.tdn = 0.01;   % small step : fine PWM resolution
p.n = 22; p.Llk = 8e-6; p.Lm = 2e-3; p.Lo = 2e-6; p.Co = 4000e-6;
p.Rload = 14.2/50; p.Rstep = 14.2/100; p.tstep = 9e-3; p.Tstop = 15e-3;
p.Vref = 14.2; p.Kp = 0.003; p.Ki = 40;
ev_new(mdl, p.Tstop, p.Ts);
ev_vars(mdl, p);
power_stage(mdl);
controller(mdl);
panels = {'Vo',{'IL','Iin'},'Vpri','Ipri','duty'};
ev_scope(mdl,'Scope_DCDC',[1700 100],panels);
ev_log(mdl,[1700 450],{'Vo','IL','Iin','Vpri','Ipri','duty'},2);
ev_title(mdl,[500 20],'480 V to 14 V phase-shifted full-bridge DC-DC converter (2.1 kW, 50 kHz)');
ev_finish(mdl,res);
wired = ev_wirecheck(mdl, 1e-3);
out = sim(mdl);
[t,vo] = ev_get(out,'Vo'); [~,il] = ev_get(out,'IL'); [~,ii] = ev_get(out,'Iin'); [td,d] = ev_get(out,'duty');
[~,ip] = ev_get(out,'Ipri');
a = t > 8e-3 & t < 9e-3; b = t > 14e-3;
eff = mean(vo(b).*il(b))/(p.Vin*mean(ii(b)))*100;
msg = sprintf(['at 50 A: Vo=%.2f V (ripple %.2f Vpp) | at 150 A: Vo=%.2f V (ripple %.2f Vpp), IL=%.1f A, duty %.2f, ' ...
    'primary current peak %.1f A, efficiency %.1f %% | dip after load step to %.2f V'], ...
    mean(vo(a)), max(vo(a))-min(vo(a)), mean(vo(b)), max(vo(b))-min(vo(b)), mean(il(b)), mean(d(td > 14e-3)), ...   % duty has its own (slower) time base
    max(abs(ip(b))), eff, min(vo(t>p.tstep & t<p.tstep+2e-3)));
msg = [msg wired];
ev_plot(out,panels,fullfile(res,[mdl '_response.png']),mdl,[0 p.Tstop]);
ev_plot(out,{'Vpri','Ipri','IL','Vo'},fullfile(res,[mdl '_switching.png']),[mdl ' : switching waveforms'],[p.Tstop-6e-5 p.Tstop]);
close_system(mdl,0);
end

function power_stage(mdl)
E = 'fl_lib/Electrical/Electrical Elements/';
MOS = 'ee_lib/Semiconductors & Converters/MOSFET (Ideal, Switching)';
DIO = 'ee_lib/Semiconductors & Converters/Diode';
ev_add(mdl,'fl_lib/Electrical/Electrical Sources/DC Voltage Source','HV_Battery_480V',[40 300 40 40],'v0','Vin','Orientation','down');
ev_add(mdl,[E 'Resistor'],'R_source',[110 150 30 30],'R','0.01');
ev_meas(mdl,'I','Iin_Sensor',[180 145],'Iin');
ev_add(mdl,[E 'Capacitor'],'C_input',[260 300 40 40],'c','100e-6','r','0.005','vc_specify','on','vc_priority','High','vc','Vin','Orientation','down');
ev_ssc(mdl,'HV_Battery_480V','p','R_source','p'); ev_ssc(mdl,'R_source','n','Iin_Sensor','p');
ev_ssc(mdl,'Iin_Sensor','n','C_input','p'); ev_ssc(mdl,'C_input','n','HV_Battery_480V','n');
q = {'Q1',420,160,'gAH'; 'Q2',420,420,'gAL'; 'Q3',560,160,'gBH'; 'Q4',560,420,'gBL'};
for k = 1:4
    ev_add(mdl,MOS,q{k,1},[q{k,2} q{k,3} 40 60],'Rds','0.08','Vth','0.5');
    ev_from(mdl,['F_' q{k,1}],[q{k,2}-100 q{k,3}+5],q{k,4});
    ev_s2ps(mdl,['C_' q{k,1}],[q{k,2}-35 q{k,3}+6],'V');
    ev_sl(mdl,['F_' q{k,1} '/1'],['C_' q{k,1} '/1']); ev_ssc(mdl,['C_' q{k,1}],'output',q{k,1},'G');
end
ev_ssc(mdl,'C_input','p','Q1','D'); ev_ssc(mdl,'C_input','p','Q3','D');
ev_ssc(mdl,'Q2','S','C_input','n'); ev_ssc(mdl,'Q4','S','C_input','n');
ev_ssc(mdl,'Q1','S','Q2','D'); ev_ssc(mdl,'Q3','S','Q4','D');
% primary : leakage inductance, magnetising inductance, ideal transformer
ev_meas(mdl,'I','Ipri_Sensor',[660 240],'Ipri');
ev_add(mdl,[E 'Inductor'],'L_leakage',[740 240 40 30],'l','Llk','r','0.02');
ev_add(mdl,[E 'Inductor'],'L_magnetising',[820 330 40 30],'l','Lm','r','0.5','Orientation','down');
ev_add(mdl,[E 'Ideal Transformer'],'Transformer_22_to_1',[920 300 60 60],'n','n');
ev_meas(mdl,'V','Vpri_Sensor',[820 440],'Vpri');
ev_ssc(mdl,'Q1','S','Ipri_Sensor','p'); ev_ssc(mdl,'Ipri_Sensor','n','L_leakage','p');
ev_ssc(mdl,'L_leakage','n','Transformer_22_to_1','p1'); ev_ssc(mdl,'Transformer_22_to_1','n1','Q3','S');
ev_ssc(mdl,'L_magnetising','p','Transformer_22_to_1','p1'); ev_ssc(mdl,'L_magnetising','n','Transformer_22_to_1','n1');
ev_ssc(mdl,'Vpri_Sensor','p','Q1','S'); ev_ssc(mdl,'Vpri_Sensor','n','Q3','S');
% secondary rectifier and output filter
d = {'D1',1060,200; 'D2',1140,200; 'D3',1060,420; 'D4',1140,420};
for k = 1:4
    ev_add(mdl,DIO,d{k,1},[d{k,2} d{k,3} 30 40],'Vf','0.4','Ron','0.002','Orientation','up');
end
ev_add(mdl,[E 'Inductor'],'L_output',[1230 150 40 30],'l','Lo','r','0.001');
ev_meas(mdl,'I','IL_Sensor',[1310 145],'IL');
ev_add(mdl,[E 'Capacitor'],'C_output',[1390 300 40 40],'c','Co','r','0.003','vc_specify','on','vc_priority','High','vc','0','Orientation','down');
ev_add(mdl,[E 'Resistor'],'R_load_50A',[1470 300 40 40],'R','Rload','Orientation','down');
ev_add(mdl,[E 'Switch'],'Load_Step_Switch',[1540 230 40 40],'R_closed','0.0005','Orientation','down');
ev_add(mdl,[E 'Resistor'],'R_load_step',[1540 330 40 40],'R','Rstep','Orientation','down');
ev_add(mdl,'simulink/Sources/Step','Step_Time',[1480 180 30 30],'Time','tstep','Before','0','After','1','SampleTime','Ts');
ev_s2ps(mdl,'Step_PS',[1520 186],'1'); ev_sl(mdl,'Step_Time/1','Step_PS/1'); ev_ssc(mdl,'Step_PS','output','Load_Step_Switch','vT');
ev_meas(mdl,'V','Vo_Sensor',[1390 440],'Vo');
ev_ssc(mdl,'Transformer_22_to_1','p2','D1','p'); ev_ssc(mdl,'Transformer_22_to_1','n2','D2','p');
ev_ssc(mdl,'D3','n','D1','p'); ev_ssc(mdl,'D4','n','D2','p');
ev_ssc(mdl,'D1','n','L_output','p'); ev_ssc(mdl,'D2','n','L_output','p');
ev_ssc(mdl,'L_output','n','IL_Sensor','p'); ev_ssc(mdl,'IL_Sensor','n','C_output','p');
ev_ssc(mdl,'C_output','n','D3','p'); ev_ssc(mdl,'C_output','n','D4','p');
ev_ssc(mdl,'R_load_50A','p','C_output','p'); ev_ssc(mdl,'R_load_50A','n','C_output','n');
ev_ssc(mdl,'Load_Step_Switch','p','C_output','p'); ev_ssc(mdl,'Load_Step_Switch','n','R_load_step','p');
ev_ssc(mdl,'R_load_step','n','C_output','n');
ev_ssc(mdl,'Vo_Sensor','p','C_output','p'); ev_ssc(mdl,'Vo_Sensor','n','C_output','n');
ev_add(mdl,E_ref(),'GND_secondary',[1390 520 30 30]); ev_ssc(mdl,'GND_secondary','V','C_output','n');
ev_solver(mdl,[40 520],'HV_Battery_480V','n','Ts');
end

function s = E_ref
s = 'fl_lib/Electrical/Electrical Elements/Electrical Reference';
end

function controller(mdl)
S = 'simulink/Math Operations/Sum'; G = 'simulink/Math Operations/Gain';
MF = 'simulink/Math Operations/Math Function'; C = 'simulink/Sources/Constant';
CMP = 'simulink/Logic and Bit Operations/Compare To Constant';
AND = 'simulink/Logic and Bit Operations/Logical Operator';
CONV = 'simulink/Signal Attributes/Data Type Conversion';
% voltage loop (digital, once per switching period) with soft start
ev_add(mdl,'simulink/Sources/Clock','Time_ref',[100 700 25 25]);
ev_add(mdl,'simulink/Lookup Tables/1-D Lookup Table','Soft_Start',[160 695 50 35],'BreakpointsForDimension1','[0 4e-3]','Table','[0 Vref]','ExtrapMethod','Clip');
ev_add(mdl,'simulink/Discrete/Zero-Order Hold','Ref_ZOH',[240 697 35 30],'SampleTime','Tc');
ev_from(mdl,'F_Vo',[160 760],'Vo');
ev_add(mdl,'simulink/Discrete/Zero-Order Hold','ADC_Vo',[240 757 35 30],'SampleTime','Tc');
ev_add(mdl,S,'V_Error',[310 700 25 25],'Inputs','+-');
ev_add(mdl,'simulink/Discrete/Discrete PID Controller','Voltage_PI',[370 692 55 40],'Controller','PI','P','Kp','I','Ki', ...
    'SampleTime','Tc','LimitOutput','on','UpperSaturationLimit','0.5','LowerSaturationLimit','-0.5','AntiWindupMode','clamping');
ev_add(mdl,G,'Feed_Forward',[370 760 60 30],'Gain','n/Vin');
ev_add(mdl,S,'Duty_Sum',[470 700 25 25],'Inputs','++');
ev_add(mdl,'simulink/Discontinuities/Saturation','Duty_Limit',[530 697 35 30],'UpperLimit','0.95','LowerLimit','0');
ev_add(mdl,'simulink/Discrete/Unit Delay','PWM_Register',[600 697 35 30],'SampleTime','Tc');
ev_sl(mdl,'Time_ref/1','Soft_Start/1'); ev_sl(mdl,'Soft_Start/1','Ref_ZOH/1'); ev_sl(mdl,'F_Vo/1','ADC_Vo/1');
ev_sl(mdl,'Ref_ZOH/1','V_Error/1'); ev_sl(mdl,'ADC_Vo/1','V_Error/2'); ev_sl(mdl,'V_Error/1','Voltage_PI/1');
ev_sl(mdl,'Ref_ZOH/1','Feed_Forward/1'); ev_sl(mdl,'Voltage_PI/1','Duty_Sum/1'); ev_sl(mdl,'Feed_Forward/1','Duty_Sum/2');
ev_sl(mdl,'Duty_Sum/1','Duty_Limit/1'); ev_sl(mdl,'Duty_Limit/1','PWM_Register/1');
ev_goto(mdl,'G_duty',[660 702],'duty'); ev_sl(mdl,'PWM_Register/1','G_duty/1');
% phase shift modulator : two 50 % legs, leg B delayed by duty/2 period
ev_add(mdl,'simulink/Sources/Clock','Time_pwm',[100 880 25 25]);
ev_add(mdl,G,'x_fs',[160 877 50 30],'Gain','fs');
ev_add(mdl,C,'One',[160 940 25 22],'Value','1');
ev_add(mdl,MF,'Carrier_A',[260 872 40 40],'Operator','mod');
ev_add(mdl,G,'half_duty',[740 697 40 30],'Gain','0.5');
ev_add(mdl,S,'Shift_B',[330 960 25 40],'Inputs','+-+');
ev_add(mdl,MF,'Carrier_B',[400 960 40 40],'Operator','mod');
ev_sl(mdl,'Time_pwm/1','x_fs/1'); ev_sl(mdl,'x_fs/1','Carrier_A/1'); ev_sl(mdl,'One/1','Carrier_A/2');
ev_sl(mdl,'PWM_Register/1','half_duty/1');
ev_sl(mdl,'Carrier_A/1','Shift_B/1'); ev_sl(mdl,'half_duty/1','Shift_B/2'); ev_sl(mdl,'One/1','Shift_B/3');
ev_sl(mdl,'Shift_B/1','Carrier_B/1'); ev_sl(mdl,'One/1','Carrier_B/2');
leg = {'A','Carrier_A',880; 'B','Carrier_B',1060};
for k = 1:2
    a = leg{k,1}; src = [leg{k,2} '/1']; y = leg{k,3};
    ev_add(mdl,CMP,['hi_' a],[520 y 70 28],'relop','<','const','0.5-tdn');
    ev_add(mdl,CMP,['lo1_' a],[520 y+45 70 28],'relop','>=','const','0.5');
    ev_add(mdl,CMP,['lo2_' a],[520 y+90 70 28],'relop','<','const','1-tdn');
    ev_add(mdl,AND,['lo_' a],[630 y+60 35 40],'Operator','AND');
    ev_add(mdl,CONV,['numH_' a],[700 y 55 28],'OutDataTypeStr','double');
    ev_add(mdl,CONV,['numL_' a],[700 y+65 55 28],'OutDataTypeStr','double');
    ev_goto(mdl,['G_' a 'H'],[800 y+4],['g' a 'H']); ev_goto(mdl,['G_' a 'L'],[800 y+69],['g' a 'L']);
    ev_sl(mdl,src,['hi_' a '/1']); ev_sl(mdl,src,['lo1_' a '/1']); ev_sl(mdl,src,['lo2_' a '/1']);
    ev_sl(mdl,['lo1_' a '/1'],['lo_' a '/1']); ev_sl(mdl,['lo2_' a '/1'],['lo_' a '/2']);
    ev_sl(mdl,['hi_' a '/1'],['numH_' a '/1']); ev_sl(mdl,['lo_' a '/1'],['numL_' a '/1']);
    ev_sl(mdl,['numH_' a '/1'],['G_' a 'H/1']); ev_sl(mdl,['numL_' a '/1'],['G_' a 'L/1']);
end
end
