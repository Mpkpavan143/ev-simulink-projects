function msg = p08_obc(res)
%P08_OBC Switching model of the vehicle's 7.2 kW on-board charger
%  230 V 50 Hz grid - diode bridge - boost PFC (600 V DC link) - buck stage
%  with constant current / constant voltage control into the 480 V pack.
%  The pack is represented by a time-compressed equivalent (capacitor + R) so
%  that the CC to CV transition is visible within 0.13 s of simulation.
mdl = 'ev_obc_pfc_charger';
p.Vpk = 230*sqrt(2); p.fg = 50; p.fsw = 40e3; p.Tc = 2.5e-5; p.Ts = 5e-7; p.Tstop = 0.13;
p.Lp = 500e-6; p.Cdc = 2000e-6; p.Vdcref = 600;
p.Lb = 1.5e-3; p.Cf = 50e-6; p.Rbat = 0.4; p.Cbat = 0.06; p.Vbat0 = 515;
p.Icc = 13.5; p.Vcv = 4.15*130;
p.Kpv = 0.0015; p.Kiv = 0.03; p.alpha = exp(-p.Tc*2*pi*25); p.Kpc = 0.016;
p.Kpo = 1; p.Kio = 800; p.Kpb = 0.031; p.Kib = 15;
ev_new(mdl, p.Tstop, p.Ts);
ev_vars(mdl, p);
power_stage(mdl);
controller(mdl);
panels = {'vgrid',{'igrid','iref'},'Vdc','Vbat',{'Ibat','Ibat_ref'},{'d_pfc','d_buck'}};
ev_scope(mdl,'Scope_Charger',[1900 100],panels);
ev_log(mdl,[1900 450],{'vgrid','igrid','iref','iLpfc','Vdc','Vbat','Ibat','IL2','Ibat_ref','d_pfc','d_buck'},2);
ev_title(mdl,[500 20],'7.2 kW on-board charger : boost PFC + CC-CV buck stage');
ev_finish(mdl,res);
wired = ev_wirecheck(mdl, 0.02);
out = sim(mdl);
[t,vg] = ev_get(out,'vgrid'); [~,ig] = ev_get(out,'igrid'); [~,vdc] = ev_get(out,'Vdc');
[~,vb] = ev_get(out,'Vbat'); [~,ib] = ev_get(out,'Ibat');
w = t > 0.06 & t <= 0.08; e = t > p.Tstop-0.005;
Pg = mean(vg(w).*ig(w)); pf = Pg/(sqrt(mean(vg(w).^2))*sqrt(mean(ig(w).^2)));
[~,thd] = ev_thd(t(t<=0.08), ig(t<=0.08), p.fg, 1);
Pb = mean(vb(w).*ib(w));
msg = sprintf(['CC phase (60-80 ms): grid %.2f kW, power factor %.3f, grid current THD %.1f %%, DC link %.0f V (ripple %.0f Vpp), ' ...
    'battery %.1f A, efficiency %.1f %% | end: CV phase Vbat=%.1f V (set %.1f), current fallen to %.1f A'], ...
    Pg/1000, pf, thd, mean(vdc(w)), max(vdc(w))-min(vdc(w)), mean(ib(w)), 100*Pb/Pg, mean(vb(e)), p.Vcv, mean(ib(e)));
msg = [msg wired];
ev_plot(out,panels,fullfile(res,[mdl '_response.png']),mdl,[0 p.Tstop]);
ev_plot(out,{'vgrid','igrid','Vdc'},fullfile(res,[mdl '_grid_side.png']),[mdl ' : grid side'],[0.06 0.1]);
close_system(mdl,0);
end

function power_stage(mdl)
E = 'fl_lib/Electrical/Electrical Elements/';
MOS = 'ee_lib/Semiconductors & Converters/MOSFET (Ideal, Switching)';
DIO = 'ee_lib/Semiconductors & Converters/Diode';
ev_add(mdl,'simulink/Sources/Sine Wave','Grid_Waveform',[30 200 35 30],'Amplitude','Vpk','Frequency','2*pi*fg','SampleTime','0');
ev_goto(mdl,'G_vg',[90 150],'vgrid'); ev_sl(mdl,'Grid_Waveform/1','G_vg/1');
ev_s2ps(mdl,'Grid_PS',[90 205],'V'); ev_sl(mdl,'Grid_Waveform/1','Grid_PS/1');
ev_add(mdl,'fl_lib/Electrical/Electrical Sources/Controlled Voltage Source','Grid_230V',[150 300 40 40],'Orientation','down');
ev_ssc(mdl,'Grid_PS','output','Grid_230V','vT');
ev_add(mdl,[E 'Resistor'],'R_grid',[220 200 30 30],'R','0.1');
ev_meas(mdl,'I','Igrid_Sensor',[290 195],'igrid');
d = {'D1',400,200; 'D2',480,200; 'D3',400,420; 'D4',480,420};
for k = 1:4, ev_add(mdl,DIO,d{k,1},[d{k,2} d{k,3} 30 40],'Vf','1','Ron','0.02','Orientation','up'); end
ev_ssc(mdl,'Grid_230V','p','R_grid','p'); ev_ssc(mdl,'R_grid','n','Igrid_Sensor','p');
ev_ssc(mdl,'Igrid_Sensor','n','D1','p'); ev_ssc(mdl,'Grid_230V','n','D2','p');
ev_ssc(mdl,'D3','n','D1','p'); ev_ssc(mdl,'D4','n','D2','p');
% boost power factor correction stage
ev_add(mdl,[E 'Capacitor'],'C_emi',[560 320 30 40],'c','1e-6','r','0.2','Orientation','down');
ev_add(mdl,[E 'Inductor'],'L_pfc',[640 190 40 30],'l','Lp','r','0.05');
ev_meas(mdl,'I','ILpfc_Sensor',[720 185],'iLpfc');
ev_add(mdl,MOS,'Q_pfc',[820 330 40 60],'Rds','0.04','Vth','0.5');
ev_add(mdl,DIO,'D_boost',[880 190 40 30],'Vf','1.2','Ron','0.02');
ev_add(mdl,[E 'Capacitor'],'C_dclink',[970 320 40 40],'c','Cdc','r','0.02','vc_specify','on','vc_priority','High','vc','Vdcref','Orientation','down');
ev_meas(mdl,'V','Vdc_Sensor',[970 440],'Vdc');
ev_ssc(mdl,'D1','n','D2','n'); ev_ssc(mdl,'D1','n','C_emi','p'); ev_ssc(mdl,'D1','n','L_pfc','p');
ev_ssc(mdl,'L_pfc','n','ILpfc_Sensor','p'); ev_ssc(mdl,'ILpfc_Sensor','n','Q_pfc','D'); ev_ssc(mdl,'ILpfc_Sensor','n','D_boost','p');
ev_ssc(mdl,'D_boost','n','C_dclink','p');
ev_ssc(mdl,'C_emi','n','D3','p'); ev_ssc(mdl,'C_emi','n','D4','p'); ev_ssc(mdl,'Q_pfc','S','C_emi','n');
ev_ssc(mdl,'C_dclink','n','C_emi','n');
ev_ssc(mdl,'Vdc_Sensor','p','C_dclink','p'); ev_ssc(mdl,'Vdc_Sensor','n','C_dclink','n');
% buck charging stage and battery equivalent
ev_add(mdl,MOS,'Q_buck',[1080 180 40 60],'Rds','0.04','Vth','0.5');
ev_add(mdl,DIO,'D_freewheel',[1160 320 30 40],'Vf','1.2','Ron','0.02','Orientation','up');
ev_add(mdl,[E 'Inductor'],'L_buck',[1230 190 40 30],'l','Lb','r','0.05');
ev_meas(mdl,'I','IL2_Sensor',[1310 185],'IL2');
ev_add(mdl,[E 'Capacitor'],'C_filter',[1390 320 40 40],'c','Cf','r','0.05','vc_specify','on','vc_priority','High','vc','Vbat0','Orientation','down');
ev_meas(mdl,'I','Ibat_Sensor',[1470 185],'Ibat');
ev_add(mdl,[E 'Resistor'],'R_battery',[1570 250 30 30],'R','Rbat','Orientation','down');
ev_add(mdl,[E 'Capacitor'],'Battery_equivalent',[1570 360 40 40],'c','Cbat','r','1e-3','vc_specify','on','vc_priority','High','vc','Vbat0','Orientation','down');
ev_meas(mdl,'V','Vbat_Sensor',[1470 440],'Vbat');
ev_ssc(mdl,'C_dclink','p','Q_buck','D'); ev_ssc(mdl,'Q_buck','S','L_buck','p'); ev_ssc(mdl,'D_freewheel','n','Q_buck','S');
ev_ssc(mdl,'D_freewheel','p','C_dclink','n'); ev_ssc(mdl,'L_buck','n','IL2_Sensor','p'); ev_ssc(mdl,'IL2_Sensor','n','C_filter','p');
ev_ssc(mdl,'C_filter','p','Ibat_Sensor','p'); ev_ssc(mdl,'Ibat_Sensor','n','R_battery','p'); ev_ssc(mdl,'R_battery','n','Battery_equivalent','p');
ev_ssc(mdl,'Battery_equivalent','n','C_dclink','n'); ev_ssc(mdl,'C_filter','n','C_dclink','n');
ev_ssc(mdl,'Vbat_Sensor','p','C_filter','p'); ev_ssc(mdl,'Vbat_Sensor','n','C_filter','n');
% gates
g = {'Q_pfc',700,360,'g_pfc'; 'Q_buck',960,185,'g_buck'};
for k = 1:2
    ev_from(mdl,['F_' g{k,1}],[g{k,2} g{k,3}],g{k,4}); ev_s2ps(mdl,['C_' g{k,1}],[g{k,2}+70 g{k,3}+1],'V');
    ev_sl(mdl,['F_' g{k,1} '/1'],['C_' g{k,1} '/1']); ev_ssc(mdl,['C_' g{k,1}],'output',g{k,1},'G');
end
ev_solver(mdl,[560 520],'C_emi','n','Ts');
end

function controller(mdl)
S = 'simulink/Math Operations/Sum'; G = 'simulink/Math Operations/Gain';
P = 'simulink/Math Operations/Product'; C = 'simulink/Sources/Constant';
ZOH = 'simulink/Discrete/Zero-Order Hold'; UD = 'simulink/Discrete/Unit Delay';
SAT = 'simulink/Discontinuities/Saturation'; MM = 'simulink/Math Operations/MinMax';
PID = 'simulink/Discrete/Discrete PID Controller'; ABS = 'simulink/Math Operations/Abs';
CONV = 'simulink/Signal Attributes/Data Type Conversion';
REL = 'simulink/Logic and Bit Operations/Relational Operator';
in = {'vgrid','Vdc','iLpfc','Vbat','IL2'};
for k = 1:5
    ev_from(mdl,['Fc_' in{k}],[30 700+80*(k-1)],in{k});
    ev_add(mdl,ZOH,['ADC_' in{k}],[110 695+80*(k-1) 35 30],'SampleTime','Tc');
    ev_sl(mdl,['Fc_' in{k} '/1'],['ADC_' in{k} '/1']);
end
% ---- charging stage : constant voltage loop -> current reference -> current loop
ev_add(mdl,C,'V_cv',[200 960 40 22],'Value','Vcv','SampleTime','Tc');
ev_add(mdl,S,'CV_Error',[270 965 25 25],'Inputs','+-');
ev_add(mdl,PID,'CV_PI',[320 957 55 40],'Controller','PI','P','Kpo','I','Kio','SampleTime','Tc', ...
    'LimitOutput','on','UpperSaturationLimit','Icc','LowerSaturationLimit','0','AntiWindupMode','clamping');
ev_add(mdl,'simulink/Sources/Digital Clock','Time_cc',[270 1030 35 25],'SampleTime','Tc');
ev_add(mdl,'simulink/Lookup Tables/1-D Lookup Table','CC_Soft_Start',[330 1025 50 35],'BreakpointsForDimension1','[0 0.01]','Table','[0 Icc]','ExtrapMethod','Clip');
ev_add(mdl,MM,'I_Ref',[420 975 35 50],'Function','min','Inputs','2');
ev_sl(mdl,'V_cv/1','CV_Error/1'); ev_sl(mdl,'ADC_Vbat/1','CV_Error/2'); ev_sl(mdl,'CV_Error/1','CV_PI/1');
ev_sl(mdl,'Time_cc/1','CC_Soft_Start/1'); ev_sl(mdl,'CV_PI/1','I_Ref/1'); ev_sl(mdl,'CC_Soft_Start/1','I_Ref/2');
ev_goto(mdl,'G_ibr',[480 940],'Ibat_ref'); ev_sl(mdl,'I_Ref/1','G_ibr/1');
ev_add(mdl,S,'I2_Error',[500 990 25 25],'Inputs','+-');
ev_add(mdl,PID,'Buck_Current_PI',[550 982 55 40],'Controller','PI','P','Kpb','I','Kib','SampleTime','Tc', ...
    'LimitOutput','on','UpperSaturationLimit','0.3','LowerSaturationLimit','-0.3','AntiWindupMode','clamping');
ev_add(mdl,MM,'Vdc_floor',[270 790 35 40],'Function','max','Inputs','2');
ev_add(mdl,C,'Vmin',[200 815 35 22],'Value','100','SampleTime','Tc');
ev_add(mdl,P,'Buck_FF',[550 900 30 40],'Inputs','*/');
ev_add(mdl,S,'Buck_Duty_Sum',[660 970 25 25],'Inputs','++');
ev_add(mdl,SAT,'Buck_Limit',[710 967 35 30],'UpperLimit','0.97','LowerLimit','0');
ev_add(mdl,UD,'Buck_PWM_Reg',[770 967 35 30],'SampleTime','Tc');
ev_sl(mdl,'I_Ref/1','I2_Error/1'); ev_sl(mdl,'ADC_IL2/1','I2_Error/2'); ev_sl(mdl,'I2_Error/1','Buck_Current_PI/1');
ev_sl(mdl,'ADC_Vdc/1','Vdc_floor/1'); ev_sl(mdl,'Vmin/1','Vdc_floor/2');
ev_sl(mdl,'ADC_Vbat/1','Buck_FF/1'); ev_sl(mdl,'Vdc_floor/1','Buck_FF/2');
ev_sl(mdl,'Buck_FF/1','Buck_Duty_Sum/1'); ev_sl(mdl,'Buck_Current_PI/1','Buck_Duty_Sum/2');
ev_sl(mdl,'Buck_Duty_Sum/1','Buck_Limit/1'); ev_sl(mdl,'Buck_Limit/1','Buck_PWM_Reg/1');
ev_goto(mdl,'G_db',[840 972],'d_buck'); ev_sl(mdl,'Buck_PWM_Reg/1','G_db/1');
% ---- PFC stage : DC link voltage loop + power feed-forward -> conductance
ev_add(mdl,C,'V_dcref',[200 1120 40 22],'Value','Vdcref','SampleTime','Tc');
ev_add(mdl,S,'Link_Error',[270 1125 25 25],'Inputs','+-');
ev_add(mdl,'simulink/Discrete/Discrete Transfer Fcn','Ripple_Filter',[320 1117 80 40],'Numerator','[1-alpha]','Denominator','[1 -alpha]','SampleTime','Tc');
ev_add(mdl,PID,'Link_PI',[430 1117 55 40],'Controller','PI','P','Kpv','I','Kiv','SampleTime','Tc', ...
    'LimitOutput','on','UpperSaturationLimit','0.15','LowerSaturationLimit','-0.15','AntiWindupMode','clamping');
ev_add(mdl,P,'Charge_Power',[430 1190 30 40],'Inputs','**');
ev_add(mdl,G,'Power_FF',[500 1195 90 30],'Gain','1/(0.95*(Vpk^2/2))');
ev_add(mdl,S,'G_Sum',[620 1130 25 25],'Inputs','++');
ev_add(mdl,SAT,'G_Limit',[670 1127 35 30],'UpperLimit','0.3','LowerLimit','0');
ev_sl(mdl,'V_dcref/1','Link_Error/1'); ev_sl(mdl,'ADC_Vdc/1','Link_Error/2'); ev_sl(mdl,'Link_Error/1','Ripple_Filter/1');
ev_sl(mdl,'Ripple_Filter/1','Link_PI/1'); ev_sl(mdl,'ADC_Vbat/1','Charge_Power/1'); ev_sl(mdl,'I_Ref/1','Charge_Power/2');
ev_sl(mdl,'Charge_Power/1','Power_FF/1'); ev_sl(mdl,'Link_PI/1','G_Sum/1'); ev_sl(mdl,'Power_FF/1','G_Sum/2'); ev_sl(mdl,'G_Sum/1','G_Limit/1');
% ---- PFC current loop : current follows the shape of the grid voltage
ev_add(mdl,ABS,'Vg_Rectified',[200 700 30 28]);
ev_add(mdl,P,'I_Shape',[750 1120 30 40],'Inputs','**');
ev_add(mdl,S,'I1_Error',[820 1125 25 25],'Inputs','+-');
ev_add(mdl,G,'Kp_current',[870 1122 50 30],'Gain','Kpc');
ev_add(mdl,P,'Ratio',[820 700 30 40],'Inputs','*/');
ev_add(mdl,C,'One',[820 650 25 20],'Value','1','SampleTime','Tc');
ev_add(mdl,S,'PFC_Duty_Sum',[960 700 25 60],'Inputs','+-+');
ev_add(mdl,SAT,'PFC_Limit',[1020 715 35 30],'UpperLimit','0.97','LowerLimit','0');
ev_add(mdl,UD,'PFC_PWM_Reg',[1080 715 35 30],'SampleTime','Tc');
ev_sl(mdl,'ADC_vgrid/1','Vg_Rectified/1'); ev_sl(mdl,'G_Limit/1','I_Shape/1'); ev_sl(mdl,'Vg_Rectified/1','I_Shape/2');
ev_sl(mdl,'I_Shape/1','I1_Error/1'); ev_sl(mdl,'ADC_iLpfc/1','I1_Error/2'); ev_sl(mdl,'I1_Error/1','Kp_current/1');
ev_sl(mdl,'Vg_Rectified/1','Ratio/1'); ev_sl(mdl,'Vdc_floor/1','Ratio/2');
ev_sl(mdl,'One/1','PFC_Duty_Sum/1'); ev_sl(mdl,'Ratio/1','PFC_Duty_Sum/2'); ev_sl(mdl,'Kp_current/1','PFC_Duty_Sum/3');
ev_sl(mdl,'PFC_Duty_Sum/1','PFC_Limit/1'); ev_sl(mdl,'PFC_Limit/1','PFC_PWM_Reg/1');
ev_goto(mdl,'G_dp',[1150 720],'d_pfc'); ev_sl(mdl,'PFC_PWM_Reg/1','G_dp/1');
% grid current reference with the sign of the grid voltage (for plotting)
ev_add(mdl,'simulink/Math Operations/Sign','Vg_Sign',[870 1200 30 30]);
ev_add(mdl,P,'iref_signed',[940 1180 30 40],'Inputs','**');
ev_goto(mdl,'G_iref',[1010 1190],'iref');
ev_sl(mdl,'ADC_vgrid/1','Vg_Sign/1'); ev_sl(mdl,'I_Shape/1','iref_signed/1'); ev_sl(mdl,'Vg_Sign/1','iref_signed/2'); ev_sl(mdl,'iref_signed/1','G_iref/1');
% ---- carriers and comparators (symmetric carrier, currents sampled mid-pulse)
ev_add(mdl,'simulink/Sources/Repeating Sequence','Carrier',[1160 840 50 40],'rep_seq_t','[0 0.5 1]/fsw','rep_seq_y','[0 1 0]');
g = {'PFC_PWM_Reg','g_pfc',720; 'Buck_PWM_Reg','g_buck',900};
for k = 1:2
    n = g{k,2};
    ev_add(mdl,REL,['cmp_' n],[1260 g{k,3} 35 35],'Operator','>');
    ev_add(mdl,CONV,['num_' n],[1330 g{k,3}+3 55 28],'OutDataTypeStr','double');
    ev_goto(mdl,['G_' n],[1420 g{k,3}+7],n);
    ev_sl(mdl,[g{k,1} '/1'],['cmp_' n '/1']); ev_sl(mdl,'Carrier/1',['cmp_' n '/2']);
    ev_sl(mdl,['cmp_' n '/1'],['num_' n '/1']); ev_sl(mdl,['num_' n '/1'],['G_' n '/1']);
end
end
