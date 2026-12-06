function msg = p08_inverter(res)
%P08_INVERTER Switching model of the vehicle's traction inverter and motor
%  480 V, six IGBTs, 10 kHz space vector PWM, field oriented control of a
%  150 kW / 310 Nm interior permanent magnet motor with speed control, MTPA,
%  field weakening and regenerative braking.
mdl = 'ev_traction_inverter';
p.Vdc = 480; p.Rbat = 0.065; p.Cdc = 1500e-6; p.fsw = 10000; p.Tc = 1e-4; p.Ts = 2.5e-6;
p.pp = 4; p.psi = 0.085; p.Ld = 0.12e-3; p.Lq = 0.30e-3; p.L0 = 0.1e-3; p.Rs = 0.012;
p.Jm = 0.05; p.Jload = 0.05; p.Imax = 500; p.Tmax = 310; p.idfw_min = -350;
p.Kps = 10; p.Kis = 240; p.wc = 2*pi*600;
p.Vmax = p.Vdc/sqrt(3); p.Vfw = 0.92*p.Vmax; p.Kfw = 600; p.amtpa = p.psi/(2*(p.Lq-p.Ld));
p.Tstop = 1.0;
% speed command; the braking ramp is gentle enough to keep regen within the motor rating
p.n_t = [0 0.03 0.25 0.32 0.57 0.65 0.90 1.00]; p.n_v = [0 0 4000 4000 7000 7000 2000 2000];
p.TL_t = [0 0.27 0.275 1.0]; p.TL_v = [0 0 50 50];
[src, sen] = ev_signs();
ev_new(mdl, p.Tstop, p.Ts);
ev_vars(mdl, p);
bridge(mdl,'ee_lib/Semiconductors & Converters/IGBT (Ideal, Switching)','C','E', ...
    {'diode_param','ee.enum.semiconductors.protectionDiode.nodynamics','Vth','0.5','Ron','0.003'});
ev_add(mdl,'ee_lib/Electromechanical/Permanent Magnet/PMSM','Motor',[1060 230 90 100], ...
    'nPolePairs','pp','pm_flux_linkage','psi','Ld','Ld','Lq','Lq','L0','L0','Rs','Rs','J','Jm');
ev_ssc(mdl,'Phase_Splitter','N','Motor','N');
mechanical(mdl, src, sen);
foc_controller(mdl);
panels = {{'n_ref','rpm'},{'Te','TL'},'ia',{'id','id_ref'},{'iq','iq_ref'},'vmag','Idc'};
ev_scope(mdl,'Scope_Drive',[1560 80],panels);
ev_log(mdl,[1520 420],{'rpm','Te','TL','ia','Idc','id','iq','id_ref','iq_ref','vmag','n_ref'},10);
ev_title(mdl,[600 20],'EV traction inverter : 480 V, 150 kW interior PMSM, field oriented speed control');
ev_finish(mdl,res);
wired = ev_wirecheck(mdl, 0.05);
out = sim(mdl);
[~,ia] = ev_get(out,'ia'); [ti,idc] = ev_get(out,'Idc');
avg = @(tag,a,b) tag_avg(out,tag,a,b);
msg = sprintf(['4000 rpm: %.0f rpm, with 50 Nm load Te=%.1f Nm id=%.0f iq=%.0f A | 7000 rpm (field weakening): %.0f rpm, id=%.0f A, ' ...
    'battery %.0f A | 2000 rpm: %.0f rpm | min battery current in regen %.0f A | max |ia| %.0f A'], ...
    avg('rpm',0.30,0.32), avg('Te',0.30,0.32), avg('id',0.30,0.32), avg('iq',0.30,0.32), avg('rpm',0.62,0.65), ...
    avg('id',0.62,0.65), avg('Idc',0.62,0.65), avg('rpm',0.97,1.00), min(movmean(idc(ti>0.05),40)), max(abs(ia)));
ev_plot(out,panels,fullfile(res,[mdl '_response.png']),mdl,[0 p.Tstop]);
close_system(mdl,0);
end

function m = tag_avg(out, tag, a, b)
[t,y] = ev_get(out,tag); m = mean(y(t>a & t<b));
end

% ------------------------------------------------------------ power stage
function bridge(mdl, swLib, top, bot, prm)
ev_add(mdl,'fl_lib/Electrical/Electrical Sources/DC Voltage Source','Battery',[30 250 40 40],'v0','Vdc','Orientation','down');
ev_add(mdl,'fl_lib/Electrical/Electrical Elements/Resistor','R_battery',[70 150 30 30],'R','Rbat');
ev_meas(mdl,'I','Idc_Sensor',[130 145],'Idc');
ev_add(mdl,'fl_lib/Electrical/Electrical Elements/Capacitor','C_dclink',[170 260 40 40],'c','Cdc','r','0.002', ...
    'vc_specify','on','vc_priority','High','vc','Vdc','Orientation','down');
sw = {'S1','S4'; 'S3','S6'; 'S5','S2'}; ph = 'abc';
for k = 1:3
    x = 360 + 160*(k-1);
    for j = 1:2
        n = sw{k,j}; y = 120 + 200*(j-1);
        ev_add(mdl,swLib,n,[x y 40 60],prm{:});
        ev_from(mdl,['G_' n],[x-110 y+5],n); ev_s2ps(mdl,['C_' n],[x-42 y+6],'V');
        ev_sl(mdl,['G_' n '/1'],['C_' n '/1']); ev_ssc(mdl,['C_' n],'output',n,'G');
    end
    ev_ssc(mdl,'C_dclink','p',sw{k,1},top); ev_ssc(mdl,sw{k,2},bot,'Battery','n');
    ev_ssc(mdl,sw{k,1},bot,sw{k,2},top);
    ev_meas(mdl,'I',['I' ph(k) '_Sensor'],[820 140+110*(k-1)],['i' ph(k)]);
    ev_ssc(mdl,sw{k,1},bot,['I' ph(k) '_Sensor'],'p');
end
ev_ssc(mdl,'Battery','p','R_battery','p'); ev_ssc(mdl,'R_battery','n','Idc_Sensor','p');
ev_ssc(mdl,'Idc_Sensor','n','C_dclink','p'); ev_ssc(mdl,'C_dclink','n','Battery','n');
ev_add(mdl,'ee_lib/Connectors & References/Phase Splitter','Phase_Splitter',[960 230 40 100],'Orientation','left');
for k = 1:3, ev_ssc(mdl,['I' ph(k) '_Sensor'],'n','Phase_Splitter',ph(k)); end
ev_solver(mdl,[30 450],'Battery','n','Ts');
end

function mechanical(mdl, src, sen)
M = 'fl_lib/Mechanical/';
ev_add(mdl,[M 'Mechanical Sensors/Ideal Torque Sensor'],'Torque_Sensor',[1220 220 40 40]);
ev_add(mdl,[M 'Rotational Elements/Inertia'],'Load_Inertia',[1340 150 40 40],'inertia','Jload');
ev_add(mdl,[M 'Mechanical Sensors/Ideal Rotational Motion Sensor'],'Position_Speed_Sensor',[1340 260 40 40]);
ev_add(mdl,[M 'Mechanical Sources/Ideal Torque Source'],'Load_Torque',[1340 360 40 40]);
ev_add(mdl,[M 'Rotational Elements/Mechanical Rotational Reference'],'Frame',[1260 450 30 30]);
ev_ssc(mdl,'Motor','R','Torque_Sensor','R'); ev_ssc(mdl,'Motor','C','Frame','W');
ev_ssc(mdl,'Torque_Sensor','C','Load_Inertia','I');
ev_ssc(mdl,'Position_Speed_Sensor','R','Load_Inertia','I'); ev_ssc(mdl,'Position_Speed_Sensor','C','Frame','W');
ev_ssc(mdl,'Load_Torque','R','Load_Inertia','I'); ev_ssc(mdl,'Load_Torque','C','Frame','W');
ev_p2s(mdl,'W_PS',[1420 250],'rad/s'); ev_ssc(mdl,'Position_Speed_Sensor','W','W_PS','input');
ev_goto(mdl,'Go_wm',[1460 250],'wm'); ev_sl(mdl,'W_PS/1','Go_wm/1');
ev_p2s(mdl,'A_PS',[1420 300],'rad'); ev_ssc(mdl,'Position_Speed_Sensor','A','A_PS','input');
ev_goto(mdl,'Go_th',[1460 300],'theta'); ev_sl(mdl,'A_PS/1','Go_th/1');
ev_p2s(mdl,'T_PS',[1260 160],'N*m'); ev_ssc(mdl,'Torque_Sensor','T','T_PS','input');
ev_add(mdl,'simulink/Math Operations/Gain','T_sign',[1300 100 30 25],'Gain',num2str(sen));
ev_goto(mdl,'Go_Te',[1360 102],'Te'); ev_sl(mdl,'T_PS/1','T_sign/1'); ev_sl(mdl,'T_sign/1','Go_Te/1');
ev_from(mdl,'Fm_wm',[1000 560],'wm');
ev_add(mdl,'simulink/Math Operations/Gain','to_rpm',[1080 557 50 30],'Gain','30/pi');
ev_goto(mdl,'Go_rpm',[1160 562],'rpm'); ev_sl(mdl,'Fm_wm/1','to_rpm/1'); ev_sl(mdl,'to_rpm/1','Go_rpm/1');
ev_add(mdl,'simulink/Sources/Clock','Time_TL',[1000 620 25 25]);
ev_add(mdl,'simulink/Lookup Tables/1-D Lookup Table','Load_Profile',[1080 615 50 35], ...
    'BreakpointsForDimension1','TL_t','Table','TL_v','ExtrapMethod','Clip');
ev_add(mdl,'simulink/Math Operations/Gain','Oppose',[1180 617 40 30],'Gain',num2str(-src));
ev_s2ps(mdl,'TL_PS',[1260 625],'N*m'); ev_goto(mdl,'Go_TL',[1180 570],'TL');
ev_sl(mdl,'Time_TL/1','Load_Profile/1'); ev_sl(mdl,'Load_Profile/1','Oppose/1');
ev_sl(mdl,'Oppose/1','TL_PS/1'); ev_sl(mdl,'Load_Profile/1','Go_TL/1');
ev_ssc(mdl,'TL_PS','output','Load_Torque','S');
end

function make_controller(mdl, in, mon)
sys = [mdl '/Controller'];
add_block('built-in/Subsystem',sys,'Position',[300 650 480 1000]);
outs = [{'S1','S2','S3','S4','S5','S6'} mon];
for k = 1:numel(in)
    add_block('built-in/Inport',[sys '/' in{k}],'Position',[30 500+60*(k-1) 60 514+60*(k-1)]);
    ev_from(mdl,['Fc_' in{k}],[180 660+35*(k-1)],in{k});
    ev_sl(mdl,['Fc_' in{k} '/1'],sprintf('Controller/%d',k));
end
for k = 1:numel(outs)
    add_block('built-in/Outport',[sys '/' outs{k}],'Position',[1800 40+60*(k-1) 1830 54+60*(k-1)]);
    ev_goto(mdl,['Gc_' outs{k}],[540 650+30*(k-1)],outs{k});
    ev_sl(mdl,sprintf('Controller/%d',k),['Gc_' outs{k} '/1']);
end
end

% -------------------------------------------------------- PMSM FOC control
function foc_controller(mdl)
make_controller(mdl,{'wm','theta','ia','ib','ic'},{'id','iq','id_ref','iq_ref','vmag','n_ref'});
sys = [mdl '/Controller'];
ZOH = 'simulink/Discrete/Zero-Order Hold'; UD = 'simulink/Discrete/Unit Delay';
G = 'simulink/Math Operations/Gain'; S = 'simulink/Math Operations/Sum';
P = 'simulink/Math Operations/Product'; C = 'simulink/Sources/Constant';
TR = 'simulink/Math Operations/Trigonometric Function'; MF = 'simulink/Math Operations/Math Function';
MM = 'simulink/Math Operations/MinMax'; SAT = 'simulink/Discontinuities/Saturation';
PI = 'simulink/Discrete/Discrete PID Controller';
in = {'wm','theta','ia','ib','ic'};
for k = 1:5
    ev_add(sys,ZOH,['ADC_' in{k}],[100 496+60*(k-1) 35 30],'SampleTime','Tc');
    ev_sl(sys,[in{k} '/1'],['ADC_' in{k} '/1']);
end
% speed loop
ev_add(sys,'simulink/Sources/Clock','Time',[30 40 25 25]);
ev_add(sys,'simulink/Lookup Tables/1-D Lookup Table','Speed_Command',[90 35 60 35],'BreakpointsForDimension1','n_t','Table','n_v','ExtrapMethod','Clip');
ev_add(sys,ZOH,'Ref_Sample',[170 37 35 30],'SampleTime','Tc');
ev_add(sys,G,'rpm_to_rad',[230 37 50 30],'Gain','pi/30');
ev_add(sys,S,'Speed_Error',[310 40 25 25],'Inputs','+-');
ev_add(sys,PI,'Speed_PI',[360 32 50 40],'Controller','PI','P','Kps','I','Kis','SampleTime','Tc', ...
    'LimitOutput','on','UpperSaturationLimit','Tmax','LowerSaturationLimit','-Tmax','AntiWindupMode','clamping');
ev_sl(sys,'Time/1','Speed_Command/1'); ev_sl(sys,'Speed_Command/1','Ref_Sample/1'); ev_sl(sys,'Ref_Sample/1','rpm_to_rad/1');
ev_sl(sys,'rpm_to_rad/1','Speed_Error/1'); ev_sl(sys,'ADC_wm/1','Speed_Error/2'); ev_sl(sys,'Speed_Error/1','Speed_PI/1');
ev_sl(sys,'Ref_Sample/1','n_ref/1');
% torque -> iq reference (including reluctance torque), current limit
ev_add(sys,UD,'id_ref_z',[360 120 35 28],'SampleTime','Tc');
ev_add(sys,G,'Reluct',[430 120 60 28],'Gain','Ld-Lq');
ev_add(sys,'simulink/Math Operations/Bias','Plus_psi',[510 120 50 28],'Bias','psi');
ev_add(sys,G,'Kt',[580 120 50 28],'Gain','1.5*pp');
ev_add(sys,P,'iq_raw',[660 40 30 40],'Inputs','*/');
ev_add(sys,MF,'id_sq',[430 170 30 30],'Operator','square');
ev_add(sys,C,'Imax2',[430 210 50 22],'Value','Imax^2');
ev_add(sys,S,'iq2',[510 180 25 25],'Inputs','-+');
ev_add(sys,MF,'iq_lim',[560 175 35 35],'Operator','sqrt');
ev_add(sys,G,'neg_lim',[620 220 30 28],'Gain','-1');
ev_add(sys,'simulink/Discontinuities/Saturation Dynamic','iq_Limit',[730 40 40 60]);
ev_sl(sys,'id_ref_z/1','Reluct/1'); ev_sl(sys,'Reluct/1','Plus_psi/1'); ev_sl(sys,'Plus_psi/1','Kt/1');
ev_sl(sys,'Speed_PI/1','iq_raw/1'); ev_sl(sys,'Kt/1','iq_raw/2');
ev_sl(sys,'id_ref_z/1','id_sq/1'); ev_sl(sys,'id_sq/1','iq2/1'); ev_sl(sys,'Imax2/1','iq2/2'); ev_sl(sys,'iq2/1','iq_lim/1');
ev_sl(sys,'iq_lim/1','iq_Limit/1'); ev_sl(sys,'iq_raw/1','iq_Limit/2'); ev_sl(sys,'iq_lim/1','neg_lim/1'); ev_sl(sys,'neg_lim/1','iq_Limit/3');
% MTPA + field weakening -> id reference
ev_add(sys,C,'a_mtpa',[800 140 50 22],'Value','amtpa');
ev_add(sys,MF,'hyp',[880 130 40 40],'Operator','hypot');
ev_add(sys,S,'id_mtpa',[950 140 25 25],'Inputs','+-');
ev_sl(sys,'a_mtpa/1','hyp/1'); ev_sl(sys,'iq_Limit/1','hyp/2'); ev_sl(sys,'a_mtpa/1','id_mtpa/1'); ev_sl(sys,'hyp/1','id_mtpa/2');
ev_add(sys,UD,'vmag_z',[700 280 35 28],'SampleTime','Tc');
ev_add(sys,C,'V_fw',[700 240 40 22],'Value','Vfw');
ev_add(sys,S,'V_margin',[780 260 25 25],'Inputs','+-');
ev_add(sys,G,'K_fw',[830 258 40 30],'Gain','Kfw');
ev_add(sys,'simulink/Discrete/Discrete-Time Integrator','FW_Integrator',[900 255 40 36],'SampleTime','Tc', ...
    'LimitOutput','on','UpperSaturationLimit','0','LowerSaturationLimit','idfw_min');
ev_add(sys,S,'id_sum',[1000 200 25 25],'Inputs','++');
ev_add(sys,SAT,'id_Limit',[1050 198 35 30],'UpperLimit','0','LowerLimit','-0.9*Imax');
ev_sl(sys,'V_fw/1','V_margin/1'); ev_sl(sys,'vmag_z/1','V_margin/2'); ev_sl(sys,'V_margin/1','K_fw/1');
ev_sl(sys,'K_fw/1','FW_Integrator/1'); ev_sl(sys,'id_mtpa/1','id_sum/1'); ev_sl(sys,'FW_Integrator/1','id_sum/2');
ev_sl(sys,'id_sum/1','id_Limit/1'); ev_sl(sys,'id_Limit/1','id_ref_z/1');
ev_sl(sys,'id_Limit/1','id_ref/1'); ev_sl(sys,'iq_Limit/1','iq_ref/1');
% Clarke / Park
ev_add(sys,G,'theta_e',[170 556 40 30],'Gain','pp');
ev_add(sys,TR,'cos_e',[240 540 35 30],'Operator','cos'); ev_add(sys,TR,'sin_e',[240 590 35 30],'Operator','sin');
ev_add(sys,S,'ib_ic',[170 680 25 25],'Inputs','+-'); ev_add(sys,G,'i_beta',[220 678 60 30],'Gain','1/sqrt(3)');
ev_sl(sys,'ADC_theta/1','theta_e/1'); ev_sl(sys,'theta_e/1','cos_e/1'); ev_sl(sys,'theta_e/1','sin_e/1');
ev_sl(sys,'ADC_ib/1','ib_ic/1'); ev_sl(sys,'ADC_ic/1','ib_ic/2'); ev_sl(sys,'ib_ic/1','i_beta/1');
ev_add(sys,P,'a_c',[320 530 30 30]); ev_add(sys,P,'b_s',[320 570 30 30]); ev_add(sys,S,'i_d',[380 550 25 25],'Inputs','++');
ev_add(sys,P,'a_s',[320 630 30 30]); ev_add(sys,P,'b_c',[320 670 30 30]); ev_add(sys,S,'i_q',[380 650 25 25],'Inputs','-+');
ev_sl(sys,'ADC_ia/1','a_c/1'); ev_sl(sys,'cos_e/1','a_c/2'); ev_sl(sys,'i_beta/1','b_s/1'); ev_sl(sys,'sin_e/1','b_s/2');
ev_sl(sys,'a_c/1','i_d/1'); ev_sl(sys,'b_s/1','i_d/2');
ev_sl(sys,'ADC_ia/1','a_s/1'); ev_sl(sys,'sin_e/1','a_s/2'); ev_sl(sys,'i_beta/1','b_c/1'); ev_sl(sys,'cos_e/1','b_c/2');
ev_sl(sys,'a_s/1','i_q/1'); ev_sl(sys,'b_c/1','i_q/2');
ev_sl(sys,'i_d/1','id/1'); ev_sl(sys,'i_q/1','iq/1');
% current loops with decoupling
ev_add(sys,S,'d_err',[470 400 25 25],'Inputs','+-'); ev_add(sys,S,'q_err',[470 470 25 25],'Inputs','+-');
ev_add(sys,PI,'d_PI',[520 392 50 40],'Controller','PI','P','Ld*wc','I','Rs*wc','SampleTime','Tc', ...
    'LimitOutput','on','UpperSaturationLimit','Vmax','LowerSaturationLimit','-Vmax','AntiWindupMode','clamping');
ev_add(sys,PI,'q_PI',[520 462 50 40],'Controller','PI','P','Lq*wc','I','Rs*wc','SampleTime','Tc', ...
    'LimitOutput','on','UpperSaturationLimit','Vmax','LowerSaturationLimit','-Vmax','AntiWindupMode','clamping');
ev_add(sys,G,'we',[170 496 40 30],'Gain','pp');
ev_add(sys,G,'Lq_iq',[520 540 40 28],'Gain','Lq'); ev_add(sys,P,'dec_d',[590 535 30 35]);
ev_add(sys,G,'Ld_id',[520 600 40 28],'Gain','Ld'); ev_add(sys,'simulink/Math Operations/Bias','flux_d',[580 600 50 28],'Bias','psi');
ev_add(sys,P,'dec_q',[660 595 30 35]);
ev_add(sys,S,'v_d',[700 400 25 25],'Inputs','+-'); ev_add(sys,S,'v_q',[700 470 25 25],'Inputs','++');
ev_sl(sys,'id_Limit/1','d_err/1'); ev_sl(sys,'i_d/1','d_err/2'); ev_sl(sys,'iq_Limit/1','q_err/1'); ev_sl(sys,'i_q/1','q_err/2');
ev_sl(sys,'d_err/1','d_PI/1'); ev_sl(sys,'q_err/1','q_PI/1');
ev_sl(sys,'ADC_wm/1','we/1'); ev_sl(sys,'i_q/1','Lq_iq/1'); ev_sl(sys,'we/1','dec_d/1'); ev_sl(sys,'Lq_iq/1','dec_d/2');
ev_sl(sys,'i_d/1','Ld_id/1'); ev_sl(sys,'Ld_id/1','flux_d/1'); ev_sl(sys,'we/1','dec_q/1'); ev_sl(sys,'flux_d/1','dec_q/2');
ev_sl(sys,'d_PI/1','v_d/1'); ev_sl(sys,'dec_d/1','v_d/2'); ev_sl(sys,'q_PI/1','v_q/1'); ev_sl(sys,'dec_q/1','v_q/2');
% voltage circle limit
ev_add(sys,MF,'v_mag',[770 430 40 40],'Operator','hypot');
ev_add(sys,C,'One_V',[770 500 25 20],'Value','1');
ev_add(sys,MM,'mag_floor',[830 480 35 40],'Function','max','Inputs','2');
ev_add(sys,C,'V_max',[830 540 40 20],'Value','Vmax');
ev_add(sys,P,'ratio',[900 500 30 40],'Inputs','*/');
ev_add(sys,SAT,'Only_Shrink',[950 505 35 30],'UpperLimit','1','LowerLimit','0');
ev_add(sys,P,'vd_lim',[1010 400 30 35]); ev_add(sys,P,'vq_lim',[1010 460 30 35]);
ev_sl(sys,'v_d/1','v_mag/1'); ev_sl(sys,'v_q/1','v_mag/2'); ev_sl(sys,'v_mag/1','mag_floor/1'); ev_sl(sys,'One_V/1','mag_floor/2');
ev_sl(sys,'V_max/1','ratio/1'); ev_sl(sys,'mag_floor/1','ratio/2'); ev_sl(sys,'ratio/1','Only_Shrink/1');
ev_sl(sys,'v_d/1','vd_lim/1'); ev_sl(sys,'Only_Shrink/1','vd_lim/2'); ev_sl(sys,'v_q/1','vq_lim/1'); ev_sl(sys,'Only_Shrink/1','vq_lim/2');
ev_sl(sys,'v_mag/1','vmag_z/1'); ev_sl(sys,'v_mag/1','vmag/1');
% inverse Park with computation-delay angle advance
ev_add(sys,G,'advance',[1010 600 70 28],'Gain','1.5*Tc');
ev_add(sys,S,'theta_v',[1100 580 25 25],'Inputs','++');
ev_add(sys,TR,'cos_v',[1140 560 35 30],'Operator','cos'); ev_add(sys,TR,'sin_v',[1140 610 35 30],'Operator','sin');
ev_sl(sys,'we/1','advance/1'); ev_sl(sys,'theta_e/1','theta_v/1'); ev_sl(sys,'advance/1','theta_v/2');
ev_sl(sys,'theta_v/1','cos_v/1'); ev_sl(sys,'theta_v/1','sin_v/1');
ev_add(sys,P,'dc',[1210 380 30 30]); ev_add(sys,P,'qs',[1210 420 30 30]); ev_add(sys,S,'v_alpha',[1260 400 25 25],'Inputs','+-');
ev_add(sys,P,'ds',[1210 480 30 30]); ev_add(sys,P,'qc',[1210 520 30 30]); ev_add(sys,S,'v_beta',[1260 500 25 25],'Inputs','++');
ev_sl(sys,'vd_lim/1','dc/1'); ev_sl(sys,'cos_v/1','dc/2'); ev_sl(sys,'vq_lim/1','qs/1'); ev_sl(sys,'sin_v/1','qs/2');
ev_sl(sys,'dc/1','v_alpha/1'); ev_sl(sys,'qs/1','v_alpha/2');
ev_sl(sys,'vd_lim/1','ds/1'); ev_sl(sys,'sin_v/1','ds/2'); ev_sl(sys,'vq_lim/1','qc/1'); ev_sl(sys,'cos_v/1','qc/2');
ev_sl(sys,'ds/1','v_beta/1'); ev_sl(sys,'qc/1','v_beta/2');
ev_add(sys,G,'half_a',[1320 440 40 28],'Gain','-0.5'); ev_add(sys,G,'r32',[1320 500 50 28],'Gain','sqrt(3)/2');
ev_add(sys,S,'v_b',[1400 450 25 25],'Inputs','++'); ev_add(sys,S,'v_c',[1400 520 25 25],'Inputs','+-');
ev_sl(sys,'v_alpha/1','half_a/1'); ev_sl(sys,'v_beta/1','r32/1');
ev_sl(sys,'half_a/1','v_b/1'); ev_sl(sys,'r32/1','v_b/2'); ev_sl(sys,'half_a/1','v_c/1'); ev_sl(sys,'r32/1','v_c/2');
% space vector modulation
ev_add(sys,MM,'v_hi',[1470 600 35 50],'Function','max','Inputs','3');
ev_add(sys,MM,'v_lo',[1470 670 35 50],'Function','min','Inputs','3');
ph = {'v_alpha/1','v_b/1','v_c/1'};
for k = 1:3
    ev_sl(sys,ph{k},sprintf('v_hi/%d',k)); ev_sl(sys,ph{k},sprintf('v_lo/%d',k));
end
ev_add(sys,S,'hi_lo',[1530 640 25 25],'Inputs','++'); ev_add(sys,G,'zero_seq',[1580 637 40 30],'Gain','-0.5');
ev_sl(sys,'v_hi/1','hi_lo/1'); ev_sl(sys,'v_lo/1','hi_lo/2'); ev_sl(sys,'hi_lo/1','zero_seq/1');
ev_add(sys,'simulink/Sources/Repeating Sequence','Carrier',[1560 700 50 40],'rep_seq_t','[0 0.5 1]/fsw','rep_seq_y','[-1 1 -1]');
legs = [1 4; 3 6; 5 2]; nm = 'abc';
for k = 1:3
    y = 760 + 90*(k-1); a = nm(k);
    ev_add(sys,S,['ref_' a],[1330 y 25 25],'Inputs','++');
    ev_add(sys,G,['norm_' a],[1390 y-2 50 30],'Gain','2/Vdc');
    ev_add(sys,SAT,['clip_' a],[1470 y-2 35 30],'UpperLimit','1','LowerLimit','-1');
    ev_add(sys,UD,['PWM_reg_' a],[1530 y-2 35 30],'SampleTime','Tc');
    ev_add(sys,'simulink/Logic and Bit Operations/Relational Operator',['cmp_' a],[1600 y 35 30],'Operator','>=');
    ev_sl(sys,ph{k},['ref_' a '/1']); ev_sl(sys,'zero_seq/1',['ref_' a '/2']);
    ev_sl(sys,['ref_' a '/1'],['norm_' a '/1']); ev_sl(sys,['norm_' a '/1'],['clip_' a '/1']);
    ev_sl(sys,['clip_' a '/1'],['PWM_reg_' a '/1']); ev_sl(sys,['PWM_reg_' a '/1'],['cmp_' a '/1']);
    ev_sl(sys,'Carrier/1',['cmp_' a '/2']);
    ev_add(sys,'simulink/Logic and Bit Operations/Logical Operator',['not_' a],[1660 y+35 35 28],'Operator','NOT');
    ev_add(sys,'simulink/Signal Attributes/Data Type Conversion',['up_' a],[1720 y 55 28],'OutDataTypeStr','double');
    ev_add(sys,'simulink/Signal Attributes/Data Type Conversion',['lo_' a],[1720 y+35 55 28],'OutDataTypeStr','double');
    ev_sl(sys,['cmp_' a '/1'],['up_' a '/1']); ev_sl(sys,['cmp_' a '/1'],['not_' a '/1']); ev_sl(sys,['not_' a '/1'],['lo_' a '/1']);
    ev_sl(sys,['up_' a '/1'],sprintf('S%d/1',legs(k,1))); ev_sl(sys,['lo_' a '/1'],sprintf('S%d/1',legs(k,2)));
end
end
