function build_P05(list)
%BUILD_P05 Permanent magnet traction motor drives
%  pmsm_foc  : 480 V interior PMSM, field oriented control with SVPWM, MTPA,
%              field weakening above base speed and regenerative braking
%  bldc_hall : 48 V BLDC (e-scooter class), Hall sensor six-step commutation,
%              speed PI with PWM and current limit
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here,'..','common'));
cd(here)
res = fullfile(here,'results'); if ~isfolder(res), mkdir(res); end
logFile = fullfile(res,'build_log.txt');
if nargin < 1
    list = {'pmsm_foc','bldc_hall'};
    if isfile(logFile), delete(logFile); end
end
[src, sen] = ev_signs();
for i = 1:numel(list)
    ev_run(list{i}, @() one(list{i},res,src,sen), logFile);
end
disp('BUILD_P05 DONE')
end

function msg = one(mdl, res, src, sen)
if strcmp(mdl,'pmsm_foc')
    p.Vdc = 480; p.Rbat = 0.05; p.Cdc = 1000e-6; p.fsw = 10000; p.Tc = 1e-4; p.Ts = 2.5e-6;
    p.pp = 4; p.psi = 0.15; p.Ld = 0.6e-3; p.Lq = 1.2e-3; p.L0 = 0.4e-3; p.Rs = 0.03;
    p.Jm = 0.03; p.Jload = 0.02; p.Imax = 150; p.Tmax = 90;
    p.Kps = 7.5; p.Kis = 180; p.wc = 2*pi*600;
    p.Vmax = p.Vdc/sqrt(3); p.Vfw = 0.92*p.Vmax; p.Kfw = 150; p.amtpa = p.psi/(2*(p.Lq-p.Ld));
    p.Tstop = 1.0;
    p.n_t = [0 0.03 0.27 0.40 0.62 0.70 0.90 1.0]; p.n_v = [0 0 3000 3000 5000 5000 1000 1000];
    p.TL_t = [0 0.32 0.325 1.0]; p.TL_v = [0 0 35 35];
else
    p.Vdc = 48; p.Rbat = 0.02; p.Cdc = 2200e-6; p.fsw = 20000; p.Tc = 1e-4; p.Ts = 2e-6;
    p.pp = 4; p.psi = 0.015; p.thc = pi/6; p.Ld = 1e-4; p.Lq = 1e-4; p.L0 = 8e-5; p.Rs = 0.03;
    p.Jm = 0.002; p.Jload = 0.003; p.Ilim = 90;
    p.Kps = 0.02; p.Kis = 0.8; p.Tstop = 0.5;
    p.n_t = [0 0.15 0.27 0.41 0.5]; p.n_v = [0 2000 2000 3000 3000];
    p.TL_t = [0 0.2 0.205 0.5]; p.TL_v = [0.5 0.5 5 5];
end
ev_new(mdl, p.Tstop, p.Ts);
ev_vars(mdl, p);
if strcmp(mdl,'pmsm_foc')
    bridge(mdl,'ee_lib/Semiconductors & Converters/IGBT (Ideal, Switching)','C','E', ...
        {'diode_param','ee.enum.semiconductors.protectionDiode.nodynamics','Vth','0.5','Ron','0.01'});
    ev_add(mdl,'ee_lib/Electromechanical/Permanent Magnet/PMSM','Motor',[1060 230 90 100], ...
        'nPolePairs','pp','pm_flux_linkage','psi','Ld','Ld','Lq','Lq','L0','L0','Rs','Rs','J','Jm');
else
    bridge(mdl,'ee_lib/Semiconductors & Converters/MOSFET (Ideal, Switching)','D','S', ...
        {'Rds','0.004','Vth','0.5'});
    ev_add(mdl,'ee_lib/Electromechanical/Permanent Magnet/BLDC','Motor',[1060 230 90 100], ...
        'nPolePairs','pp','pm_flux_linkage','psi','theta_constant','thc','Ld','Ld','Lq','Lq','L0','L0','Rs','Rs','J','Jm');
end
ev_ssc(mdl,'Phase_Splitter','N','Motor','N');
mechanical(mdl, src, sen);
if strcmp(mdl,'pmsm_foc')
    foc_controller(mdl);
    panels = {{'n_ref','rpm'},{'Te','TL'},'ia',{'id','id_ref'},{'iq','iq_ref'},'vmag','Idc'};
    extra = {'id','iq','id_ref','iq_ref','vmag','n_ref'};
else
    hall_controller(mdl);
    panels = {{'n_ref','rpm'},{'Te','TL'},'ia',{'Ha','Hb','Hc'},'duty','Idc'};
    extra = {'Ha','Hb','Hc','duty','n_ref'};
end
ev_scope(mdl,'Scope_Drive',[1560 80],panels);
ev_log(mdl,[1520 420],[{'rpm','Te','TL','ia','Idc'} extra],10);
ev_title(mdl,[600 20],sprintf('Traction motor drive : %s',mdl));
ev_finish(mdl,res);
out = sim(mdl);
[~,ia] = ev_get(out,'ia'); [ti,idc] = ev_get(out,'Idc');
avg = @(tag,a,b) tag_avg(out,tag,a,b);
if strcmp(mdl,'pmsm_foc')
    msg = sprintf(['3000 rpm: %.0f rpm, loaded 35 Nm: Te=%.1f Nm id=%.1f iq=%.1f A | 5000 rpm (field weakening): %.0f rpm, id=%.1f A | ' ...
        '1000 rpm: %.0f rpm | min battery current in regen %.1f A | max |ia| %.1f A'], ...
        avg('rpm',0.29,0.32), avg('Te',0.37,0.40), avg('id',0.37,0.40), avg('iq',0.37,0.40), avg('rpm',0.67,0.70), avg('id',0.67,0.70), ...
        avg('rpm',0.97,1.0), min(movmean(idc(ti>0.05),40)), max(abs(ia)));
else
    msg = sprintf('2000 rpm: %.0f rpm (no load), %.0f rpm (5 Nm, Te=%.2f) | 3000 rpm: %.0f rpm, Idc=%.1f A | max |ia| %.1f A', ...
        avg('rpm',0.18,0.2), avg('rpm',0.25,0.27), avg('Te',0.25,0.27), avg('rpm',0.47,0.5), avg('Idc',0.47,0.5), max(abs(ia)));
end
ev_plot(out,panels,fullfile(res,[mdl '_response.png']),mdl,[0 p.Tstop]);
close_system(mdl,0);
end

function m = tag_avg(out, tag, a, b)
% mean of a logged signal between times a and b (each signal has its own time base)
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
    'LimitOutput','on','UpperSaturationLimit','0','LowerSaturationLimit','-120');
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

% ------------------------------------------------- BLDC Hall sensor control
function hall_controller(mdl)
make_controller(mdl,{'wm','theta','ia','ib','ic'},{'Ha','Hb','Hc','duty','n_ref'});
sys = [mdl '/Controller'];
G = 'simulink/Math Operations/Gain'; S = 'simulink/Math Operations/Sum';
C = 'simulink/Sources/Constant'; MF = 'simulink/Math Operations/Math Function';
CMP = 'simulink/Logic and Bit Operations/Compare To Constant';
LOG = 'simulink/Logic and Bit Operations/Logical Operator';
CONV = 'simulink/Signal Attributes/Data Type Conversion';
LUT = 'simulink/Lookup Tables/1-D Lookup Table';
% Hall sensors (digital, 120 electrical degrees apart)
ev_add(sys,'simulink/Discrete/Unit Delay','ADC_theta',[45 561 35 28],'SampleTime','Ts');
ev_add(sys,G,'theta_e_deg',[100 560 80 30],'Gain','pp*180/pi');
ev_sl(sys,'theta/1','ADC_theta/1'); ev_sl(sys,'ADC_theta/1','theta_e_deg/1');
off = [30 150 270]; h = {'Ha','Hb','Hc'};
ev_add(sys,C,'Deg360',[200 800 35 22],'Value','360');
for k = 1:3
    y = 540 + 80*(k-1);
    ev_add(sys,'simulink/Math Operations/Bias',['off_' h{k}],[220 y 60 28],'Bias',num2str(-off(k)));
    ev_add(sys,MF,['mod_' h{k}],[310 y-3 35 35],'Operator','mod');
    ev_add(sys,CMP,['hall_' h{k}],[380 y 60 28],'relop','<','const','180');
    ev_add(sys,CONV,['num_' h{k}],[460 y 55 28],'OutDataTypeStr','double');
    ev_sl(sys,'theta_e_deg/1',['off_' h{k} '/1']); ev_sl(sys,['off_' h{k} '/1'],['mod_' h{k} '/1']);
    ev_sl(sys,'Deg360/1',['mod_' h{k} '/2']); ev_sl(sys,['mod_' h{k} '/1'],['hall_' h{k} '/1']);
    ev_sl(sys,['hall_' h{k} '/1'],['num_' h{k} '/1']); ev_sl(sys,['num_' h{k} '/1'],[h{k} '/1']);
end
ev_add(sys,G,'x4',[540 540 30 28],'Gain','4'); ev_add(sys,G,'x2',[540 620 30 28],'Gain','2');
ev_add(sys,S,'Hall_Code',[610 610 25 40],'Inputs','+++');
ev_sl(sys,'num_Ha/1','x4/1'); ev_sl(sys,'num_Hb/1','x2/1');
ev_sl(sys,'x4/1','Hall_Code/1'); ev_sl(sys,'x2/1','Hall_Code/2'); ev_sl(sys,'num_Hc/1','Hall_Code/3');
ev_add(sys,LUT,'Sector_Decoder',[670 612 50 35],'BreakpointsForDimension1','1:6','Table','[5 3 4 1 0 2]', ...
    'InterpMethod','Nearest','ExtrapMethod','Clip');
ev_sl(sys,'Hall_Code/1','Sector_Decoder/1');
% speed loop
ev_add(sys,'simulink/Sources/Clock','Time',[30 40 25 25]);
ev_add(sys,LUT,'Speed_Command',[90 35 60 35],'BreakpointsForDimension1','n_t','Table','n_v','ExtrapMethod','Clip');
ev_add(sys,'simulink/Discrete/Unit Delay','ADC_w',[100 495 35 30],'SampleTime','Tc');
ev_add(sys,'simulink/Discrete/Zero-Order Hold','Ref_Sample',[170 37 35 30],'SampleTime','Tc');
ev_add(sys,G,'rpm_to_rad',[230 37 50 30],'Gain','pi/30');
ev_add(sys,S,'Speed_Error',[310 40 25 25],'Inputs','+-');
ev_add(sys,'simulink/Discrete/Discrete PID Controller','Speed_PI',[360 32 50 40],'Controller','PI','P','Kps','I','Kis', ...
    'SampleTime','Tc','LimitOutput','on','UpperSaturationLimit','0.95','LowerSaturationLimit','-0.5','AntiWindupMode','clamping');
ev_sl(sys,'Time/1','Speed_Command/1'); ev_sl(sys,'Speed_Command/1','Ref_Sample/1'); ev_sl(sys,'Ref_Sample/1','rpm_to_rad/1');
ev_sl(sys,'rpm_to_rad/1','Speed_Error/1'); ev_sl(sys,'wm/1','ADC_w/1'); ev_sl(sys,'ADC_w/1','Speed_Error/2');
ev_sl(sys,'Speed_Error/1','Speed_PI/1'); ev_sl(sys,'Speed_PI/1','duty/1'); ev_sl(sys,'Ref_Sample/1','n_ref/1');
% negative torque request: advance the commutation by 180 degrees
ev_add(sys,CMP,'Reverse_Torque',[450 90 60 28],'relop','<','const','0');
ev_add(sys,CONV,'Rev_num',[530 90 55 28],'OutDataTypeStr','double');
ev_add(sys,G,'x3',[610 90 30 28],'Gain','3');
ev_add(sys,S,'Shifted_Sector',[770 600 25 25],'Inputs','++');
ev_add(sys,C,'Six',[770 650 25 20],'Value','6');
ev_add(sys,MF,'Mod6',[830 595 35 35],'Operator','mod');
ev_add(sys,'simulink/Math Operations/Bias','Index',[890 598 40 28],'Bias','1');
ev_sl(sys,'Speed_PI/1','Reverse_Torque/1'); ev_sl(sys,'Reverse_Torque/1','Rev_num/1'); ev_sl(sys,'Rev_num/1','x3/1');
ev_sl(sys,'Sector_Decoder/1','Shifted_Sector/1'); ev_sl(sys,'x3/1','Shifted_Sector/2');
ev_sl(sys,'Shifted_Sector/1','Mod6/1'); ev_sl(sys,'Six/1','Mod6/2'); ev_sl(sys,'Mod6/1','Index/1');
% PWM and cycle-by-cycle current limit
ev_add(sys,'simulink/Math Operations/Abs','Duty_Mag',[450 160 30 28]);
ev_add(sys,'simulink/Sources/Repeating Sequence','Sawtooth',[450 210 50 35],'rep_seq_t','[0 1]/fsw','rep_seq_y','[0 1]');
ev_add(sys,'simulink/Logic and Bit Operations/Relational Operator','PWM',[540 170 35 35],'Operator','>');
ev_sl(sys,'Speed_PI/1','Duty_Mag/1'); ev_sl(sys,'Duty_Mag/1','PWM/1'); ev_sl(sys,'Sawtooth/1','PWM/2');
in = {'ia','ib','ic'};
ev_add(sys,'simulink/Signal Routing/Mux','I_mux',[160 260 5 90],'Inputs','3');
for k = 1:3
    ev_add(sys,'simulink/Discrete/Unit Delay',['ADC_' in{k}],[90 258+32*(k-1) 35 28],'SampleTime','Ts');
    ev_sl(sys,[in{k} '/1'],['ADC_' in{k} '/1']); ev_sl(sys,['ADC_' in{k} '/1'],sprintf('I_mux/%d',k));
end
ev_add(sys,'simulink/Math Operations/Abs','I_abs',[200 290 30 28]);
ev_add(sys,'simulink/Math Operations/MinMax','I_peak',[260 290 35 28],'Function','max','Inputs','1');
ev_add(sys,CMP,'Current_OK',[330 290 60 28],'relop','<','const','Ilim');
ev_add(sys,LOG,'PWM_Enable',[640 200 30 45],'Operator','AND');
ev_sl(sys,'I_mux/1','I_abs/1'); ev_sl(sys,'I_abs/1','I_peak/1'); ev_sl(sys,'I_peak/1','Current_OK/1');
ev_sl(sys,'PWM/1','PWM_Enable/1'); ev_sl(sys,'Current_OK/1','PWM_Enable/2');
% commutation table  (rows: phase a, b, c ; sectors 1..6)
hi = {'[0 0 0 1 1 0]','[1 0 0 0 0 1]','[0 1 1 0 0 0]'};
lo = {'[1 1 0 0 0 0]','[0 0 1 1 0 0]','[0 0 0 0 1 1]'};
legs = [1 4; 3 6; 5 2]; nm = 'abc';
for k = 1:3
    y = 720 + 100*(k-1); a = nm(k);
    ev_add(sys,LUT,['High_' a],[980 y 50 35],'BreakpointsForDimension1','1:6','Table',hi{k},'InterpMethod','Nearest','ExtrapMethod','Clip');
    ev_add(sys,LUT,['Low_' a],[980 y+45 50 35],'BreakpointsForDimension1','1:6','Table',lo{k},'InterpMethod','Nearest','ExtrapMethod','Clip');
    ev_add(sys,CONV,['PWM_num_' a],[980 y-35 55 25],'OutDataTypeStr','double');
    ev_add(sys,'simulink/Math Operations/Product',['Chop_' a],[1080 y 30 35]);
    ev_sl(sys,'Index/1',['High_' a '/1']); ev_sl(sys,'Index/1',['Low_' a '/1']);
    ev_sl(sys,'PWM_Enable/1',['PWM_num_' a '/1']);
    ev_sl(sys,['High_' a '/1'],['Chop_' a '/1']); ev_sl(sys,['PWM_num_' a '/1'],['Chop_' a '/2']);
    ev_sl(sys,['Chop_' a '/1'],sprintf('S%d/1',legs(k,1))); ev_sl(sys,['Low_' a '/1'],sprintf('S%d/1',legs(k,2)));
end
end
