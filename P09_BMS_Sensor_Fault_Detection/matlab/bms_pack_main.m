%% bms_pack_main.m
%  Complete Battery Management System for a 4-cell series pack, with sensor
%  fault detection, isolation, correction and operator handling.
%  This script:
%    1) defines every variable in the base workspace
%    2) builds the Simulink model BMS_pack.slx block by block (standard blocks only)
%    3) runs the test cases (software fault injection)
%    4) prints a results table, writes a summary file and saves graphs
%  Run:  bms_pack_main          (build + tests)
%  Live dashboard:              bms_pack_live   (continuous run; saves the session and shows the report here when it ends)
%  Report of the last live run: bms_live_report = true; bms_pack_main
%     (the same test and healthy-run graphs and the same results table, drawn from what you did on the dashboard)

if ~exist('bms_build_only','var'), bms_build_only = false; end

%% ------------------------------------------------------------------ 1. VARIABLES
mdl     = 'BMS_pack';
thisdir = fileparts(mfilename('fullpath'));
if isempty(thisdir), thisdir = pwd; end
cd(thisdir);

% Live-session report:  bms_live_report = true; bms_pack_main   (bms_pack_live starts it automatically when it ends)
if exist('bms_live_report','var') && bms_live_report
    bms_live_report = false;
    bms_show_live_report(thisdir);
    return
end

Ncell = 4;            % cells in series
Ts    = 1;            % sample time [s]
Tstop = 7199;         % stop time [s]

% sensor noise (standard deviations) and seeds
sigV = 0.002;  sigI = 0.01;  sigT = 0.1;
seedV = [11 12 13 14];  seedI = 2;  seedT = [31 32 33 34];  seedN = 4;

% OCV curve (replace with dataset values if available)
ocv_soc = 0:0.05:1;
ocv_v   = [3.00 3.25 3.40 3.48 3.53 3.57 3.60 3.63 3.66 3.70 3.74 ...
           3.79 3.84 3.89 3.94 3.99 4.04 4.08 4.12 4.16 4.20];
SOCmin = 0;  SOCmax = 1;  sat_lo = 0;  sat_hi = 1;  Vnom = 3.7;

% nominal (new) cell
R0 = 0.05;  R1 = 0.02;  C1 = 2000;  R2 = 0.03;  C2 = 20000;
Qn = 2;     eta = 0.99;
a1 = exp(-Ts/(R1*C1));
a2 = exp(-Ts/(R2*C2));

% true pack: every cell is a little different (capacity fade, resistance rise, start SOC)
soh_cap_true = [1.00 0.98 0.92 0.97];          % true capacity state of health
Qc           = Qn*soh_cap_true;                % true capacity of each cell [Ah]
R0c          = R0*[1.00 1.03 1.10 0.98];       % true ohmic resistance of each cell
soc0_true    = [0.90 0.88 0.92 0.90];          % true initial SOC of each cell

% model inside the BMS (about 4 % different from the nominal cell)
mR0 = R0*1.04;  mR1 = R1*0.96;  mC1 = C1*1.04;
mR2 = R2*1.04;  mC2 = C2*0.96;  mQn = Qn*0.96;  meta = 1.0;
ma1 = exp(-Ts/(mR1*mC1));
ma2 = exp(-Ts/(mR2*mC2));
soc0_guess = 0.88*ones(1,Ncell);
Qn_new = Qn;  R0_new = R0;                     % reference values for SOH

% thermal model and thermal management
Tamb = 25;  Rth = 40;  Cth = 40;  Gfan = 0.1;
T_fan_on = 26.5;  T_fan_off = 25.8;  T_derate = 45;  Tmax = 60;

% passive balancing
Rbal = 33;  dSOC_bal = 0.01;  bal_enable = 1;

% SOC observer and SOH / resistance estimators
Ls = 0.02;  use_R0_adapt = 1;  mu_R = 0.15;
R0_lo = 0.5*R0_new;  R0_hi = 3*R0_new;
dsoc_valid = 0.2;  SOHq_max = 1.2;

% fault detection
thr = 0.05;  Np = 5;  nu = 0.008;  hlim = 1;  warm = 300;
thr_gross = 0.5;  gsus = 0.1*hlim;  flag_on = 0.5;  thr_recheck = thr;

% protection limits
Vmax = 4.25;  Vmin = 2.8;  Imax = 5;

% power limits and current control
Vmax_op = 4.2;  Vmin_op = 3.0;  Imax_dis = 4;  Imax_chg = 2;  soc_low = 0.05;

% supervisor (operator handling)
T_ack = 120;        % time allowed to acknowledge the warning [s]
N_recheck = 30;     % healthy samples needed to accept a replaced sensor
limp_derate = 0.5;  % current reduction while running on the estimate

% fault settings (changed for every test)
fault_cell     = 2;                                  % cell whose voltage sensor is faulty
fault_mask     = double((1:Ncell) == fault_cell);
t_fault        = 3000;      % fault starts
t_repair       = 1e9;       % sensor replaced (fault ends)
fault_offset   = 0;         % voltage sensor offset [V]
fault_slope    = 0;         % voltage sensor drift [V/s]
fault_drop     = 0;         % 1 = dropout (reads 0)
fault_stuck    = 0;         % 1 = stuck at last value
fault_noise    = 0;         % extra noise standard deviation [V]
fault_i_offset = 0;         % current sensor offset [A]
t_ack_op       = 1e9;       % time the operator acknowledges
t_recheck_op   = 1e9;       % time the operator requests a recheck
hw_inject      = 0;         % voltage injected from hardware / dashboard [V]
hw_noise       = 0;         % noise (std dev) injected from hardware / dashboard [V]
op_ack_btn     = 0;         % dashboard buttons
op_recheck_btn = 0;
op_trip_reset  = 0;         % dashboard button: reset a protection trip

% current request (positive = discharge), repeats every 600 s
tI  = (0:Ts:Tstop)';
ph  = mod(tI,600);
Ipr = 1.0*(ph<300) + 2.0*(ph>=300 & ph<360) - 1.0*(ph>=480 & ph<540) + 0.5*(ph>=540);
I_ts = timeseries(Ipr,tI);

% names and colours shared by the scopes and by all result graphs
cellNames = {'Cell 1','Cell 2','Cell 3','Cell 4'};
pre = @(p) cellfun(@(c) [p c],cellNames,'UniformOutput',false);     % prefix every cell name
cc4  = [0 0.447 0.741; 0.850 0.325 0.098; 0.200 0.627 0.173; 0.494 0.184 0.556];   % one colour per cell
dk   = [0.15 0.15 0.15];

%% ------------------------------------------------------------------ 2. BUILD MODEL
slxfile = fullfile(thisdir,[mdl '.slx']);
rebuild = true;
if bms_build_only && exist(slxfile,'file')          % live dashboard: reuse the saved model if it is current
    try
        load_system(slxfile);
        rebuild = ~(getSimulinkBlockHandle([mdl '/Sensors_And_Fault_Injection/Log_v_inject']) > 0 && getSimulinkBlockHandle([mdl '/Protection/Trip_Reset_Button']) > 0 && getSimulinkBlockHandle([mdl '/Scopes/Sel_V_meas']) > 0);
    catch
        rebuild = true;
    end
end
if rebuild
load_system('simulink');
if bdIsLoaded(mdl), close_system(mdl,0); end
if exist(slxfile,'file'), delete(slxfile); end
new_system(mdl);
set_param(mdl,'SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
    'FixedStep','Ts','StartTime','0','StopTime','Tstop','ReturnWorkspaceOutputs','on');

% ---------------- 2.1 Battery_Pack (true cells, bleed resistors, thermal)
s = newsub(mdl,'Battery_Pack',{'I_pack','bal_cmd','fan_cmd'},{'V_cell','SOC_true','T_cell','V_pack'});
bU(s,'V_Previous','Vnom');
bP(s,'Bleed_Product','2');           bG(s,'Bleed_Conductance','1/Rbal');
bS(s,'Cell_Current','++');
ln(s,'bal_cmd/1','Bleed_Product/1'); ln(s,'V_Previous/1','Bleed_Product/2');
ln(s,'Bleed_Product/1','Bleed_Conductance/1');
ln(s,'I_pack/1','Cell_Current/1');   ln(s,'Bleed_Conductance/1','Cell_Current/2');
bC(s,'Coulomb_Factor','-eta./(3600*Qc)'); bP(s,'Coulomb_Gain','2'); ln(s,'Coulomb_Factor/1','Coulomb_Gain/2');
bInt(s,'SOC_Integrator','soc0_true'); bSat(s,'SOC_Limit','SOCmax','SOCmin'); bLut(s,'OCV_Lookup');
bC(s,'Cell_R0','R0c'); bP(s,'R0_Drop','2'); ln(s,'Cell_R0/1','R0_Drop/2');
bU(s,'RC1_State','0'); bG(s,'RC1_Decay','a1'); bG(s,'RC1_Input','R1*(1-a1)'); bS(s,'RC1_Sum','++');
bU(s,'RC2_State','0'); bG(s,'RC2_Decay','a2'); bG(s,'RC2_Input','R2*(1-a2)'); bS(s,'RC2_Sum','++');
bS(s,'Terminal_Voltage','+---');     bS(s,'Pack_Voltage','+');
ln(s,'Cell_Current/1','Coulomb_Gain/1'); ln(s,'Coulomb_Gain/1','SOC_Integrator/1');
ln(s,'SOC_Integrator/1','SOC_Limit/1');  ln(s,'SOC_Limit/1','OCV_Lookup/1');
ln(s,'Cell_Current/1','R0_Drop/1');
ln(s,'RC1_State/1','RC1_Decay/1'); ln(s,'RC1_Decay/1','RC1_Sum/1');
ln(s,'Cell_Current/1','RC1_Input/1'); ln(s,'RC1_Input/1','RC1_Sum/2'); ln(s,'RC1_Sum/1','RC1_State/1');
ln(s,'RC2_State/1','RC2_Decay/1'); ln(s,'RC2_Decay/1','RC2_Sum/1');
ln(s,'Cell_Current/1','RC2_Input/1'); ln(s,'RC2_Input/1','RC2_Sum/2'); ln(s,'RC2_Sum/1','RC2_State/1');
ln(s,'OCV_Lookup/1','Terminal_Voltage/1'); ln(s,'R0_Drop/1','Terminal_Voltage/2');
ln(s,'RC1_State/1','Terminal_Voltage/3');  ln(s,'RC2_State/1','Terminal_Voltage/4');
ln(s,'Terminal_Voltage/1','V_cell/1'); ln(s,'Terminal_Voltage/1','V_Previous/1');
ln(s,'Terminal_Voltage/1','Pack_Voltage/1'); ln(s,'Pack_Voltage/1','V_pack/1');
ln(s,'SOC_Limit/1','SOC_true/1');
% thermal: Cth*dT/dt = I^2*R0 - (T-Tamb)*(1/Rth + fan*Gfan)
bP(s,'I_Squared','2');  bP(s,'Joule_Heat','2'); ln(s,'Cell_R0/1','Joule_Heat/2');
bG(s,'Fan_Conductance','Gfan'); bC(s,'Natural_Conductance','1/Rth'); bS(s,'Total_Conductance','++');
bC(s,'Ambient_Temp','Tamb'); bS(s,'T_Minus_Tamb','+-'); bP(s,'Heat_Loss','2');
bS(s,'Heat_Balance','+-'); bG(s,'Thermal_Capacity','1/Cth'); bInt(s,'Temp_Integrator','Tamb');
ln(s,'Cell_Current/1','I_Squared/1'); ln(s,'Cell_Current/1','I_Squared/2'); ln(s,'I_Squared/1','Joule_Heat/1');
ln(s,'fan_cmd/1','Fan_Conductance/1'); ln(s,'Natural_Conductance/1','Total_Conductance/1');
ln(s,'Fan_Conductance/1','Total_Conductance/2');
ln(s,'Temp_Integrator/1','T_Minus_Tamb/1'); ln(s,'Ambient_Temp/1','T_Minus_Tamb/2');
ln(s,'T_Minus_Tamb/1','Heat_Loss/1'); ln(s,'Total_Conductance/1','Heat_Loss/2');
ln(s,'Joule_Heat/1','Heat_Balance/1'); ln(s,'Heat_Loss/1','Heat_Balance/2');
ln(s,'Heat_Balance/1','Thermal_Capacity/1'); ln(s,'Thermal_Capacity/1','Temp_Integrator/1');
ln(s,'Temp_Integrator/1','T_cell/1');

% ---------------- 2.2 Sensors_And_Fault_Injection
s = newsub(mdl,'Sensors_And_Fault_Injection',{'V_cell','I_pack','T_cell'},{'V_meas','I_meas','T_meas'});
bStep(s,'Fault_Start','t_fault'); bStep(s,'Fault_End','t_repair'); bS(s,'Fault_Window','+-');
ln(s,'Fault_Start/1','Fault_Window/1'); ln(s,'Fault_End/1','Fault_Window/2');
bG(s,'Offset_Fault','fault_offset');
addb(s,L('ramp'),'Drift_Ramp','slope','fault_slope','start','t_fault'); bP(s,'Drift_Fault','2');
addb(s,L('rnd'),'Extra_Noise_Source','Mean','0','Variance','1','Seed','seedN','SampleTime','Ts');
bG(s,'Noise_Fault_Size','fault_noise'); bP(s,'Noise_Fault','2');
bC(s,'HW_Injected_Voltage','hw_inject');
bG(s,'HW_Noise_Size','hw_noise');
bS(s,'Fault_Voltage','+++++'); bC(s,'Fault_Cell_Mask','fault_mask'); bP(s,'Fault_To_Cell','2'); ln(s,'Fault_Cell_Mask/1','Fault_To_Cell/2');
ln(s,'Fault_Window/1','Offset_Fault/1');
ln(s,'Drift_Ramp/1','Drift_Fault/1'); ln(s,'Fault_Window/1','Drift_Fault/2');
ln(s,'Extra_Noise_Source/1','Noise_Fault_Size/1'); ln(s,'Noise_Fault_Size/1','Noise_Fault/1');
ln(s,'Fault_Window/1','Noise_Fault/2');
ln(s,'Offset_Fault/1','Fault_Voltage/1'); ln(s,'Drift_Fault/1','Fault_Voltage/2');
ln(s,'Noise_Fault/1','Fault_Voltage/3');  ln(s,'HW_Injected_Voltage/1','Fault_Voltage/4');
ln(s,'Extra_Noise_Source/1','HW_Noise_Size/1'); ln(s,'HW_Noise_Size/1','Fault_Voltage/5');
ln(s,'Fault_Voltage/1','Fault_To_Cell/1');
addb(s,L('tws'),'Log_v_inject','VariableName','log_v_inject','SaveFormat','Array','MaxDataPoints','inf','SampleTime','-1');
ln(s,'Fault_Voltage/1','Log_v_inject/1');          % total voltage injected on the faulty sensor (saved for the live report)
addb(s,L('rnd'),'V_Noise','Mean','0','Variance','sigV^2','Seed','seedV','SampleTime','Ts');
bS(s,'V_Sensor_Sum','+++');
ln(s,'V_cell/1','V_Sensor_Sum/1'); ln(s,'V_Noise/1','V_Sensor_Sum/2'); ln(s,'Fault_To_Cell/1','V_Sensor_Sum/3');
% stuck-at
bG(s,'Stuck_Size','fault_stuck'); bP(s,'Stuck_To_Cell','2'); ln(s,'Fault_Cell_Mask/1','Stuck_To_Cell/2'); bCmp(s,'Stuck_Flag','>','flag_on');
bU(s,'Stuck_Hold','0'); bW(s,'Stuck_Switch');
ln(s,'Fault_Window/1','Stuck_Size/1'); ln(s,'Stuck_Size/1','Stuck_To_Cell/1'); ln(s,'Stuck_To_Cell/1','Stuck_Flag/1');
ln(s,'Stuck_Hold/1','Stuck_Switch/1'); ln(s,'Stuck_Flag/1','Stuck_Switch/2'); ln(s,'V_Sensor_Sum/1','Stuck_Switch/3');
ln(s,'Stuck_Switch/1','Stuck_Hold/1');
% dropout
bG(s,'Drop_Size','fault_drop'); bP(s,'Drop_To_Cell','2'); ln(s,'Fault_Cell_Mask/1','Drop_To_Cell/2'); bCmp(s,'Drop_Flag','>','flag_on');
bC(s,'Zero','0'); bW(s,'Dropout_Switch');
ln(s,'Fault_Window/1','Drop_Size/1'); ln(s,'Drop_Size/1','Drop_To_Cell/1'); ln(s,'Drop_To_Cell/1','Drop_Flag/1');
ln(s,'Zero/1','Dropout_Switch/1'); ln(s,'Drop_Flag/1','Dropout_Switch/2'); ln(s,'Stuck_Switch/1','Dropout_Switch/3');
ln(s,'Dropout_Switch/1','V_meas/1');
% current sensor
addb(s,L('rnd'),'I_Noise','Mean','0','Variance','sigI^2','Seed','seedI','SampleTime','Ts');
bG(s,'Current_Offset_Fault','fault_i_offset'); bS(s,'I_Sensor_Sum','+++');
ln(s,'Fault_Window/1','Current_Offset_Fault/1');
ln(s,'I_pack/1','I_Sensor_Sum/1'); ln(s,'I_Noise/1','I_Sensor_Sum/2'); ln(s,'Current_Offset_Fault/1','I_Sensor_Sum/3');
ln(s,'I_Sensor_Sum/1','I_meas/1');
% temperature sensors
addb(s,L('rnd'),'T_Noise','Mean','0','Variance','sigT^2','Seed','seedT','SampleTime','Ts');
bS(s,'T_Sensor_Sum','++');
ln(s,'T_cell/1','T_Sensor_Sum/1'); ln(s,'T_Noise/1','T_Sensor_Sum/2'); ln(s,'T_Sensor_Sum/1','T_meas/1');

% ---------------- 2.3 State_Estimators (SOC and voltage observer for every cell)
s = newsub(mdl,'State_Estimators',{'V_meas','I_meas','freeze','bal_cmd','R0_hat'}, ...
    {'V_hat','SOC_hat','Voc_dyn','I_cell_est','SOC_min','SOC_mean'});
bU(s,'V_hat_Previous','Vnom'); bP(s,'Bleed_Estimate','2'); bG(s,'Bleed_Conductance','1/Rbal');
bS(s,'Cell_Current_Estimate','++');
ln(s,'bal_cmd/1','Bleed_Estimate/1'); ln(s,'V_hat_Previous/1','Bleed_Estimate/2');
ln(s,'Bleed_Estimate/1','Bleed_Conductance/1');
ln(s,'I_meas/1','Cell_Current_Estimate/1'); ln(s,'Bleed_Conductance/1','Cell_Current_Estimate/2');
ln(s,'Cell_Current_Estimate/1','I_cell_est/1');
bG(s,'Model_Coulomb_Gain','-meta/(3600*mQn)');
bS(s,'Innovation','+-'); bG(s,'Observer_Gain','Ls'); bC(s,'Zero_Correction','0'); bW(s,'Correction_Gate');
bS(s,'SOC_Rate','++'); bInt(s,'SOC_hat_Integrator','soc0_guess'); bSat(s,'SOC_hat_Limit','SOCmax','SOCmin');
bLut(s,'Model_OCV_Lookup');
bU(s,'Model_RC1_State','0'); bG(s,'Model_RC1_Decay','ma1'); bG(s,'Model_RC1_Input','mR1*(1-ma1)'); bS(s,'Model_RC1_Sum','++');
bU(s,'Model_RC2_State','0'); bG(s,'Model_RC2_Decay','ma2'); bG(s,'Model_RC2_Input','mR2*(1-ma2)'); bS(s,'Model_RC2_Sum','++');
bC(s,'Fixed_R0','mR0'); bC(s,'Use_Adapted_R0','use_R0_adapt'); bW(s,'R0_Select'); bP(s,'Model_R0_Drop','2');
bS(s,'Voc_Dynamic','+--'); bS(s,'V_hat_Sum','+-');
ln(s,'Cell_Current_Estimate/1','Model_Coulomb_Gain/1'); ln(s,'Model_Coulomb_Gain/1','SOC_Rate/1');
ln(s,'V_meas/1','Innovation/1'); ln(s,'V_hat_Sum/1','Innovation/2'); ln(s,'Innovation/1','Observer_Gain/1');
ln(s,'Zero_Correction/1','Correction_Gate/1'); ln(s,'freeze/1','Correction_Gate/2'); ln(s,'Observer_Gain/1','Correction_Gate/3');
ln(s,'Correction_Gate/1','SOC_Rate/2'); ln(s,'SOC_Rate/1','SOC_hat_Integrator/1');
ln(s,'SOC_hat_Integrator/1','SOC_hat_Limit/1'); ln(s,'SOC_hat_Limit/1','Model_OCV_Lookup/1');
ln(s,'Model_RC1_State/1','Model_RC1_Decay/1'); ln(s,'Model_RC1_Decay/1','Model_RC1_Sum/1');
ln(s,'Cell_Current_Estimate/1','Model_RC1_Input/1'); ln(s,'Model_RC1_Input/1','Model_RC1_Sum/2'); ln(s,'Model_RC1_Sum/1','Model_RC1_State/1');
ln(s,'Model_RC2_State/1','Model_RC2_Decay/1'); ln(s,'Model_RC2_Decay/1','Model_RC2_Sum/1');
ln(s,'Cell_Current_Estimate/1','Model_RC2_Input/1'); ln(s,'Model_RC2_Input/1','Model_RC2_Sum/2'); ln(s,'Model_RC2_Sum/1','Model_RC2_State/1');
ln(s,'R0_hat/1','R0_Select/1'); ln(s,'Use_Adapted_R0/1','R0_Select/2'); ln(s,'Fixed_R0/1','R0_Select/3');
ln(s,'R0_Select/1','Model_R0_Drop/1'); ln(s,'Cell_Current_Estimate/1','Model_R0_Drop/2');
ln(s,'Model_OCV_Lookup/1','Voc_Dynamic/1'); ln(s,'Model_RC1_State/1','Voc_Dynamic/2'); ln(s,'Model_RC2_State/1','Voc_Dynamic/3');
ln(s,'Voc_Dynamic/1','V_hat_Sum/1'); ln(s,'Model_R0_Drop/1','V_hat_Sum/2');
ln(s,'V_hat_Sum/1','V_hat/1'); ln(s,'V_hat_Sum/1','V_hat_Previous/1');
ln(s,'SOC_hat_Limit/1','SOC_hat/1'); ln(s,'Voc_Dynamic/1','Voc_dyn/1');
bM(s,'Lowest_Cell_SOC','min','1'); bS(s,'SOC_Total','+'); bG(s,'Mean_Gain','1/Ncell');
ln(s,'SOC_hat_Limit/1','Lowest_Cell_SOC/1'); ln(s,'Lowest_Cell_SOC/1','SOC_min/1');
ln(s,'SOC_hat_Limit/1','SOC_Total/1'); ln(s,'SOC_Total/1','Mean_Gain/1'); ln(s,'Mean_Gain/1','SOC_mean/1');

% ---------------- 2.4 SOH_And_Power_Estimators
s = newsub(mdl,'SOH_And_Power_Estimators',{'V_bms','I_cell_est','freeze','SOC_hat','fault_cell','Voc_dyn'}, ...
    {'R0_hat','SOH_R','SOH_Q','I_dis_lim','I_chg_lim','P_dis_lim'});
addb(s,L('clk'),'Time','SampleTime','Ts'); bCmp(s,'Armed','>=','warm'); bD(s,'Armed_Double');
ln(s,'Time/1','Armed/1'); ln(s,'Armed/1','Armed_Double/1');
% resistance estimator (LMS on voltage and current steps): e = dV + R0_hat*dI ; R0_hat <- R0_hat - mu_R*dI*e
bU(s,'V_Delay','Vnom'); bS(s,'Delta_V','+-'); bU(s,'I_Delay','0'); bS(s,'Delta_I','+-');
ln(s,'V_bms/1','V_Delay/1'); ln(s,'V_bms/1','Delta_V/1'); ln(s,'V_Delay/1','Delta_V/2');
ln(s,'I_cell_est/1','I_Delay/1'); ln(s,'I_cell_est/1','Delta_I/1'); ln(s,'I_Delay/1','Delta_I/2');
bU(s,'R0_State','mR0'); bP(s,'Predicted_Step','2'); bS(s,'Step_Error','++'); bP(s,'Gradient','2');
bG(s,'Adapt_Gain','-mu_R'); bL(s,'Not_Frozen','NOT','1'); bL(s,'Adapt_Enable','AND','2');
bC(s,'No_Update','0'); bW(s,'Adapt_Switch'); bS(s,'R0_Update','++'); bSat(s,'R0_Limit','R0_hi','R0_lo');
ln(s,'R0_State/1','Predicted_Step/1'); ln(s,'Delta_I/1','Predicted_Step/2');
ln(s,'Delta_V/1','Step_Error/1'); ln(s,'Predicted_Step/1','Step_Error/2');
ln(s,'Delta_I/1','Gradient/1'); ln(s,'Step_Error/1','Gradient/2'); ln(s,'Gradient/1','Adapt_Gain/1');
ln(s,'freeze/1','Not_Frozen/1'); ln(s,'Not_Frozen/1','Adapt_Enable/1'); ln(s,'Armed/1','Adapt_Enable/2');
ln(s,'Adapt_Gain/1','Adapt_Switch/1'); ln(s,'Adapt_Enable/1','Adapt_Switch/2'); ln(s,'No_Update/1','Adapt_Switch/3');
ln(s,'R0_State/1','R0_Update/1'); ln(s,'Adapt_Switch/1','R0_Update/2');
ln(s,'R0_Update/1','R0_Limit/1'); ln(s,'R0_Limit/1','R0_State/1'); ln(s,'R0_State/1','R0_hat/1');
% resistance SOH = 2 - R0_hat/R0_new, limited to 0..1
bG(s,'R_Ratio','-1/R0_new'); bC(s,'Two','2'); bS(s,'SOH_R_Sum','++'); bSat(s,'SOH_R_Limit','sat_hi','sat_lo');
ln(s,'R0_State/1','R_Ratio/1'); ln(s,'Two/1','SOH_R_Sum/1'); ln(s,'R_Ratio/1','SOH_R_Sum/2');
ln(s,'SOH_R_Sum/1','SOH_R_Limit/1'); ln(s,'SOH_R_Limit/1','SOH_R/1');
% capacity estimator: Q_hat = Ah removed / SOC change (after warm-up, for a change larger than dsoc_valid)
bP(s,'Armed_Current','2'); bG(s,'Ah_Gain','1/3600'); bInt(s,'Ah_Counter','0');
ln(s,'I_cell_est/1','Armed_Current/1'); ln(s,'Armed_Double/1','Armed_Current/2');
ln(s,'Armed_Current/1','Ah_Gain/1'); ln(s,'Ah_Gain/1','Ah_Counter/1');
bU(s,'SOC_Ref_Memory','0'); bW(s,'SOC_Ref_Hold'); bS(s,'SOC_Change','+-');
ln(s,'SOC_Ref_Memory/1','SOC_Ref_Hold/1'); ln(s,'Armed/1','SOC_Ref_Hold/2'); ln(s,'SOC_hat/1','SOC_Ref_Hold/3');
ln(s,'SOC_Ref_Hold/1','SOC_Ref_Memory/1'); ln(s,'SOC_Ref_Hold/1','SOC_Change/1'); ln(s,'SOC_hat/1','SOC_Change/2');
bSat(s,'SOC_Change_Limit','SOCmax','dsoc_valid'); bP(s,'Capacity_Divide','*/');
bCmp(s,'Change_Is_Large','>','dsoc_valid'); bL(s,'Cell_Not_Faulty','NOT','1'); bL(s,'Capacity_Valid','AND','2');
bU(s,'Q_Memory','mQn'); bW(s,'Q_Hold'); bG(s,'Q_Ratio','1/Qn_new'); bSat(s,'SOH_Q_Limit','SOHq_max','sat_lo');
ln(s,'SOC_Change/1','SOC_Change_Limit/1'); ln(s,'Ah_Counter/1','Capacity_Divide/1'); ln(s,'SOC_Change_Limit/1','Capacity_Divide/2');
ln(s,'SOC_Change/1','Change_Is_Large/1'); ln(s,'fault_cell/1','Cell_Not_Faulty/1');
ln(s,'Change_Is_Large/1','Capacity_Valid/1'); ln(s,'Cell_Not_Faulty/1','Capacity_Valid/2');
ln(s,'Capacity_Divide/1','Q_Hold/1'); ln(s,'Capacity_Valid/1','Q_Hold/2'); ln(s,'Q_Memory/1','Q_Hold/3');
ln(s,'Q_Hold/1','Q_Memory/1'); ln(s,'Q_Hold/1','Q_Ratio/1'); ln(s,'Q_Ratio/1','SOH_Q_Limit/1'); ln(s,'SOH_Q_Limit/1','SOH_Q/1');
% power limits: I_dis = (Voc_dyn - Vmin_op)/R0_hat ; I_chg = (Vmax_op - Voc_dyn)/R0_hat ; weakest cell decides
bC(s,'Lower_Voltage','Vmin_op'); bS(s,'Discharge_Headroom','+-'); bP(s,'Discharge_Divide','*/');
bM(s,'Weakest_Discharge','min','1'); bSat(s,'Discharge_Limit','Imax_dis','sat_lo');
bC(s,'Upper_Voltage','Vmax_op'); bS(s,'Charge_Headroom','+-'); bP(s,'Charge_Divide','*/');
bM(s,'Weakest_Charge','min','1'); bSat(s,'Charge_Limit','Imax_chg','sat_lo');
bS(s,'Pack_Voltage_BMS','+'); bP(s,'Discharge_Power','2');
ln(s,'Voc_dyn/1','Discharge_Headroom/1'); ln(s,'Lower_Voltage/1','Discharge_Headroom/2');
ln(s,'Discharge_Headroom/1','Discharge_Divide/1'); ln(s,'R0_State/1','Discharge_Divide/2');
ln(s,'Discharge_Divide/1','Weakest_Discharge/1'); ln(s,'Weakest_Discharge/1','Discharge_Limit/1'); ln(s,'Discharge_Limit/1','I_dis_lim/1');
ln(s,'Upper_Voltage/1','Charge_Headroom/1'); ln(s,'Voc_dyn/1','Charge_Headroom/2');
ln(s,'Charge_Headroom/1','Charge_Divide/1'); ln(s,'R0_State/1','Charge_Divide/2');
ln(s,'Charge_Divide/1','Weakest_Charge/1'); ln(s,'Weakest_Charge/1','Charge_Limit/1'); ln(s,'Charge_Limit/1','I_chg_lim/1');
ln(s,'V_bms/1','Pack_Voltage_BMS/1'); ln(s,'Discharge_Limit/1','Discharge_Power/1'); ln(s,'Pack_Voltage_BMS/1','Discharge_Power/2');
ln(s,'Discharge_Power/1','P_dis_lim/1');

% ---------------- 2.5 Fault_Detection_And_Isolation
s = newsub(mdl,'Fault_Detection_And_Isolation',{'V_meas','V_hat','reset'}, ...
    {'residual','fault_cell','freeze','v_fault','i_fault','fault_any','resid_ok','cusum'});
bS(s,'Residual','+-'); addb(s,L('abs'),'Abs_Residual');
addb(s,L('clk'),'Time','SampleTime','Ts'); bCmp(s,'Armed_After_Warmup','>=','warm'); bL(s,'Not_Reset','NOT','1');
bCmp(s,'Over_Threshold','>','thr'); bL(s,'Exceed_And_Armed','AND','3');
ln(s,'V_meas/1','Residual/1'); ln(s,'V_hat/1','Residual/2'); ln(s,'Residual/1','Abs_Residual/1'); ln(s,'Residual/1','residual/1');
ln(s,'Time/1','Armed_After_Warmup/1'); ln(s,'reset/1','Not_Reset/1'); ln(s,'Abs_Residual/1','Over_Threshold/1');
ln(s,'Over_Threshold/1','Exceed_And_Armed/1'); ln(s,'Armed_After_Warmup/1','Exceed_And_Armed/2'); ln(s,'Not_Reset/1','Exceed_And_Armed/3');
% persistence counter
bU(s,'Count_Delay','0'); bC(s,'One','1'); bS(s,'Count_Plus_One','++'); bC(s,'Count_Reset','0'); bW(s,'Count_Switch');
bCmp(s,'Persist_Detect','>=','Np');
ln(s,'Count_Delay/1','Count_Plus_One/1'); ln(s,'One/1','Count_Plus_One/2');
ln(s,'Count_Plus_One/1','Count_Switch/1'); ln(s,'Exceed_And_Armed/1','Count_Switch/2'); ln(s,'Count_Reset/1','Count_Switch/3');
ln(s,'Count_Switch/1','Count_Delay/1'); ln(s,'Count_Switch/1','Persist_Detect/1');
% CUSUM
bC(s,'CUSUM_Allowance','nu'); bU(s,'CUSUM_Delay','0'); bS(s,'CUSUM_Sum','++-'); bC(s,'CUSUM_Floor','0');
bM(s,'CUSUM_Max','max','2'); bL(s,'CUSUM_Armed','AND','2'); bC(s,'CUSUM_Reset','0'); bW(s,'CUSUM_Arm_Switch');
bCmp(s,'CUSUM_Detect','>','hlim'); bCmp(s,'CUSUM_Suspect','>','gsus');
ln(s,'CUSUM_Delay/1','CUSUM_Sum/1'); ln(s,'Abs_Residual/1','CUSUM_Sum/2'); ln(s,'CUSUM_Allowance/1','CUSUM_Sum/3');
ln(s,'CUSUM_Sum/1','CUSUM_Max/1'); ln(s,'CUSUM_Floor/1','CUSUM_Max/2');
ln(s,'Armed_After_Warmup/1','CUSUM_Armed/1'); ln(s,'Not_Reset/1','CUSUM_Armed/2');
ln(s,'CUSUM_Max/1','CUSUM_Arm_Switch/1'); ln(s,'CUSUM_Armed/1','CUSUM_Arm_Switch/2'); ln(s,'CUSUM_Reset/1','CUSUM_Arm_Switch/3');
ln(s,'CUSUM_Arm_Switch/1','CUSUM_Delay/1'); ln(s,'CUSUM_Arm_Switch/1','CUSUM_Detect/1'); ln(s,'CUSUM_Arm_Switch/1','cusum/1');
ln(s,'CUSUM_Delay/1','CUSUM_Suspect/1');
% gross check
bCmp(s,'Gross_Check','>','thr_gross'); bL(s,'Gross_And_Armed','AND','3');
ln(s,'Abs_Residual/1','Gross_Check/1'); ln(s,'Gross_Check/1','Gross_And_Armed/1');
ln(s,'Armed_After_Warmup/1','Gross_And_Armed/2'); ln(s,'Not_Reset/1','Gross_And_Armed/3');
% detection and latch (cleared by the reset input after a successful recheck)
bL(s,'Any_Detect','OR','3'); bU(s,'Latch_Memory','0'); bL(s,'Latch_Or','OR','2'); bL(s,'Fault_Latch','AND','2');
ln(s,'Persist_Detect/1','Any_Detect/1'); ln(s,'CUSUM_Detect/1','Any_Detect/2'); ln(s,'Gross_And_Armed/1','Any_Detect/3');
ln(s,'Any_Detect/1','Latch_Or/1'); ln(s,'Latch_Memory/1','Latch_Or/2');
ln(s,'Latch_Or/1','Fault_Latch/1'); ln(s,'Not_Reset/1','Fault_Latch/2');
ln(s,'Fault_Latch/1','Latch_Memory/1'); ln(s,'Fault_Latch/1','fault_cell/1');
% freeze observer correction while a deviation is suspected
bL(s,'Freeze_Logic','OR','3');
ln(s,'Over_Threshold/1','Freeze_Logic/1'); ln(s,'CUSUM_Suspect/1','Freeze_Logic/2'); ln(s,'Fault_Latch/1','Freeze_Logic/3');
ln(s,'Freeze_Logic/1','freeze/1');
% isolation: one cell flagged -> that voltage sensor ; all cells flagged -> current sensor
bD(s,'Flags_To_Double'); bS(s,'Flag_Count','+'); bCmp(s,'All_Cells_Flagged','>=','Ncell'); bCmp(s,'Any_Cell_Flagged','>=','flag_on');
bL(s,'Not_All','NOT','1'); bL(s,'Voltage_Sensor_Fault','AND','2');
ln(s,'Fault_Latch/1','Flags_To_Double/1'); ln(s,'Flags_To_Double/1','Flag_Count/1');
ln(s,'Flag_Count/1','All_Cells_Flagged/1'); ln(s,'Flag_Count/1','Any_Cell_Flagged/1');
ln(s,'All_Cells_Flagged/1','Not_All/1'); ln(s,'Any_Cell_Flagged/1','Voltage_Sensor_Fault/1'); ln(s,'Not_All/1','Voltage_Sensor_Fault/2');
ln(s,'Voltage_Sensor_Fault/1','v_fault/1'); ln(s,'All_Cells_Flagged/1','i_fault/1'); ln(s,'Any_Cell_Flagged/1','fault_any/1');
% residual healthy on every cell (used for the recheck after sensor replacement)
bCmp(s,'Residual_Small','<','thr_recheck'); bL(s,'All_Residuals_Small','AND','1');
ln(s,'Abs_Residual/1','Residual_Small/1'); ln(s,'Residual_Small/1','All_Residuals_Small/1'); ln(s,'All_Residuals_Small/1','resid_ok/1');

% ---------------- 2.6 Selector
s = newsub(mdl,'Selector',{'V_meas','V_hat','fault_cell','i_fault'},{'V_bms'});
bL(s,'Not_Current_Fault','NOT','1'); bL(s,'Use_Estimate','AND','2'); bW(s,'Voltage_Selector');
ln(s,'i_fault/1','Not_Current_Fault/1'); ln(s,'fault_cell/1','Use_Estimate/1'); ln(s,'Not_Current_Fault/1','Use_Estimate/2');
ln(s,'V_hat/1','Voltage_Selector/1'); ln(s,'Use_Estimate/1','Voltage_Selector/2'); ln(s,'V_meas/1','Voltage_Selector/3');
ln(s,'Voltage_Selector/1','V_bms/1');

% ---------------- 2.7 Cell_Balancing (passive: bleed the cells that are above the lowest cell)
s = newsub(mdl,'Cell_Balancing',{'SOC_hat','fault_any'},{'bal_cmd'});
bM(s,'Lowest_SOC','min','1'); bS(s,'SOC_Above_Lowest','+-'); bCmp(s,'Needs_Bleed','>','dSOC_bal');
bC(s,'Balancing_Enabled','bal_enable'); bCmp(s,'Enabled_Flag','>','flag_on'); bL(s,'No_Fault','NOT','1');
bL(s,'Bleed_Logic','AND','3'); bD(s,'Bleed_To_Double');
ln(s,'SOC_hat/1','Lowest_SOC/1'); ln(s,'SOC_hat/1','SOC_Above_Lowest/1'); ln(s,'Lowest_SOC/1','SOC_Above_Lowest/2');
ln(s,'SOC_Above_Lowest/1','Needs_Bleed/1'); ln(s,'Balancing_Enabled/1','Enabled_Flag/1'); ln(s,'fault_any/1','No_Fault/1');
ln(s,'Needs_Bleed/1','Bleed_Logic/1'); ln(s,'Enabled_Flag/1','Bleed_Logic/2'); ln(s,'No_Fault/1','Bleed_Logic/3');
ln(s,'Bleed_Logic/1','Bleed_To_Double/1'); ln(s,'Bleed_To_Double/1','bal_cmd/1');

% ---------------- 2.8 Thermal_Management (fan with hysteresis, current derating)
s = newsub(mdl,'Thermal_Management',{'T_meas'},{'fan_cmd','derate'});
bM(s,'Hottest_Cell','max','1'); bCmp(s,'Above_Fan_On','>','T_fan_on'); bCmp(s,'Above_Fan_Off','>','T_fan_off');
bU(s,'Fan_Memory','0'); bL(s,'Keep_Running','AND','2'); bL(s,'Fan_Logic','OR','2'); bD(s,'Fan_To_Double');
ln(s,'T_meas/1','Hottest_Cell/1'); ln(s,'Hottest_Cell/1','Above_Fan_On/1'); ln(s,'Hottest_Cell/1','Above_Fan_Off/1');
ln(s,'Fan_Memory/1','Keep_Running/1'); ln(s,'Above_Fan_Off/1','Keep_Running/2');
ln(s,'Above_Fan_On/1','Fan_Logic/1'); ln(s,'Keep_Running/1','Fan_Logic/2');
ln(s,'Fan_Logic/1','Fan_Memory/1'); ln(s,'Fan_Logic/1','Fan_To_Double/1'); ln(s,'Fan_To_Double/1','fan_cmd/1');
bC(s,'Max_Temp','Tmax'); bS(s,'Temp_Margin','+-'); bG(s,'Derate_Slope','1/(Tmax-T_derate)'); bSat(s,'Derate_Limit','sat_hi','sat_lo');
ln(s,'Max_Temp/1','Temp_Margin/1'); ln(s,'Hottest_Cell/1','Temp_Margin/2');
ln(s,'Temp_Margin/1','Derate_Slope/1'); ln(s,'Derate_Slope/1','Derate_Limit/1'); ln(s,'Derate_Limit/1','derate/1');

% ---------------- 2.9 Protection
s = newsub(mdl,'Protection',{'V_bms','I_meas','T_meas','reset'},{'prot_trip'});
bCmp(s,'Over_Voltage','>','Vmax'); bL(s,'Any_Over_Voltage','OR','1');
bCmp(s,'Under_Voltage','<','Vmin'); bL(s,'Any_Under_Voltage','OR','1');
addb(s,L('abs'),'Abs_Current'); bCmp(s,'Over_Current','>','Imax');
bCmp(s,'Over_Temperature','>','Tmax'); bL(s,'Any_Over_Temperature','OR','1');
bL(s,'Any_Trip','OR','4'); bU(s,'Trip_Memory','0'); bL(s,'Trip_Latch','OR','2');
% the trip is held until it is reset (successful recheck of the sensors, or the dashboard button) AND the cause is gone
bC(s,'Trip_Reset_Button','op_trip_reset'); bCmp(s,'Reset_Pressed','>','flag_on'); bL(s,'Reset_Or','OR','2');
bL(s,'Not_Reset','NOT','1'); bL(s,'Keep_Trip','AND','2');
ln(s,'V_bms/1','Over_Voltage/1'); ln(s,'Over_Voltage/1','Any_Over_Voltage/1');
ln(s,'V_bms/1','Under_Voltage/1'); ln(s,'Under_Voltage/1','Any_Under_Voltage/1');
ln(s,'I_meas/1','Abs_Current/1'); ln(s,'Abs_Current/1','Over_Current/1');
ln(s,'T_meas/1','Over_Temperature/1'); ln(s,'Over_Temperature/1','Any_Over_Temperature/1');
ln(s,'Any_Over_Voltage/1','Any_Trip/1'); ln(s,'Any_Under_Voltage/1','Any_Trip/2');
ln(s,'Over_Current/1','Any_Trip/3'); ln(s,'Any_Over_Temperature/1','Any_Trip/4');
ln(s,'Trip_Reset_Button/1','Reset_Pressed/1'); ln(s,'reset/1','Reset_Or/1'); ln(s,'Reset_Pressed/1','Reset_Or/2'); ln(s,'Reset_Or/1','Not_Reset/1');
ln(s,'Trip_Memory/1','Keep_Trip/1'); ln(s,'Not_Reset/1','Keep_Trip/2');
ln(s,'Any_Trip/1','Trip_Latch/1'); ln(s,'Keep_Trip/1','Trip_Latch/2');
ln(s,'Trip_Latch/1','Trip_Memory/1'); ln(s,'Trip_Latch/1','prot_trip/1');

% ---------------- 2.10 Supervisor (warning, acknowledge timer, supply stop, recheck after replacement)
s = newsub(mdl,'Supervisor',{'fault_any','resid_ok','prot_trip'}, ...
    {'mode','contactor_en','limp','latch_reset','time_left','acked'});
% operator inputs: a Step (scripted tests) or a Constant changed from the dashboard
bStep(s,'Op_Ack_Step','t_ack_op'); bC(s,'Op_Ack_Button','op_ack_btn'); bS(s,'Op_Ack_Sum','++'); bCmp(s,'Op_Ack','>','flag_on');
bStep(s,'Op_Recheck_Step','t_recheck_op'); bC(s,'Op_Recheck_Button','op_recheck_btn'); bS(s,'Op_Recheck_Sum','++'); bCmp(s,'Op_Recheck','>','flag_on');
ln(s,'Op_Ack_Step/1','Op_Ack_Sum/1'); ln(s,'Op_Ack_Button/1','Op_Ack_Sum/2'); ln(s,'Op_Ack_Sum/1','Op_Ack/1');
ln(s,'Op_Recheck_Step/1','Op_Recheck_Sum/1'); ln(s,'Op_Recheck_Button/1','Op_Recheck_Sum/2'); ln(s,'Op_Recheck_Sum/1','Op_Recheck/1');
% acknowledged = fault AND (acknowledge pressed OR already acknowledged)
bU(s,'Acked_Memory','0'); bL(s,'Ack_Or','OR','2'); bL(s,'Acked','AND','2');
ln(s,'Op_Ack/1','Ack_Or/1'); ln(s,'Acked_Memory/1','Ack_Or/2');
ln(s,'fault_any/1','Acked/1'); ln(s,'Ack_Or/1','Acked/2'); ln(s,'Acked/1','Acked_Memory/1');
% timer runs while the warning is not acknowledged
bU(s,'Shutdown_Memory','0'); bL(s,'Not_Acked','NOT','1'); bL(s,'Not_Shutdown_Before','NOT','1'); bL(s,'Timer_Run','AND','3');
bU(s,'Timer_Delay','0'); bC(s,'Timer_Step','Ts'); bS(s,'Timer_Plus','++'); bC(s,'Timer_Zero','0'); bW(s,'Timer_Switch');
bCmp(s,'Ack_Timeout','>=','T_ack');
ln(s,'Acked/1','Not_Acked/1'); ln(s,'Shutdown_Memory/1','Not_Shutdown_Before/1');
ln(s,'fault_any/1','Timer_Run/1'); ln(s,'Not_Acked/1','Timer_Run/2'); ln(s,'Not_Shutdown_Before/1','Timer_Run/3');
ln(s,'Timer_Delay/1','Timer_Plus/1'); ln(s,'Timer_Step/1','Timer_Plus/2');
ln(s,'Timer_Plus/1','Timer_Switch/1'); ln(s,'Timer_Run/1','Timer_Switch/2'); ln(s,'Timer_Zero/1','Timer_Switch/3');
ln(s,'Timer_Switch/1','Timer_Delay/1'); ln(s,'Timer_Switch/1','Ack_Timeout/1');
% recheck counter: sensor accepted after N_recheck healthy samples in a row
bL(s,'Recheck_Run','AND','3'); bU(s,'Recheck_Delay','0'); bC(s,'Recheck_One','1'); bS(s,'Recheck_Plus','++');
bC(s,'Recheck_Zero','0'); bW(s,'Recheck_Switch'); bCmp(s,'Recheck_Pass','>=','N_recheck');
ln(s,'Op_Recheck/1','Recheck_Run/1'); ln(s,'fault_any/1','Recheck_Run/2'); ln(s,'resid_ok/1','Recheck_Run/3');
ln(s,'Recheck_Delay/1','Recheck_Plus/1'); ln(s,'Recheck_One/1','Recheck_Plus/2');
ln(s,'Recheck_Plus/1','Recheck_Switch/1'); ln(s,'Recheck_Run/1','Recheck_Switch/2'); ln(s,'Recheck_Zero/1','Recheck_Switch/3');
ln(s,'Recheck_Switch/1','Recheck_Delay/1'); ln(s,'Recheck_Switch/1','Recheck_Pass/1');
% supply stop latch: set by timeout, cleared by a successful recheck
bL(s,'Shutdown_Or','OR','2'); bL(s,'Not_Pass','NOT','1'); bL(s,'Shutdown','AND','2');
ln(s,'Ack_Timeout/1','Shutdown_Or/1'); ln(s,'Shutdown_Memory/1','Shutdown_Or/2'); ln(s,'Recheck_Pass/1','Not_Pass/1');
ln(s,'Shutdown_Or/1','Shutdown/1'); ln(s,'Not_Pass/1','Shutdown/2'); ln(s,'Shutdown/1','Shutdown_Memory/1');
bU(s,'Reset_Delay','0'); ln(s,'Recheck_Pass/1','Reset_Delay/1'); ln(s,'Reset_Delay/1','latch_reset/1');
% contactor, limp mode, mode number
bL(s,'Not_Shutdown','NOT','1'); bL(s,'Not_Trip','NOT','1'); bL(s,'Contactor_Logic','AND','2'); bD(s,'Contactor_To_Double');
ln(s,'Shutdown/1','Not_Shutdown/1'); ln(s,'prot_trip/1','Not_Trip/1');
ln(s,'Not_Shutdown/1','Contactor_Logic/1'); ln(s,'Not_Trip/1','Contactor_Logic/2');
ln(s,'Contactor_Logic/1','Contactor_To_Double/1'); ln(s,'Contactor_To_Double/1','contactor_en/1');
bL(s,'Limp_Mode','AND','2'); ln(s,'fault_any/1','Limp_Mode/1'); ln(s,'Not_Shutdown/1','Limp_Mode/2'); ln(s,'Limp_Mode/1','limp/1');
bD(s,'Fault_To_Double'); bC(s,'Mode_Shutdown','2'); bW(s,'Mode_Switch_1');
bL(s,'Recheck_Active','AND','2'); bC(s,'Mode_Recheck','3'); bW(s,'Mode_Switch_2');
ln(s,'fault_any/1','Fault_To_Double/1');
ln(s,'Mode_Shutdown/1','Mode_Switch_1/1'); ln(s,'Shutdown/1','Mode_Switch_1/2'); ln(s,'Fault_To_Double/1','Mode_Switch_1/3');
ln(s,'Op_Recheck/1','Recheck_Active/1'); ln(s,'fault_any/1','Recheck_Active/2');
ln(s,'Mode_Recheck/1','Mode_Switch_2/1'); ln(s,'Recheck_Active/1','Mode_Switch_2/2'); ln(s,'Mode_Switch_1/1','Mode_Switch_2/3');
ln(s,'Mode_Switch_2/1','mode/1');
bC(s,'Ack_Time','T_ack'); bS(s,'Time_Left_Sum','+-'); bC(s,'Time_Floor','0'); bM(s,'Time_Left_Max','max','2');
ln(s,'Ack_Time/1','Time_Left_Sum/1'); ln(s,'Timer_Switch/1','Time_Left_Sum/2');
ln(s,'Time_Left_Sum/1','Time_Left_Max/1'); ln(s,'Time_Floor/1','Time_Left_Max/2'); ln(s,'Time_Left_Max/1','time_left/1');
bD(s,'Acked_To_Double'); ln(s,'Acked/1','Acked_To_Double/1'); ln(s,'Acked_To_Double/1','acked/1');

% ---------------- 2.11 Current_Control (power limits, thermal derating, limp-home derating)
s = newsub(mdl,'Current_Control',{'I_req','I_dis_lim','I_chg_lim','derate','limp','SOC_min'},{'I_cmd'});
bC(s,'Limp_Factor','limp_derate'); bC(s,'Full_Factor','1'); bW(s,'Limp_Switch'); bP(s,'Total_Derate','2');
ln(s,'Limp_Factor/1','Limp_Switch/1'); ln(s,'limp/1','Limp_Switch/2'); ln(s,'Full_Factor/1','Limp_Switch/3');
ln(s,'derate/1','Total_Derate/1'); ln(s,'Limp_Switch/1','Total_Derate/2');
bG(s,'Max_Discharge','Imax_dis'); bM(s,'Discharge_Min','min','2'); bCmp(s,'SOC_Not_Empty','>','soc_low'); bD(s,'SOC_Ok_Double');
bP(s,'Upper_Limit','2');
ln(s,'Total_Derate/1','Max_Discharge/1'); ln(s,'I_dis_lim/1','Discharge_Min/1'); ln(s,'Max_Discharge/1','Discharge_Min/2');
ln(s,'SOC_min/1','SOC_Not_Empty/1'); ln(s,'SOC_Not_Empty/1','SOC_Ok_Double/1');
ln(s,'Discharge_Min/1','Upper_Limit/1'); ln(s,'SOC_Ok_Double/1','Upper_Limit/2');
bG(s,'Max_Charge','Imax_chg'); bM(s,'Charge_Min','min','2'); bG(s,'Lower_Limit','-1');
ln(s,'Total_Derate/1','Max_Charge/1'); ln(s,'I_chg_lim/1','Charge_Min/1'); ln(s,'Max_Charge/1','Charge_Min/2');
ln(s,'Charge_Min/1','Lower_Limit/1');
bM(s,'Apply_Lower','max','2'); bM(s,'Apply_Upper','min','2');
ln(s,'I_req/1','Apply_Lower/1'); ln(s,'Lower_Limit/1','Apply_Lower/2');
ln(s,'Apply_Lower/1','Apply_Upper/1'); ln(s,'Upper_Limit/1','Apply_Upper/2'); ln(s,'Apply_Upper/1','I_cmd/1');

% ---------------- 2.12 Scopes (and logging to workspace)
sig = {'V_meas','V_bms','V_true','V_hat','residual','fault_cell','SOC_true','SOC_hat','T_cell', ...
       'I_pack','I_meas','bal_cmd','fan_cmd','mode','contactor','R0_hat','SOH_R','SOH_Q', ...
       'I_dis_lim','cusum','time_left','v_fault','i_fault','prot_trip','acked','SOC_min'};
s = newsub(mdl,'Scopes',sig,{});
for k = 1:numel(sig)
    nm = sig{k};
    bD(s,['D_' nm]);
    addb(s,L('tws'),['Log_' nm],'VariableName',['log_' nm],'SaveFormat','Array','MaxDataPoints','inf','SampleTime','-1');
    ln(s,[nm '/1'],['D_' nm '/1']); ln(s,['D_' nm '/1'],['Log_' nm '/1']);
end
addb(s,L('mux'),'Voltage_Mux','Inputs','3'); addb(s,L('scp'),'Voltage_Scope');
for nm = {'V_meas','V_bms','V_true'}          % pick the cell with the faulty sensor out of the 4-cell vector
    addb(s,'simulink/Signal Routing/Selector',['Sel_' nm{1}],'IndexMode','One-based','NumberOfDimensions','1', ...
        'IndexOptionArray',{'Index vector (dialog)'},'IndexParamArray',{'fault_cell'},'InputPortWidth','Ncell');
end
ln(s,'D_V_meas/1','Sel_V_meas/1'); ln(s,'D_V_bms/1','Sel_V_bms/1'); ln(s,'D_V_true/1','Sel_V_true/1');
ln(s,'Sel_V_meas/1','Voltage_Mux/1'); ln(s,'Sel_V_bms/1','Voltage_Mux/2'); ln(s,'Sel_V_true/1','Voltage_Mux/3'); ln(s,'Voltage_Mux/1','Voltage_Scope/1');
addb(s,L('scp'),'Residual_Scope');   ln(s,'D_residual/1','Residual_Scope/1');
addb(s,L('scp'),'Fault_Flag_Scope'); ln(s,'D_fault_cell/1','Fault_Flag_Scope/1');
addb(s,L('mux'),'SOC_Mux','Inputs','2'); addb(s,L('scp'),'SOC_Scope');
ln(s,'D_SOC_true/1','SOC_Mux/1'); ln(s,'D_SOC_hat/1','SOC_Mux/2'); ln(s,'SOC_Mux/1','SOC_Scope/1');
addb(s,L('mux'),'Mode_Mux','Inputs','2'); addb(s,L('scp'),'Mode_And_Contactor_Scope');
ln(s,'D_mode/1','Mode_Mux/1'); ln(s,'D_contactor/1','Mode_Mux/2'); ln(s,'Mode_Mux/1','Mode_And_Contactor_Scope/1');
addb(s,L('scp'),'Temperature_Scope'); ln(s,'D_T_cell/1','Temperature_Scope/1');
addb(s,L('scp'),'Balancing_Scope');   ln(s,'D_bal_cmd/1','Balancing_Scope/1');
addb(s,L('mux'),'SOH_Mux','Inputs','2'); addb(s,L('scp'),'SOH_Scope');
ln(s,'D_SOH_Q/1','SOH_Mux/1'); ln(s,'D_SOH_R/1','SOH_Mux/2'); ln(s,'SOH_Mux/1','SOH_Scope/1');

% scope look: white background, black axes and labels, title, x/y axis labels (units), legend with real names
G0 = [mdl '/Scopes/'];
styleScope([G0 'Voltage_Scope'],  sprintf('Cell %d voltage: sensor reading, value used by BMS, true value',fault_cell), 'Cell voltage [V]', 2.6, 4.6, ...
    {'Sensor reading','Used by BMS','True voltage'}, [cc4(1,:); cc4(2,:); dk], {'-','-','--'});
styleScope([G0 'Residual_Scope'], 'Voltage residual (sensor - BMS model) of each cell', 'Residual [V]', -0.4, 0.4, ...
    cellNames, cc4, {'-','-','-','-'});
styleScope([G0 'Fault_Flag_Scope'],'Fault flag of each cell (1 = fault detected)', 'Fault flag [0/1]', -0.1, 1.1, ...
    cellNames, cc4, {'-','-','-','-'});
styleScope([G0 'SOC_Scope'],      'State of charge: true (dashed) and BMS estimate (solid)', 'SOC [-]', 0, 1.05, ...
    [pre('True SOC, '), pre('Estimated SOC, ')], [cc4; cc4], {'--','--','--','--','-','-','-','-'});
styleScope([G0 'Mode_And_Contactor_Scope'],'Supervisor mode (0 normal, 1 warning, 2 supply stopped, 3 recheck) and contactor', 'Mode / contactor [-]', -0.5, 3.5, ...
    {'Supervisor mode','Contactor (1 = closed)'}, [cc4(1,:); cc4(2,:)], {'-','-'});
styleScope([G0 'Temperature_Scope'],'Cell temperature', 'Temperature [degC]', Tamb-1, Tamb+14, ...
    cellNames, cc4, {'-','-','-','-'});
styleScope([G0 'Balancing_Scope'],'Cell balancing: bleed switch of each cell (1 = on)', 'Bleed switch [0/1]', -0.1, 1.1, ...
    cellNames, cc4, {'-','-','-','-'});
styleScope([G0 'SOH_Scope'],      'State of health: capacity (solid) and resistance (dashed)', 'SOH [-]', 0.8, 1.1, ...
    [pre('Capacity SOH, '), pre('Resistance SOH, ')], [cc4; cc4], {'-','-','-','-','--','--','--','--'});

% ---------------- 2.13 Top level wiring (every actuator command passes a Unit Delay)
addb(mdl,L('fws'),'I_Profile','VariableName','I_ts','SampleTime','Ts');
bU(mdl,'Command_Delay','0'); bU(mdl,'Contactor_Delay','1'); bU(mdl,'Balance_Delay','0'); bU(mdl,'Fan_Delay','0');
bP(mdl,'Contactor_Gate','2');
P='Battery_Pack'; S='Sensors_And_Fault_Injection'; E='State_Estimators'; H='SOH_And_Power_Estimators';
D='Fault_Detection_And_Isolation'; X='Selector'; B='Cell_Balancing'; T='Thermal_Management';
R='Protection'; U='Supervisor'; C='Current_Control'; G='Scopes';
cn(mdl,'I_Profile',1,C,'I_req');
cn(mdl,C,'I_cmd','Command_Delay',1); cn(mdl,'Command_Delay',1,'Contactor_Gate',1); cn(mdl,'Contactor_Delay',1,'Contactor_Gate',2);
cn(mdl,'Contactor_Gate',1,P,'I_pack'); cn(mdl,'Contactor_Gate',1,S,'I_pack'); cn(mdl,'Contactor_Gate',1,G,'I_pack');
cn(mdl,B,'bal_cmd','Balance_Delay',1); cn(mdl,'Balance_Delay',1,P,'bal_cmd'); cn(mdl,'Balance_Delay',1,E,'bal_cmd'); cn(mdl,'Balance_Delay',1,G,'bal_cmd');
cn(mdl,T,'fan_cmd','Fan_Delay',1); cn(mdl,'Fan_Delay',1,P,'fan_cmd'); cn(mdl,'Fan_Delay',1,G,'fan_cmd');
cn(mdl,P,'V_cell',S,'V_cell'); cn(mdl,P,'V_cell',G,'V_true'); cn(mdl,P,'SOC_true',G,'SOC_true');
cn(mdl,P,'T_cell',S,'T_cell'); cn(mdl,P,'T_cell',G,'T_cell');
addb(mdl,'simulink/Sinks/Terminator','Pack_Voltage_End'); cn(mdl,P,'V_pack','Pack_Voltage_End',1);
cn(mdl,S,'V_meas',E,'V_meas'); cn(mdl,S,'V_meas',D,'V_meas'); cn(mdl,S,'V_meas',X,'V_meas'); cn(mdl,S,'V_meas',G,'V_meas');
cn(mdl,S,'I_meas',E,'I_meas'); cn(mdl,S,'I_meas',R,'I_meas'); cn(mdl,S,'I_meas',G,'I_meas');
cn(mdl,S,'T_meas',T,'T_meas'); cn(mdl,S,'T_meas',R,'T_meas');
cn(mdl,E,'V_hat',D,'V_hat'); cn(mdl,E,'V_hat',X,'V_hat'); cn(mdl,E,'V_hat',G,'V_hat');
cn(mdl,E,'SOC_hat',B,'SOC_hat'); cn(mdl,E,'SOC_hat',H,'SOC_hat'); cn(mdl,E,'SOC_hat',G,'SOC_hat');
cn(mdl,E,'Voc_dyn',H,'Voc_dyn'); cn(mdl,E,'I_cell_est',H,'I_cell_est');
cn(mdl,E,'SOC_min',C,'SOC_min'); cn(mdl,E,'SOC_min',G,'SOC_min');
addb(mdl,'simulink/Sinks/Terminator','SOC_Mean_End'); cn(mdl,E,'SOC_mean','SOC_Mean_End',1);
cn(mdl,D,'residual',G,'residual'); cn(mdl,D,'fault_cell',X,'fault_cell'); cn(mdl,D,'fault_cell',H,'fault_cell'); cn(mdl,D,'fault_cell',G,'fault_cell');
cn(mdl,D,'freeze',E,'freeze'); cn(mdl,D,'freeze',H,'freeze');
cn(mdl,D,'v_fault',G,'v_fault'); cn(mdl,D,'i_fault',G,'i_fault'); cn(mdl,D,'i_fault',X,'i_fault');
cn(mdl,D,'fault_any',U,'fault_any'); cn(mdl,D,'fault_any',B,'fault_any'); cn(mdl,D,'resid_ok',U,'resid_ok'); cn(mdl,D,'cusum',G,'cusum');
cn(mdl,X,'V_bms',R,'V_bms'); cn(mdl,X,'V_bms',H,'V_bms'); cn(mdl,X,'V_bms',G,'V_bms');
cn(mdl,H,'R0_hat',E,'R0_hat'); cn(mdl,H,'R0_hat',G,'R0_hat'); cn(mdl,H,'SOH_R',G,'SOH_R'); cn(mdl,H,'SOH_Q',G,'SOH_Q');
cn(mdl,H,'I_dis_lim',C,'I_dis_lim'); cn(mdl,H,'I_dis_lim',G,'I_dis_lim'); cn(mdl,H,'I_chg_lim',C,'I_chg_lim');
addb(mdl,'simulink/Sinks/Terminator','Power_Limit_End'); cn(mdl,H,'P_dis_lim','Power_Limit_End',1);
cn(mdl,T,'derate',C,'derate');
cn(mdl,R,'prot_trip',U,'prot_trip'); cn(mdl,R,'prot_trip',G,'prot_trip');
cn(mdl,U,'mode',G,'mode'); cn(mdl,U,'contactor_en','Contactor_Delay',1); cn(mdl,U,'contactor_en',G,'contactor');
cn(mdl,U,'limp',C,'limp'); cn(mdl,U,'latch_reset',D,'reset'); cn(mdl,U,'latch_reset',R,'reset'); cn(mdl,U,'time_left',G,'time_left'); cn(mdl,U,'acked',G,'acked');

% ---------------- 2.14 Layout and save
subs = {P,S,E,H,D,X,B,T,R,U,C,G};
for k = 1:numel(subs)
    try, Simulink.BlockDiagram.arrangeSystem([mdl '/' subs{k}]); catch, end
end
try, Simulink.BlockDiagram.arrangeSystem(mdl); catch, end
save_system(mdl,slxfile);
fprintf('Model built and saved: %s\n',slxfile);
end

if bms_build_only, return; end

%% ------------------------------------------------------------------ 3. RUN TESTS
%            name                                   offs  slope drop stuck noise ioff  t_ack  t_repair t_recheck
tests = { 'No fault',                               0,    0,    0,   0,    0,    0,    1e9,   1e9,     1e9;
          'Offset 0.15 V, not acknowledged, sensor replaced', 0.15, 0, 0, 0, 0,  0,    1e9,   4000,    4100;
          'Drift 0.2 mV/s, acknowledged, sensor replaced',    0, 2e-4, 0, 0, 0,  0,    3300,  5000,    5100;
          'Dropout, acknowledged, not replaced',    0,    0,    1,   0,    0,    0,    3030,  1e9,     1e9;
          'Offset 0.15 V, recheck before replacement', 0.15, 0, 0,   0,    0,    0,    1e9,   4500,    3600;
          'Stuck-at, acknowledged',                 0,    0,    0,   1,    0,    0,    3100,  1e9,     1e9;
          'Noise 0.1 V, acknowledged',              0,    0,    0,   0,    0.1,  0,    3100,  1e9,     1e9;
          'Current sensor offset 2 A, not acknowledged', 0, 0,  0,   0,    0,    2,    1e9,   1e9,     1e9};
nT  = size(tests,1);
res = struct('name',{},'detected',{},'delay',{},'who',{},'t_stop',{},'t_resume',{}, ...
             'eVs',{},'eVb',{},'eSOC',{},'endmode',{},'trip',{});
modeName = {'NORMAL','WARNING','SUPPLY STOPPED','RECHECK'};
fc = fault_cell;
for k = 1:nT
    fault_offset = tests{k,2}; fault_slope = tests{k,3}; fault_drop = tests{k,4}; fault_stuck = tests{k,5};
    fault_noise  = tests{k,6}; fault_i_offset = tests{k,7};
    t_ack_op = tests{k,8}; t_repair = tests{k,9}; t_recheck_op = tests{k,10};
    out = sim(mdl);
    t   = out.tout(:);
    Vm  = out.log_V_meas;  Vb = out.log_V_bms;  Vt = out.log_V_true;  rr = out.log_residual;
    ff  = out.log_fault_cell;  St = out.log_SOC_true;  Sh = out.log_SOC_hat;
    md  = out.log_mode(:);  cc = out.log_contactor(:);  vf = out.log_v_fault(:);  jf = out.log_i_fault(:);
    anyf = any(ff > 0.5,2);
    i1  = find(anyf,1,'first');
    r1.name = tests{k,1};  r1.detected = ~isempty(i1);
    if isempty(i1)
        r1.delay = NaN; r1.who = '-';
    else
        r1.delay = t(i1) - t_fault;
        i2 = min(numel(t), i1+10);
        if jf(i2) > 0.5, r1.who = 'current sensor';
        else, r1.who = sprintf('V sensor cell %d',find(ff(i2,:) > 0.5,1,'first')); end
    end
    is = find(md == 2,1,'first');
    if isempty(is), r1.t_stop = NaN; else, r1.t_stop = t(is); end
    r1.t_resume = NaN;
    if ~isempty(i1)
        ir = find(md(i1:end) == 0,1,'first');
        if ~isempty(ir), r1.t_resume = t(i1+ir-1); end
    end
    w = t >= t_fault;
    r1.eVs  = sqrt(mean((Vm(w,fc)-Vt(w,fc)).^2));
    r1.eVb  = sqrt(mean((Vb(w,fc)-Vt(w,fc)).^2));
    r1.eSOC = 100*max(abs(Sh(w,fc)-St(w,fc)));
    r1.endmode = modeName{md(end)+1};
    r1.trip = any(out.log_prot_trip(:) > 0.5);
    res(k) = r1;
    if k == 1, out0 = out; end

    fg = figure('Name',tests{k,1},'Color','w','Position',[60 40 1000 860]);
    try, theme(fg,'light'); catch, end
    bmsTestFigure(fg,t,Vm,Vb,Vt,rr,md,anyf,out.log_I_pack(:),cc,fc,thr,['Test: ' tests{k,1}],t_fault,'north',0.5);
    try, exportgraphics(fg,fullfile(thisdir,sprintf('BMS_pack_test%d.png',k)),'Resolution',110,'BackgroundColor','white'); catch, end
end

% extra figure from the healthy run: SOC, balancing, temperature, SOH
t = out0.tout(:);
fg = figure('Name','Healthy run: BMS functions','Color','w','Position',[80 40 1000 860]);
try, theme(fg,'light'); catch, end
d0 = struct('SOC_true',out0.log_SOC_true,'SOC_hat',out0.log_SOC_hat,'bal_cmd',out0.log_bal_cmd,'T_cell',out0.log_T_cell, ...
            'fan_cmd',out0.log_fan_cmd(:,1),'SOH_Q',out0.log_SOH_Q,'SOH_R',out0.log_SOH_R);
bmsHealthyFigure(fg,t,d0,Tamb,'Healthy run: ');
try, exportgraphics(fg,fullfile(thisdir,'BMS_pack_healthy.png'),'Resolution',110,'BackgroundColor','white'); catch, end

% restore the fault-free settings
fault_offset = 0; fault_slope = 0; fault_drop = 0; fault_stuck = 0; fault_noise = 0; fault_i_offset = 0;
t_ack_op = 1e9; t_repair = 1e9; t_recheck_op = 1e9;

%% ------------------------------------------------------------------ 4. RESULTS
L1 = {};
L1{end+1} = sprintf('BMS pack - sensor fault tests (fault on cell %d voltage sensor at t = %g s unless stated)',fc,t_fault);
L1{end+1} = sprintf('%-50s %-9s %-9s %-17s %-10s %-10s %-11s %-11s %-9s %-15s %-5s','Test','Detected','Delay[s]', ...
    'Isolated as','Stop at[s]','Normal[s]','Vsens[mV]','Vbms[mV]','SOCerr[%]','Final mode','Trip');
L1{end+1} = repmat('-',1,165);
for k = 1:nT
    q = res(k);
    yn = {'no','YES'};
    L1{end+1} = sprintf('%-50s %-9s %-9s %-17s %-10s %-10s %-11.1f %-11.1f %-9.2f %-15s %-5s',q.name,yn{q.detected+1}, ...
        num2str(q.delay),q.who,num2str(q.t_stop),num2str(q.t_resume),1e3*q.eVs,1e3*q.eVb,q.eSOC,q.endmode,yn{q.trip+1}); %#ok<SAGROW>
end
L1{end+1} = '';
L1{end+1} = 'Healthy run - other BMS functions';
e0 = out0;
L1{end+1} = sprintf('True capacity SOH      : %s', mat2str(soh_cap_true,3));
L1{end+1} = sprintf('Estimated capacity SOH : %s', mat2str(e0.log_SOH_Q(end,:),3));
L1{end+1} = sprintf('True R0 [mOhm]         : %s', mat2str(1e3*R0c,3));
L1{end+1} = sprintf('Estimated R0 [mOhm]    : %s', mat2str(1e3*e0.log_R0_hat(end,:),3));
L1{end+1} = sprintf('Resistance SOH         : %s', mat2str(e0.log_SOH_R(end,:),3));
L1{end+1} = sprintf('SOC spread (max-min) true: start %.3f, end %.3f', max(e0.log_SOC_true(1,:))-min(e0.log_SOC_true(1,:)), max(e0.log_SOC_true(end,:))-min(e0.log_SOC_true(end,:)));
L1{end+1} = sprintf('Bleed switch on-time per cell [%%]: %s', mat2str(100*mean(e0.log_bal_cmd,1),3));
L1{end+1} = sprintf('Max SOC estimation error after warm-up [%%]: %s', mat2str(100*max(abs(e0.log_SOC_hat(e0.tout>=warm,:)-e0.log_SOC_true(e0.tout>=warm,:)),[],1),3));
L1{end+1} = sprintf('Max |residual| after warm-up [mV]: %s', mat2str(1e3*max(abs(e0.log_residual(e0.tout>=warm,:)),[],1),3));
L1{end+1} = sprintf('Max CUSUM value: %s', mat2str(max(e0.log_cusum,[],1),3));
L1{end+1} = sprintf('Cell temperature max [C]: %s ; fan on-time %.1f %%', mat2str(max(e0.log_T_cell,[],1),4), 100*mean(e0.log_fan_cmd(:)));
L1{end+1} = sprintf('Final true SOC: %s', mat2str(e0.log_SOC_true(end,:),3));
fprintf('\n'); fprintf('%s\n',L1{:});
fid = fopen(fullfile(thisdir,'BMS_pack_results.txt'),'w'); fprintf(fid,'%s\r\n',L1{:}); fclose(fid);

%% ------------------------------------------------------------------ 5. SHOW MODEL
open_system(mdl);
open_system([mdl '/Fault_Detection_And_Isolation'],'tab');
open_system([mdl '/Supervisor'],'tab');

%% ------------------------------------------------------------------ LOCAL FUNCTIONS
function p = L(key)
    switch key
        case 'gain', p = 'simulink/Math Operations/Gain';
        case 'sum',  p = 'simulink/Math Operations/Sum';
        case 'prod', p = 'simulink/Math Operations/Product';
        case 'abs',  p = 'simulink/Math Operations/Abs';
        case 'mm',   p = 'simulink/Math Operations/MinMax';
        case 'dti',  p = 'simulink/Discrete/Discrete-Time Integrator';
        case 'ud',   p = 'simulink/Discrete/Unit Delay';
        case 'lut',  p = 'simulink/Lookup Tables/1-D Lookup Table';
        case 'cmp',  p = 'simulink/Logic and Bit Operations/Compare To Constant';
        case 'lgc',  p = 'simulink/Logic and Bit Operations/Logical Operator';
        case 'sw',   p = 'simulink/Signal Routing/Switch';
        case 'mux',  p = 'simulink/Signal Routing/Mux';
        case 'sat',  p = 'simulink/Discontinuities/Saturation';
        case 'dtc',  p = 'simulink/Signal Attributes/Data Type Conversion';
        case 'scp',  p = 'simulink/Sinks/Scope';
        case 'tws',  p = 'simulink/Sinks/To Workspace';
        case 'con',  p = 'simulink/Sources/Constant';
        case 'step', p = 'simulink/Sources/Step';
        case 'ramp', p = 'simulink/Sources/Ramp';
        case 'rnd',  p = 'simulink/Sources/Random Number';
        case 'fws',  p = 'simulink/Sources/From Workspace';
        case 'clk',  p = 'simulink/Sources/Digital Clock';
    end
end
function addb(sys,lib,name,varargin)
    add_block(lib,[sys '/' name],varargin{:});
end
function [co,cn] = bmsPlotColours()
% one colour and one name per cell, the same in the Simulink scopes and in all result graphs
    co = [0 0.447 0.741; 0.850 0.325 0.098; 0.200 0.627 0.173; 0.494 0.184 0.556];
    cn = {'Cell 1','Cell 2','Cell 3','Cell 4'};
end
function bmsTestFigure(fg,t,Vm,Vb,Vt,rr,md,anyf,Ipk,cc,fc,thr,ttl,tFault,loc1,head1)
% the four graphs of a fault test: voltage, residual, supervisor mode, current + contactor (titles, units, legends)
    [co,cn] = bmsPlotColours();  ink = [0.15 0.15 0.15];
    Nc = size(rr,2);
    tl = tiledlayout(fg,4,1,'TileSpacing','compact','Padding','compact');
    ax = nexttile(tl);
    g1 = plot(t,Vm(:,fc),'Color',co(1,:),'LineWidth',1.2); hold on; g2 = plot(t,Vb(:,fc),'Color',co(2,:),'LineWidth',1.2);
    g3 = plot(t,Vt(:,fc),'--','Color',ink,'LineWidth',1.2); grid on;
    lo = min([Vt(:,fc);Vm(:,fc)])-0.2; hi = max([Vt(:,fc);Vm(:,fc)])+0.1; ylim([lo, hi+head1*(hi-lo)]);
    nm1 = {'Sensor reading','Value used by the BMS','True voltage'};  gh = [g1 g2 g3];
    if ~isempty(tFault)
        gh(end+1) = xline(tFault,':','Color',[0.3 0.3 0.3],'LineWidth',1.3);  nm1{end+1} = sprintf('Fault injected (t = %g s)',tFault);
    end
    legend(gh,nm1,'Location',loc1,'Orientation','horizontal');
    title(ttl); ylabel(sprintf('Cell %d voltage [V]',fc)); xlabel('Time [s]'); axStyle(ax);
    ax = nexttile(tl);
    hr = plot(t,rr,'LineWidth',1); colororder(ax,co(1:Nc,:)); hold on; grid on;
    ht = plot([t(1) t(end)],[thr thr],'r--','LineWidth',1); plot([t(1) t(end)],[-thr -thr],'r--','LineWidth',1,'HandleVisibility','off');
    ylim([-4*thr 10*thr]);
    legend([hr; ht],[cn(1:Nc), {sprintf('Detection threshold (+/-%g mV)',1e3*thr)}],'Location','north','Orientation','horizontal','NumColumns',Nc+1);
    title('Voltage residual (sensor - BMS model) of every cell'); ylabel('Residual [V]'); xlabel('Time [s]'); axStyle(ax);
    ax = nexttile(tl);
    stairs(t,md,'Color',co(1,:),'LineWidth',1.5); hold on; stairs(t,double(anyf)-1.5,'Color',co(2,:),'LineWidth',1.2); grid on; ylim([-1.8 4.6]);
    legend('Supervisor mode','Fault flag (any cell)','Location','north','Orientation','horizontal');
    title('Supervisor mode and fault flag'); ylabel('Mode'); xlabel('Time [s]');
    yticks([-1.5 -0.5 0 1 2 3]); yticklabels({'no fault','fault flag','NORMAL','WARNING','STOPPED','RECHECK'}); axStyle(ax);
    ax = nexttile(tl);
    plot(t,Ipk,'Color',co(1,:),'LineWidth',1.2); hold on; stairs(t,cc,'Color',co(2,:),'LineWidth',1.5); grid on;
    yl = ylim; ylim([yl(1) yl(2)+0.35*(yl(2)-yl(1))]);
    legend('Pack current [A]','Contactor (1 = closed)','Location','north','Orientation','horizontal');
    title('Pack current and contactor'); ylabel('Current [A] / contactor [0/1]'); xlabel('Time [s]'); axStyle(ax);
end
function bmsHealthyFigure(fg,t,d,Tamb,pfx)
% SOC, balancing, temperature and SOH graphs (titles, units, legends); d holds the logged signals
    [co,cn] = bmsPlotColours();
    Nc = size(d.SOC_true,2);  pre = @(p) cellfun(@(c) [p c],cn(1:Nc),'UniformOutput',false);
    tl = tiledlayout(fg,4,1,'TileSpacing','compact','Padding','compact');
    ax = nexttile(tl);
    h1 = plot(t,d.SOC_true,'--','LineWidth',1.5); hold on; h2 = plot(t,d.SOC_hat,'-','LineWidth',1); grid on;
    for q = 1:Nc, h1(q).Color = co(q,:); h2(q).Color = co(q,:); end
    yl = ylim; ylim([yl(1)-0.03*(yl(2)-yl(1)) yl(2)+0.4*(yl(2)-yl(1))]);
    legend([h1; h2],[pre('True SOC, '), pre('Estimated SOC, ')],'Location','north','Orientation','horizontal','NumColumns',Nc,'FontSize',8);
    title([pfx 'state of charge: true (dashed) and BMS estimate (solid)']); ylabel('SOC [-]'); xlabel('Time [s]'); axStyle(ax);
    ax = nexttile(tl);
    hb = plot(t,d.bal_cmd + (0:Nc-1)*1.2,'LineWidth',1.2); grid on;
    for q = 1:Nc, hb(q).Color = co(q,:); end
    yticks((0:Nc-1)*1.2+0.5); yticklabels(cn(1:Nc)); ylim([-0.2 Nc*1.2+1.0]);
    legend(hb,cn(1:Nc),'Location','north','Orientation','horizontal','NumColumns',Nc);
    title([pfx 'cell balancing: bleed switch of each cell (high = bleeding on)']); ylabel('Bleed switch (one row per cell)'); xlabel('Time [s]'); axStyle(ax);
    ax = nexttile(tl);
    ht = plot(t,d.T_cell,'LineWidth',1.2); hold on; grid on;
    for q = 1:Nc, ht(q).Color = co(q,:); end
    hf = stairs(t,Tamb+d.fan_cmd(:,1),'k','LineWidth',1);
    yl = ylim; ylim([yl(1)-0.03*(yl(2)-yl(1)) yl(2)+0.45*(yl(2)-yl(1))]);
    legend([ht; hf],[cn(1:Nc), {'Fan command (drawn at ambient + 0/1)'}],'Location','north','Orientation','horizontal','NumColumns',3,'FontSize',8);
    title([pfx 'cell temperature and fan']); ylabel('Temperature [degC]'); xlabel('Time [s]'); axStyle(ax);
    ax = nexttile(tl);
    hq = plot(t,d.SOH_Q,'-','LineWidth',1.5); hold on; hrr = plot(t,d.SOH_R,'--','LineWidth',1.5); grid on;
    for q = 1:Nc, hq(q).Color = co(q,:); hrr(q).Color = co(q,:); end
    yl = ylim; ylim([yl(1)-0.05*(yl(2)-yl(1)) yl(2)+0.4*(yl(2)-yl(1))]);
    legend([hq; hrr],[pre('Capacity SOH, '), pre('Resistance SOH, ')],'Location','north','Orientation','horizontal','NumColumns',Nc,'FontSize',8);
    title([pfx 'state of health: capacity (solid) and resistance (dashed)']); ylabel('SOH [-]'); xlabel('Time [s]'); axStyle(ax);
end
function axStyle(ax)
% common look of every result graph: black axes on white, light grid, readable fonts
    ax.Color = 'w'; ax.Box = 'on'; ax.FontSize = 10;
    ax.XColor = [0.15 0.15 0.15]; ax.YColor = [0.15 0.15 0.15];
    ax.GridColor = [0.15 0.15 0.15]; ax.GridAlpha = 0.18;
    ax.Title.FontSize = 11; ax.Title.Color = [0.1 0.1 0.1];
    ax.XLabel.Color = [0.1 0.1 0.1]; ax.YLabel.Color = [0.1 0.1 0.1];
end
function styleScope(blk,ttl,ylab,ymin,ymax,names,cols,lsty)
% White scope background with black axes/labels, title, x and y axis labels and a legend with the given names.
% (Scope colours are stored in the hidden block parameter GraphicalSettings; the other settings are normal parameters.)
    n = numel(names);
    set_param(blk,'Title',ttl,'YLabel',ylab,'ShowLegend','on','ShowGrid','on','ShowTimeAxisLabel','on', ...
        'TimeAxisLabels','All','TimeUnits','Seconds','AxesScaling','Manual');
    set_param(blk,'ActiveDisplayYMinimum','-1e6');                 % the minimum must stay below the maximum while both change
    set_param(blk,'ActiveDisplayYMaximum',num2str(ymax));
    set_param(blk,'ActiveDisplayYMinimum',num2str(ymin));
    st = struct('BackgroundColor',[1 1 1],'AxesColor',[1 1 1],'LabelsColor',[0 0 0],'PreserveColors',false);
    st.LineWidth   = 1.5*ones(1,n);
    st.LineColor   = num2cell(cols,2)';
    st.LineStyle   = lsty;
    st.ChannelNames = names;
    set_param(blk,'GraphicalSettings',jsonencode(struct('Style',st)));
end
function ln(sys,src,dst)
    add_line(sys,src,dst,'autorouting','on');
end
function bG(s,n,g),      addb(s,L('gain'),n,'Gain',g); end
function bC(s,n,v),      addb(s,L('con'),n,'Value',v); end
function bU(s,n,ic),     addb(s,L('ud'),n,'InitialCondition',ic,'SampleTime','Ts'); end
function bW(s,n),        addb(s,L('sw'),n,'Criteria','u2 ~= 0'); end
function bS(s,n,signs),  addb(s,L('sum'),n,'Inputs',signs); end
function bP(s,n,inp),    addb(s,L('prod'),n,'Inputs',inp); end
function bM(s,n,f,k),    addb(s,L('mm'),n,'Function',f,'Inputs',k); end
function bD(s,n),        addb(s,L('dtc'),n,'OutDataTypeStr','double'); end
function bL(s,n,op,k)
    if strcmp(op,'NOT'), addb(s,L('lgc'),n,'Operator','NOT');
    else, addb(s,L('lgc'),n,'Operator',op,'Inputs',k); end
end
function bCmp(s,n,relop,c), addb(s,L('cmp'),n,'relop',relop,'const',c,'OutDataTypeStr','boolean'); end
function bSat(s,n,up,lo),   addb(s,L('sat'),n,'UpperLimit',up,'LowerLimit',lo); end
function bInt(s,n,ic),      addb(s,L('dti'),n,'gainval','1','InitialCondition',ic,'SampleTime','Ts'); end
function bLut(s,n),         addb(s,L('lut'),n,'Table','ocv_v','BreakpointsForDimension1','ocv_soc'); end
function bStep(s,n,t),      addb(s,L('step'),n,'Time',t,'Before','0','After','1','SampleTime','Ts'); end
function sub = newsub(mdl,name,ins,outs)
    sub = [mdl '/' name];
    add_block('built-in/Subsystem',sub);
    for k = 1:numel(ins),  add_block('simulink/Sources/In1',[sub '/' ins{k}]);  end
    for k = 1:numel(outs), add_block('simulink/Sinks/Out1', [sub '/' outs{k}]); end
end
function cn(mdl,a,ao,b,bi)
    % connect output "ao" of block a to input "bi" of block b; ports of subsystems are given by name
    if ischar(ao), ao = str2double(get_param([mdl '/' a '/' ao],'Port')); end
    if ischar(bi), bi = str2double(get_param([mdl '/' b '/' bi],'Port')); end
    add_line(mdl,sprintf('%s/%d',a,ao),sprintf('%s/%d',b,bi),'autorouting','on');
end

function bms_show_live_report(thisdir)
    % Report of the last live-dashboard session (saved by bms_pack_live in BMS_pack_live_session.mat)
    f = fullfile(thisdir,'BMS_pack_live_session.mat');
    if ~exist(f,'file')
        fprintf('No saved live session found (%s).\nRun bms_pack_live first and stop it (or let it finish).\n',f); return;
    end
    S = load(f);  t = S.t(:);  sg = S.sig;  cfg = S.cfg;
    thr = cfg.thr;  fc = cfg.fault_cell;  Nc = cfg.Ncell;  n = numel(t);  dt = max(mean(diff(t)),1e-9);
    mname = {'NORMAL','WARNING','SUPPLY STOPPED','RECHECK'};
    vinj = sg.v_inject(:,1);  mode = sg.mode(:,1);  ff = sg.fault_cell;  jf = sg.i_fault(:,1);
    acked = sg.acked(:,1);  cont = sg.contactor(:,1);
    L = {};
    L{end+1} = sprintf('BMS pack - live session report   (%s)',S.stamp);
    L{end+1} = sprintf('Session length %g s, sample time %g s, fault injected on the cell %d voltage sensor, threshold %g mV',t(end),dt,fc,1e3*thr);
    L{end+1} = '';
    % ---- fault episodes (stretches of time with a non-zero injected voltage)
    % (|v| above 5 mV counts as injected; a short moving maximum bridges the zero crossings of the noise)
    big = abs(vinj) > 0.005;
    inj = movmax(double(big),11) > 0;
    d  = diff([0; inj(:); 0]);  st = find(d == 1);  en = find(d == -1) - 1;
    for e = 1:numel(st)                                   % trim the bridging at both ends
        a = find(big(st(e):en(e)),1,'first');  b = find(big(st(e):en(e)),1,'last');
        en(e) = st(e) + b - 1;  st(e) = st(e) + a - 1;
    end
    inj = false(n,1);  for e = 1:numel(st), inj(st(e):en(e)) = true; end
    L{end+1} = sprintf('Fault episodes injected from the dashboard: %d',numel(st));
    L{end+1} = sprintf('%-3s %-30s %-9s %-10s %-26s %-9s %-10s %-10s %-10s %-10s','#','Injected (typical)','Start[s]','Detect[s]','Isolated as','Ack[s]','Stop[s]','Cleared[s]','Recheck[s]','Normal[s]');
    L{end+1} = repmat('-',1,140);
    tf = @(i) iff2(isempty(i),'-',sprintf('%g',t(i)));
    rows = struct([]);  descs = {};
    for e = 1:numel(st)
        seg = vinj(st(e):en(e));  offv = median(seg);  noiv = std(seg - offv);
        what = '';
        if abs(offv) > max(0.005, 4*noiv/sqrt(numel(seg))), what = sprintf('offset %.3f V',offv); end   % ignore the small mean of pure noise
        if noiv > 0.002,      what = strtrim(sprintf('%s noise %.3f V',what,noiv)); end
        if isempty(what), what = 'small'; end
        if e < numel(st), wEnd = st(e+1) - 1; else, wEnd = n; end
        w  = (st(e):wEnd)';
        iD = w(find(mode(w) >= 1 | any(ff(w,:) > 0.5,2),1));
        who = '-'; iA = []; iS = []; iR = []; iN = [];
        if ~isempty(iD)
            ii = min(iD+3,n);
            if jf(ii) > 0.5, who = 'current sensor';
            elseif any(ff(ii,:) > 0.5), who = sprintf('voltage sensor cell %d',find(ff(ii,:) > 0.5,1)); end
            iA = w(find(w >= iD & acked(w) > 0.5,1));
            iR = w(find(w >= iD & mode(w) == 3,1));
            if ~isempty(iR), iN = w(find(w > iR & mode(w) == 0,1)); end
        end
        iS = w(find(mode(w) == 2,1));
        if en(e) == n && inj(n), clr = 'still on'; else, clr = sprintf('%g',t(min(en(e)+1,n))); end
        L{end+1} = sprintf('%-3d %-30s %-9g %-10s %-26s %-9s %-10s %-10s %-10s %-10s',e,what,t(st(e)),tf(iD),who,tf(iA),tf(iS),clr,tf(iR),tf(iN)); %#ok<AGROW>
        if ~isempty(iD), L{end+1} = sprintf('    detection delay %.0f s',t(iD)-t(st(e))); end
        % the same quantities as the table of the main code (window = from this fault to the next one)
        q = struct('delay',NaN,'t_resume',NaN,'t_stop',NaN);
        if ~isempty(iD)
            q.delay = t(iD) - t(st(e));
            ir0 = w(find(w > iD & mode(w) == 0,1));
            if ~isempty(ir0), q.t_resume = t(ir0); end
        end
        if ~isempty(iS), q.t_stop = t(iS); end
        q.name = sprintf('Live %d: %s, %s%s%s',e,what,iff2(isempty(iA),'no ack','ack'), ...
                 iff2(strcmp(clr,'still on'),'',', replaced'),iff2(isempty(iR),'',', recheck'));
        q.name = q.name(1:min(end,50));
        q.det  = ~isempty(iD);
        q.who  = strrep(who,'voltage sensor','V sensor');
        q.eVs  = sqrt(mean((sg.V_meas(w,fc) - sg.V_true(w,fc)).^2));
        q.eVb  = sqrt(mean((sg.V_bms(w,fc)  - sg.V_true(w,fc)).^2));
        q.eSOC = 100*max(abs(sg.SOC_hat(w,fc) - sg.SOC_true(w,fc)));
        q.endmode = mname{round(mode(wEnd))+1};
        q.trip = any(sg.prot_trip(w,1) > 0.5);
        if e == 1, rows = q; else, rows(e) = q; end %#ok<AGROW>
        descs{end+1} = what; %#ok<AGROW>
    end
    if isempty(st), L{end+1} = '(no fault was injected during this session)'; end
    L{end+1} = '';
    % ---- warnings that did not follow an injected fault
    iW = find(mode(2:end) >= 1 & mode(1:end-1) == 0) + 1;
    nFalse = 0;
    for k = 1:numel(iW)
        if ~any(inj(max(1,iW(k)-60):iW(k))), nFalse = nFalse + 1; end
    end
    L{end+1} = sprintf('Warnings raised: %d, of which without an injected fault: %d',numel(iW),nFalse);
    L{end+1} = sprintf('Time in each mode [s]: NORMAL %g, WARNING %g, SUPPLY STOPPED %g, RECHECK %g',dt*sum(mode==0),dt*sum(mode==1),dt*sum(mode==2),dt*sum(mode==3));
    iT = find(diff([0; sg.prot_trip(:,1) > 0.5]) == 1);
    L{end+1} = sprintf('Protection trips: %d%s',numel(iT),iff2(isempty(iT),'',sprintf('  (at t = %s s; each one holds the supply off until it is reset)',strjoin(arrayfun(@(i) sprintf('%g',t(i)),iT(:)','UniformOutput',false),', '))));
    L{end+1} = sprintf('Contactor opened %d time(s); final mode %s%s',sum(diff(cont > 0.5) < 0),mname{round(mode(end))+1},iff2(mode(end) == 0,'',' (the operator still has to act: acknowledge / replace sensor and recheck)'));
    wm = t >= cfg.warm;
    if any(wm)
        eS = 100*max(abs(sg.SOC_hat(wm,:) - sg.SOC_true(wm,:)),[],1);
        L{end+1} = sprintf('Max SOC estimation error after warm-up [%%]: %s',mat2str(eS,3));
    end
    L{end+1} = sprintf('Max cell temperature [C]: %s   fan on %.1f %% of the time',mat2str(max(sg.T_cell,[],1),3),100*mean(sg.fan_cmd(:,1) > 0.5));
    L{end+1} = sprintf('Final capacity SOH [%%]: %s   final R0 [mOhm]: %s',mat2str(100*sg.SOH_Q(end,:),3),mat2str(1e3*sg.R0_hat(end,:),3));
    L{end+1} = '';
    L{end+1} = 'Results in the format of the main-code table (BMS_pack_results.txt), for the faults you injected:';
    L{end+1} = sprintf('%-50s %-9s %-9s %-17s %-10s %-10s %-11s %-11s %-9s %-15s %-5s','Test','Detected','Delay[s]','Isolated as','Stop at[s]','Normal[s]','Vsens[mV]','Vbms[mV]','SOCerr[%]','Final mode','Trip');
    L{end+1} = repmat('-',1,165);
    yn = {'no','YES'};
    for e = 1:numel(rows)
        q = rows(e);
        L{end+1} = sprintf('%-50s %-9s %-9s %-17s %-10s %-10s %-11.1f %-11.1f %-9.2f %-15s %-5s',q.name,yn{q.det+1},num2str(q.delay),q.who, ...
            num2str(q.t_stop),num2str(q.t_resume),1e3*q.eVs,1e3*q.eVb,q.eSOC,q.endmode,yn{q.trip+1}); %#ok<AGROW>
    end
    if isempty(rows), L{end+1} = '(no fault was injected during this session)'; end
    L{end+1} = '';
    L{end+1} = 'Other BMS functions during this session (same items as the healthy-run block of the main code):';
    if isfield(cfg,'soh_cap_true'), shT = cfg.soh_cap_true; else, shT = [1.00 0.98 0.92 0.97]; end
    if isfield(cfg,'R0c'),          r0T = cfg.R0c;          else, r0T = 0.05*[1.00 1.03 1.10 0.98]; end
    L{end+1} = sprintf('True capacity SOH      : %s',mat2str(shT,3));
    L{end+1} = sprintf('Estimated capacity SOH : %s',mat2str(sg.SOH_Q(end,:),3));
    L{end+1} = sprintf('True R0 [mOhm]         : %s',mat2str(1e3*r0T,3));
    L{end+1} = sprintf('Estimated R0 [mOhm]    : %s',mat2str(1e3*sg.R0_hat(end,:),3));
    L{end+1} = sprintf('Resistance SOH         : %s',mat2str(sg.SOH_R(end,:),3));
    L{end+1} = sprintf('SOC spread (max-min) true: start %.3f, end %.3f',max(sg.SOC_true(1,:))-min(sg.SOC_true(1,:)),max(sg.SOC_true(end,:))-min(sg.SOC_true(end,:)));
    L{end+1} = sprintf('Bleed switch on-time per cell [%%]: %s',mat2str(100*mean(sg.bal_cmd,1),3));
    if any(wm)
        L{end+1} = sprintf('Max |residual| after warm-up [mV]: %s   (the cell with the injected fault includes it)',mat2str(1e3*max(abs(sg.residual(wm,:)),[],1),3));
        L{end+1} = sprintf('Max CUSUM value: %s',mat2str(max(sg.cusum(wm,:),[],1),3));
    end
    L{end+1} = sprintf('Final true SOC: %s',mat2str(sg.SOC_true(end,:),3));
    L{end+1} = '';
    L{end+1} = 'Actions made on the dashboard (simulated time):';
    for k = 1:size(S.actions,1), L{end+1} = sprintf('  t = %7.0f s : %s',S.actions{k,1},S.actions{k,2}); end %#ok<AGROW>
    if isempty(S.actions), L{end+1} = '  (none)'; end
    fprintf('\n%s\n',strjoin(L,newline));
    fid = fopen(fullfile(thisdir,'BMS_pack_live_report.txt'),'w'); fprintf(fid,'%s\r\n',L{:}); fclose(fid);
    % ---- graphs
    %  Figure 1 : overview of the session (injected voltage, voltages, residuals, state, SOC error)
    fg = figure('Name','BMS live session report','Color','w','Position',[40 40 1100 950]);
    try, theme(fg,'light'); catch, end                    % the same look in a dark or a light MATLAB theme
    [co,cn] = bmsPlotColours();
    tl1 = tiledlayout(fg,5,1,'TileSpacing','compact','Padding','compact');
    ax = nexttile(tl1);
    plot(t,vinj,'Color',co(1,:),'LineWidth',1); grid on;
    yl = ylim; r = max(yl(2)-yl(1),0.05); ylim([yl(1)-0.05*r yl(2)+0.35*r]);
    legend(sprintf('Voltage injected on the cell %d sensor',fc),'Location','north');
    title('Sensor fault set on the dashboard (offset + noise)'); ylabel('Injected voltage [V]'); xlabel('Time [s]'); axStyle(ax);
    ax = nexttile(tl1);
    plot(t,sg.V_meas(:,fc),'Color',co(1,:),'LineWidth',1.1); hold on; plot(t,sg.V_bms(:,fc),'Color',co(2,:),'LineWidth',1.1);
    plot(t,sg.V_true(:,fc),'--','Color',[0.15 0.15 0.15],'LineWidth',1.1); grid on;
    lo = min([sg.V_true(:,fc);sg.V_meas(:,fc)])-0.2; hi = max([sg.V_true(:,fc);sg.V_meas(:,fc)])+0.1; ylim([lo, hi+0.5*(hi-lo)]);
    legend('Sensor reading','Value used by the BMS','True voltage','Location','north','Orientation','horizontal');
    title(sprintf('Cell %d voltage',fc)); ylabel('Cell voltage [V]'); xlabel('Time [s]'); axStyle(ax);
    ax = nexttile(tl1);
    hr = plot(t,sg.residual,'LineWidth',0.8); colororder(ax,co(1:Nc,:)); hold on; grid on;
    ht = plot(t([1 end]),[thr thr],'r--','LineWidth',1); plot(t([1 end]),[-thr -thr],'r--','LineWidth',1,'HandleVisibility','off');
    ylim([-4*thr 10*thr]);
    legend([hr; ht],[cn(1:Nc), {sprintf('Detection threshold (+/-%g mV)',1e3*thr)}],'Location','north','Orientation','horizontal','NumColumns',Nc+1);
    title('Voltage residual (sensor - BMS model) of every cell'); ylabel('Residual [V]'); xlabel('Time [s]'); axStyle(ax);
    ax = nexttile(tl1);
    stairs(t,mode,'Color',co(1,:),'LineWidth',1.4); hold on; stairs(t,-1.6+0.8*(cont > 0.5),'--','Color',[0.15 0.15 0.15],'LineWidth',1.2);
    ylim([-2 4.8]); yticks([-1.6 -0.8 0 1 2 3]); yticklabels({'contactor open','contactor closed','NORMAL','WARNING','SUPPLY STOPPED','RECHECK'}); grid on;
    legend('Supervisor mode','Contactor state','Location','north','Orientation','horizontal');
    title('BMS state and contactor'); ylabel('State'); xlabel('Time [s]'); axStyle(ax);
    ax = nexttile(tl1);
    he = plot(t,100*(sg.SOC_hat - sg.SOC_true),'LineWidth',0.9); colororder(ax,co(1:Nc,:)); grid on;
    yl = ylim; ylim([yl(1) yl(2)+0.4*max(yl(2)-yl(1),0.05)]);
    legend(he,cn(1:Nc),'Location','north','Orientation','horizontal','NumColumns',Nc);
    title('SOC estimation error (estimated - true)'); ylabel('SOC error [%]'); xlabel('Time [s]'); axStyle(ax);
    title(tl1,'BMS pack - live session overview','FontWeight','bold');
    try, exportgraphics(fg,fullfile(thisdir,'BMS_pack_live_report.png'),'Resolution',110,'BackgroundColor','white'); catch, end

    %  Figure 2 : the same four graphs as the test figures of the main code, for what you did on the dashboard
    Vm = sg.V_meas;  Vb = sg.V_bms;  Vt = sg.V_true;  anyf = any(ff > 0.5,2);
    [tm,tl] = liveMarks(S.actions);
    if isempty(descs), ttl = 'no fault injected'; else, ttl = strjoin(descs,';  '); end
    f2 = figure('Name','Live session: fault test (same graphs as the main-code tests)','Color','w','Position',[60 40 1000 860]);
    try, theme(f2,'light'); catch, end
    bmsTestFigure(f2,t,Vm,Vb,Vt,sg.residual,mode,anyf,sg.I_pack(:,1),cont,fc,thr,['Live session (dashboard): ' ttl],[],'southwest',0.6);
    axs = flipud(findall(f2,'Type','axes'));  a1 = axs(1);
    for ax = axs'                                              % dotted lines at the moments you used the dashboard
        for q = 1:numel(tm)
            try, xline(ax,tm(q),':','Color',[0.35 0.35 0.35],'HandleVisibility','off'); catch, end
        end
    end
    for q = 1:numel(tm)
        try, text(a1,tm(q),a1.YLim(2),['  ' tl{q}],'Rotation',90,'VerticalAlignment','top','HorizontalAlignment','right','FontSize',8,'Color',[0.25 0.25 0.25]); catch, end
    end
    try, exportgraphics(f2,fullfile(thisdir,'BMS_pack_live_test.png'),'Resolution',110,'BackgroundColor','white'); catch, end

    %  Figure 3 : the same graphs as the healthy-run figure of the main code (SOC, balancing, temperature, SOH)
    f3 = figure('Name','Live session: BMS functions (same graphs as the main-code healthy run)','Color','w','Position',[80 40 1000 860]);
    try, theme(f3,'light'); catch, end
    Tamb0 = 25; if isfield(cfg,'Tamb'), Tamb0 = cfg.Tamb; end
    bmsHealthyFigure(f3,t,sg,Tamb0,'Live session: ');
    try, exportgraphics(f3,fullfile(thisdir,'BMS_pack_live_healthy.png'),'Resolution',110,'BackgroundColor','white'); catch, end
    fprintf('Report saved: BMS_pack_live_report.txt and the graphs BMS_pack_live_report.png, BMS_pack_live_test.png, BMS_pack_live_healthy.png\n');
end
function liveLook(fg)
    % explicit colours so the saved picture is readable in a dark or a light MATLAB theme
    ink = [0.15 0.15 0.15];
    set(findall(fg,'Type','axes'),'Color','w','XColor',ink,'YColor',ink,'GridColor',ink,'GridAlpha',0.15,'MinorGridColor',ink);
    for ax = findall(fg,'Type','axes')', try, ax.Title.Color = ink; catch, end, end
    set(findall(fg,'Type','legend'),'Color','w','TextColor',ink,'EdgeColor',[0.7 0.7 0.7]);
    try, set(findall(fg,'Type','subplottext'),'Color',ink); catch, end
end
function [tm,tl] = liveMarks(actions)
    % the moments worth marking on the graphs: a slider leaving or returning to zero, a big change, the buttons
    tm = []; tl = {}; pv = struct('Offset',0,'Noise',0);
    for k = 1:size(actions,1)
        txt = actions{k,2};  tk = actions{k,1};
        if contains(txt,'Acknowledge'), tm(end+1) = tk; tl{end+1} = 'acknowledge'; %#ok<AGROW>
        elseif contains(txt,'recheck pressed'), tm(end+1) = tk; tl{end+1} = 'recheck'; %#ok<AGROW>
        elseif contains(txt,'Reset protection trip'), tm(end+1) = tk; tl{end+1} = 'reset trip'; %#ok<AGROW>
        elseif startsWith(txt,'Offset') || startsWith(txt,'Noise')
            nm = iff2(startsWith(txt,'Offset'),'Offset','Noise');
            v = str2double(regexp(txt,'-?\d+\.?\d*(?= V)','match','once'));
            if isnan(v), continue; end
            on = abs(pv.(nm)) < 0.005 && abs(v) >= 0.005;  off = abs(pv.(nm)) >= 0.005 && abs(v) < 0.005;
            big = abs(v - pv.(nm)) > 0.05;
            if on || big, tm(end+1) = tk; tl{end+1} = sprintf('%s %.2f V',lower(nm),v); %#ok<AGROW>
            elseif off,   tm(end+1) = tk; tl{end+1} = sprintf('%s cleared',lower(nm)); %#ok<AGROW>
            end
            pv.(nm) = v;
        end
    end
end
function r = iff2(c,a,b)
    if c, r = a; else, r = b; end
end
