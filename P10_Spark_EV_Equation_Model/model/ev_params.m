%% ev_params.m - parameters of the rebuilt EV model (2015 Chevrolet Spark EV)
%  Run as a script (variables go to the base workspace). Every value is either
%  a vehicle datasheet value or was identified from the dyno test data
%  (identification notes in the comment on each line).
%  STUDENT: Munavath Pavan Kalyan  ROLL NO: ED26M007  (ED5330, IIT Madras)

%% --- vehicle / chassis -------------------------------------------------------
M_eff      = 1423;          % [kg]  effective mass incl. rotating inertia; fitted: F = M*a + road load (same value, 1422-1423, in all 4 datasets)
road_C     = 0.3648587123;   % [N/(m/s)^2] speed^2 road-load coefficient, fitted to dyno tractive effort
road_F0    = 0;             % [N]   constant road-load offset (dyno setting). Set per dataset in run_ev_rebuilt.m (see F0_ds10)
F0_ds10    = 787.8994408;   % [N]   dataset 61508010 shows ~+790 N extra constant load in the measured tractive effort

%% --- driver (speed controller) -----------------------------------------------
Kp_drv     = 3000;         % [N/(m/s)]  proportional gain on speed error
Ki_drv     = 600;          % [N/m]      integral gain
Fi_lim     = 1500;         % [N]        integral clamp (anti-windup)
tau_d      = 0.3;          % [s]        reference-acceleration filter time constant

%% --- final drive / motor -----------------------------------------------------
fd_ratio   = 3.87;         % [-]   final drive ratio
r_wh       = 0.266;        % [m]   wheel radius
eta_fd     = 0.97;         % [-]   final-drive efficiency (limit calculation only)
mot_rpm    = [2497.261085 2589.266061 2694.413316 2838.99242 3009.857085 3207.009316 3404.161546 3561.883932 3745.891878 3943.044109 4166.483905 4376.779417 4613.362495 4784.22716 4994.522672 5217.962468 5507.118672 5848.849004 6177.436055 6519.16739 6913.471851 7281.488746 7715.224055 8096.385234 8464.402129 8871.849872 9213.581207 9581.598102 10028.47669 10501.64184 10948.52144 11369.11246 11697.69951 12000];   % [rpm] motor max-torque curve (from your original table)
mot_trq    = [300 288.5714304 278.0952363 266.1904562 253.3333279 239.5238059 226.6666685 217.1428499 207.1428571 198.0952308 188.5714213 179.5238132 171.4285714 164.7618975 158.5714249 151.904751 144.2857107 135.7142857 129.0476118 121.4285714 115.7142458 109.5238095 102.3809524 97.61904762 92.85714286 89.52376956 85.23808434 81.90476554 78.0952272 73.80952381 70.47615051 68.57143584 65.71426392 64.28571429];   % [Nm]

%% --- powertrain electrical losses (identified from measured battery power vs wheel power)
eta_drive  = 0.8382203567;   % [-]   wheel -> DC bus efficiency while driving
eta_regen  = 0.8701687636;   % [-]   wheel -> DC bus efficiency while regenerating
k_v        = 127.0869378;   % [W/(m/s)] speed-proportional loss (iron, windage, gear drag)
k_T        = 0.0002464221454;   % [W/N^2]   torque-squared (copper) loss
P_acc      = 455;          % [W]   accessory load, measured at standstill (~455 W)

%% --- regenerative braking ----------------------------------------------------
regen_v0   = 0.3631916748;   % [m/s] regen starts to fade in above this speed
regen_v1   = 1.180274232;   % [m/s] full regen above this speed
P_regen_max= 58623.3375;   % [W]   max regen power at the wheels

%% --- battery (96S Li-ion, 52 Ah) ---------------------------------------------
OCV_soc    = [10 20 30 40 50 60 70 80 90 100];          % [%]
OCV_tbl    = [334.9819958 343.3766257 350.9902616 356.6779402 363.6023733 369.8340887 375.7400381 383.10451 387.5728969 394.7542174];   % [V]   open-circuit voltage, identified (current-measured fit)
R_soc      = [10 30 50 70 90];                  % [%]
R_dis_tbl  = [0.07754774987 0.06006693638 0.07472911867 0.07664209322 0.08300123023];          % [Ohm] discharge internal resistance
R_chg_ratio= 0.929829501;           % [-]   charge resistance = ratio * discharge resistance
Rp_polar   = 0.04656139153;           % [Ohm] polarisation resistance (1 RC branch)
tau_polar  = 26.55748168;          % [s]   polarisation time constant
Qa_cap     = 56.42752024;         % [Ah]  effective capacity Q(SOC) = Qa + Qb*SOC  (BMS SOC is not pure coulomb counting)
Qb_cap     = -0.120238352;         % [Ah/%]
I_max      = 500;            % [A]   current limit
