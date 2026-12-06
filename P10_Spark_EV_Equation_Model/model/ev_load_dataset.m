function D = ev_load_dataset()
%EV_LOAD_DATASET  Load the four dyno datasets into the base workspace for EV_rebuilt.slx.
%
%   ev_load_dataset            % then press Run in EV_rebuilt.slx (it is also called automatically)
%
%   EV_rebuilt.slx has one vehicle "lane" per dataset (k = 1..4 = 61508010, 61508013, 61508014, 61508015).
%   Created in the base workspace (suffix _k = dataset number):
%     speed_profile_k  [t  mph]   test-cell speed command
%     hv_profile_k     [t  0/1]   HV battery contactor state from the test log (V_dyno > 50 V)
%     dyno_soc_k / dyno_current_k / dyno_voltage_k   [t  value]   measured battery signals (for the scopes)
%     soc_init_k       initial SOC [%]
%     road_F0_k        constant road-load offset of that dyno test [N]
%     T_end_k          length of dataset k [s]
%     stop_time        simulation stop time [s]  (= the longest dataset)
%
%   D = ev_load_dataset  also returns the raw columns of every dataset (D(k).t, .mph, .I, .V, .S, ...).
here  = fileparts(mfilename('fullpath'));
ev_params;                                                   % local copy, only used to read F0_ds10
names = {'61508010','61508013','61508014','61508015'};
F0set = [F0_ds10 0 0 0];                                     %#ok<NODEF>  dyno constant road-load offset of each test [N]
D = struct('name',{},'t',{},'mph',{},'I',{},'V',{},'S',{},'T_end',{},'soc_init',{},'road_F0',{});
for k = 1:numel(names)
    file = fullfile(here,'dataset',[names{k} '_Test_Data.xlsx']);
    if ~isfile(file), error('ev_load_dataset:nofile','Dataset file not found: %s',file); end
    T   = readtable(file,'VariableNamingRule','preserve');
    t   = double(T.("Time[sec]"));
    mph = double(T.("Dyno_Speed[mph]"));
    I   = double(T.("HV_Battery_Current[A]"));
    V   = double(T.("HV_Battery_Voltage[V]"));
    S   = double(T.("HV_Battery_SOC[%]"));
    T_end    = floor(max(t));
    soc_init = S(find(t>=0,1));
    ks = num2str(k);
    assignin('base',['speed_profile_' ks], [t mph]);
    assignin('base',['hv_profile_' ks],    [t double(V>50)]);
    assignin('base',['dyno_soc_' ks],      [t S]);
    assignin('base',['dyno_current_' ks],  [t I]);
    assignin('base',['dyno_voltage_' ks],  [t V]);
    assignin('base',['soc_init_' ks],      soc_init);
    assignin('base',['road_F0_' ks],       F0set(k));
    assignin('base',['T_end_' ks],         T_end);
    D(k) = struct('name',names{k},'t',t,'mph',mph,'I',I,'V',V,'S',S,'T_end',T_end,'soc_init',soc_init,'road_F0',F0set(k));
    fprintf('Dataset %s loaded (lane %d):  length %d s,  initial SOC = %.1f %%\n',names{k},k,T_end,soc_init);
end
stop_time = max([D.T_end]);
assignin('base','stop_time',stop_time);
fprintf('stop_time = %d s (longest dataset)\n',stop_time);
end
