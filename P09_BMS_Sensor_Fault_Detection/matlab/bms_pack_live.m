%% bms_pack_live.m
%  Live dashboard for the BMS pack. The Simulink model BMS_pack.slx runs as ONE continuous
%  simulation (paced to a chosen speed). The dashboard sliders and buttons change the running
%  model at once, and the dashboard shows the signals read from the running model.
%  When the run ends everything is saved and the report is shown by bms_pack_main.
%
%  What you see:
%    - one vertical bar per cell: |sensor voltage - model voltage| in mV (peak since the last screen update)
%    - a lamp per cell (green healthy, yellow suspected, red fault latched)
%    - a banner with the BMS state and the warning text
%    - the Simulink scopes (Residual_Scope, Mode_And_Contactor_Scope) moving live
%    - the first 300 s are a WARM-UP: the BMS cannot detect faults yet, so the fault sliders are locked until it is over
%  What you can do:
%    - inject an OFFSET on the faulty-cell sensor (offset slider, or Arduino A0 level)
%    - inject NOISE on the same sensor (noise slider, or the wiggle of the Arduino A0 signal)
%    - "Acknowledge warning"  : the BMS keeps running on the estimated voltage
%      (if nobody acknowledges within T_ack simulated seconds the supply is stopped)
%    - "Sensor replaced - recheck" : the BMS compares the sensor with the model again;
%      if it is healthy for N_recheck samples, normal operation resumes.
%      (Put the sliders back to 0 first - that is the replaced sensor.)
%      A fault stays latched until you press this button: moving a slider back to 0 does NOT clear it by itself.
%      When the injected fault is 0 and the sensor reads healthy again, the banner says so and this button turns yellow.
%    - "Reset protection trip" : a protection trip (voltage, current or temperature limit) keeps the supply off until it is
%      reset by this button (once the cause is gone) or by a successful recheck.
%    - "Stop run" ends the session
%  Saved when the run ends (folder BMS_Pack):
%    BMS_pack_live_session.mat / .csv   all signals, injected voltage, actions, events
%    BMS_pack_live_report.txt           the report: fault table, results in the format of the main-code table, actions
%    BMS_pack_live_report.png           overview graph of the session
%    BMS_pack_live_test.png             the same 4 graphs as the test figures of the main code, for YOUR faults
%    BMS_pack_live_healthy.png          the same graphs as the healthy-run figure of the main code (SOC, bleed, temperature, SOH)
%    (the report is also shown again by:  bms_live_report = true; bms_pack_main)
%
%  Settings you may change before running (each one counts for ONE run only, then it is cleared):
%    live_speed = 5;      % simulated seconds per real second (0 = as fast as possible)
%    live_Tend  = 3600;   % length of the run in simulated seconds
%    live_scopes = true;  % open the Simulink scopes while running
%    live_report = true;  % show the report in bms_pack_main when the run ends
%    hw_port  = "COM5";   % serial port of the Arduino ("" = find automatically)
%    hw_use   = false;    % skip the Arduino search
%    hw_gain  = 0.1;      % injected volts per volt on A0 (5 V on A0 -> 0.5 V fault)
%                         % the same gain turns the A0 noise into injected noise
%    hw_zero  = 0;        % A0 voltage that means "no fault"
%    live_autotest = true;               % scripted demo: offset fault, then noise fault (no Arduino)
%    live_capture = [920 960 1100];      % save the dashboard as PNG at these simulated times
%  The older version that restarts the model every few seconds is bms_pack_live_chunked.m.

if ~exist('hw_port','var'),       hw_port = "";      end
if ~exist('hw_baud','var'),       hw_baud = 115200;  end
if ~exist('hw_gain','var'),       hw_gain = 0.1;     end
if ~exist('hw_zero','var'),       hw_zero = 0;       end
if ~exist('hw_use','var'),        hw_use  = true;    end
if ~exist('hw_nwin','var'),       hw_nwin = 40;      end   % A0 samples kept for the noise estimate (100 ms each)
if ~exist('live_Tend','var'),     live_Tend  = 3600; end
if ~exist('live_speed','var'),    live_speed = 5;    end
if ~exist('live_scopes','var'),   live_scopes = true; end
if ~exist('live_report','var'),   live_report = true; end
if ~exist('live_autotest','var'), live_autotest = false; end
if ~exist('live_capture','var'),  live_capture  = [];    end

% These settings count for ONE run only. (A demo setting such as live_autotest = true must not stay in the
% workspace and start the scripted demo again next time.)  Set them again before a run if you want them.
LV = struct('Tend',live_Tend,'speed',live_speed,'scopes',live_scopes,'report',live_report, ...
            'autotest',live_autotest,'capture',live_capture,'hw_use',hw_use);
clear live_Tend live_speed live_scopes live_report live_autotest live_capture hw_use
if LV.autotest
    fprintf('SCRIPTED DEMO: the offset and noise are injected automatically (live_autotest was set to true for this run).\n');
end

% ---- variables and model (built if needed, tests are not run)
bms_build_only = true;
bms_pack_main;
clear bms_build_only
load_system(mdl);
fc = fault_cell;
names = {'V_meas','V_bms','V_true','V_hat','residual','fault_cell','SOC_true','SOC_hat','T_cell', ...
         'I_pack','I_meas','bal_cmd','fan_cmd','mode','contactor','R0_hat','SOH_R','SOH_Q', ...
         'I_dis_lim','cusum','time_left','v_fault','i_fault','prot_trip','acked','SOC_min','v_inject'};
nSig = numel(names);

% ---- blocks that the dashboard changes while the model runs, and the logging blocks that are read
bInj = findBlk(mdl,'HW_Injected_Voltage');  bNoi = findBlk(mdl,'HW_Noise_Size');
bAck = findBlk(mdl,'Op_Ack_Button');        bRec = findBlk(mdl,'Op_Recheck_Button');
try, bTrip = findBlk(mdl,'Trip_Reset_Button'); catch, bTrip = []; end   % reset of a protection trip
% live reading: each logged signal is traced back to the block that produces it, and that block's
% output is read while the model runs (the logging blocks themselves cannot be read live)
spScopes = get_param([mdl '/Scopes'],'PortHandles');
srcH = zeros(1,nSig); srcP = zeros(1,nSig); tpPorts = [];
iFltCell = find(strcmp(names,'fault_cell')); iFltI = find(strcmp(names,'i_fault'));
for k = 1:nSig
    nm = names{k};
    if strcmp(nm,'i_fault'), continue; end                 % computed from the cell flags (all four cells flagged)
    try
        if strcmp(nm,'v_inject')
            sb = findBlk(mdl,'Fault_Voltage'); sp1 = 1;
        else
            [sb,sp1] = srcOf(spScopes.Inport(k));
        end
        srcH(k) = get_param(sb,'Handle'); srcP(k) = sp1;
        ph = get_param(sb,'PortHandles'); set_param(ph.Outport(sp1),'TestPoint','on');
        tpPorts(end+1) = ph.Outport(sp1); %#ok<SAGROW>
    catch ME
        fprintf('Signal %s cannot be read live (%s); its dashboard value stays empty.\n',nm,ME.message);
        srcH(k) = 0;
    end
end

% ---- Arduino (optional)
ard = []; hw_status = 'Arduino: not connected (sliders are used)';
if LV.hw_use && ~LV.autotest
    try
        ports = serialportlist("available");
        if strlength(string(hw_port)) == 0 && ~isempty(ports), cand = ports; else, cand = string(hw_port); end
        for pp = 1:numel(cand)
            if strlength(cand(pp)) == 0, continue; end
            try
                a = serialport(cand(pp),hw_baud,'Timeout',1);
                configureTerminator(a,"LF"); pause(2.2); flush(a);
                okv = false; t0 = tic;
                while toc(t0) < 2.5 && ~okv
                    if a.NumBytesAvailable > 0
                        v = str2double(strtrim(readline(a)));
                        okv = ~isnan(v) && v >= -0.1 && v <= 5.5;
                    else
                        pause(0.05);
                    end
                end
                if okv
                    ard = a; hw_status = sprintf('Arduino: connected on %s',cand(pp)); break;
                else
                    clear a
                end
            catch
            end
        end
    catch
    end
end

% ---- dashboard
figName = 'BMS pack - live dashboard';  if LV.autotest, figName = [figName ' (SCRIPTED DEMO - the sliders move by themselves)']; end
fig = uifigure('Name',figName,'Position',[60 60 1200 690]);
try, theme(fig,'light'); catch, end
setappdata(fig,'ack',0); setappdata(fig,'stop',0);
banner = uilabel(fig,'Position',[20 630 1160 48],'FontSize',17,'FontWeight','bold', ...
    'HorizontalAlignment','center','BackgroundColor',[0.20 0.55 0.25],'FontColor','w','Text','Starting ...','WordWrap','on');
pnl = uipanel(fig,'Title',sprintf('Sensor check per cell: |sensor - model| [mV]   (threshold %g mV)',1e3*thr), ...
    'Position',[20 255 340 365]);
barMax = 4*thr*1e3;
gau = gobjects(1,Ncell); lmp = gobjects(1,Ncell);
for c = 1:Ncell
    gau(c) = uigauge(pnl,'linear','Orientation','vertical','Position',[18+80*(c-1) 75 62 250], ...
        'Limits',[0 barMax],'ScaleColors',{[0.3 0.75 0.3],[0.85 0.2 0.2]}, ...
        'ScaleColorLimits',[0 1e3*thr; 1e3*thr barMax]);
    lmp(c) = uilamp(pnl,'Position',[36+80*(c-1) 40 26 26],'Color',[0.3 0.75 0.3]);
    uilabel(pnl,'Position',[22+80*(c-1) 12 60 22],'Text',sprintf('Cell %d',c),'HorizontalAlignment','center');
end
btnAck = uibutton(fig,'push','Text','Acknowledge warning','Position',[20 205 165 42],'FontWeight','bold', ...
    'ButtonPushedFcn',@(b,e) setappdata(fig,'ack',1));
btnRe  = uibutton(fig,'state','Text','Sensor replaced - recheck','Position',[195 205 165 42],'FontWeight','bold');
btnReColor = btnRe.BackgroundColor;                 % normal colour of the recheck button (it is highlighted when it is the next thing to press)
btnStop = uibutton(fig,'push','Text','Stop run','Position',[20 20 80 34], ...
    'ButtonPushedFcn',@(b,e) setappdata(fig,'stop',1));
btnTrip = uibutton(fig,'push','Text','Reset protection trip','Position',[108 20 165 34],'FontWeight','bold', ...
    'ButtonPushedFcn',@(b,e) setappdata(fig,'trip',1));
btnTripColor = btnTrip.BackgroundColor;
setappdata(fig,'trip',0);
uilabel(fig,'Position',[20 172 340 22],'Text',sprintf('Inject OFFSET on the cell %d sensor [V]:',fc));
sld = uislider(fig,'Position',[35 164 310 3],'Limits',[-0.3 0.3],'Value',0,'MajorTicks',-0.3:0.1:0.3);
uilabel(fig,'Position',[20 118 340 22],'Text',sprintf('Inject NOISE on the cell %d sensor, std dev [V]:',fc));
sldN = uislider(fig,'Position',[35 110 310 3],'Limits',[0 0.2],'Value',0,'MajorTicks',0:0.05:0.2);
sld.Enable = 'off'; sldN.Enable = 'off'; slOn = false;     % locked while the BMS warms up (fault detection starts at t = warm)
hwLabel = uilabel(fig,'Position',[20 58 340 26],'Text',hw_status,'WordWrap','on');
ax1 = uiaxes(fig,'Position',[375 335 560 285]); title(ax1,sprintf('Cell %d voltage: sensor reading, value used by the BMS, true value',fc)); ylabel(ax1,'Cell voltage [V]'); xlabel(ax1,'Time [s]'); grid(ax1,'on');
ax2 = uiaxes(fig,'Position',[375 30 560 295]);  title(ax2,'Voltage residual (sensor - BMS model) of every cell'); ylabel(ax2,'Residual [V]'); xlabel(ax2,'Time [s]'); grid(ax2,'on');
for axq = [ax1 ax2], axq.FontSize = 11; axq.Title.FontSize = 12; axq.XColor = [0.15 0.15 0.15]; axq.YColor = [0.15 0.15 0.15]; axq.Color = 'w'; end
cc4 = [0 0.447 0.741; 0.850 0.325 0.098; 0.200 0.627 0.173; 0.494 0.184 0.556];   % same colour per cell as in the Simulink scopes and the report graphs
txt = uitextarea(fig,'Position',[950 30 235 590],'Editable','off','FontName','Consolas','FontSize',12);
hl1 = plot(ax1,NaN,NaN,NaN,NaN,NaN,NaN,'LineWidth',1.3); set(hl1(3),'LineStyle','--');
set(hl1(1),'Color',cc4(1,:)); set(hl1(2),'Color',cc4(2,:)); set(hl1(3),'Color',[0.15 0.15 0.15]);
legend(ax1,{'Sensor reading','Used by the BMS','True voltage'},'Location','north','Orientation','horizontal','Box','on');
hl2 = plot(ax2,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,'LineWidth',1.0); hold(ax2,'on');
for q = 1:numel(hl2), hl2(q).Color = cc4(q,:); end
hth = plot(ax2,[0 1],[thr thr],'r--',[0 1],[-thr -thr],'r--'); hold(ax2,'off');
legend(ax2,[hl2(:); hth(1)],{'Cell 1','Cell 2','Cell 3','Cell 4',sprintf('Detection threshold (+/-%g mV)',1e3*thr)},'Location','northeast','NumColumns',2,'Box','on');
drawnow;

% ---- model settings for a continuous, paced run
set_param(mdl,'SaveFinalState','off','SaveOperatingPoint','off','LoadInitialState','off');
try, set_param(mdl,'FastRestart','off'); catch, end
set_param(mdl,'StopTime',num2str(LV.Tend));
if LV.speed > 0
    set_param(mdl,'EnablePacing','on','PacingRate',num2str(LV.speed));
else
    set_param(mdl,'EnablePacing','off');
end
set_param(bInj,'Value','0'); set_param(bNoi,'Gain','0'); set_param(bAck,'Value','0'); set_param(bRec,'Value','0');
if ~isempty(bTrip), set_param(bTrip,'Value','0'); end
if LV.scopes
    try
        open_system(mdl);
        open_system([mdl '/Scopes/Residual_Scope']);
        open_system([mdl '/Scopes/Mode_And_Contactor_Scope']);
    catch
    end
    try, figure(fig); catch, end
end
clear out
fprintf('Starting the continuous Simulink run (%g simulated s per real second, %g s long) ...\n',LV.speed,LV.Tend);
set_param(mdl,'SimulationCommand','start');
t0 = tic; stt = '';
while toc(t0) < 120
    stt = get_param(mdl,'SimulationStatus');
    if any(strcmp(stt,{'running','paused'})), break; end
    pause(0.1);
end
if ~any(strcmp(stt,{'running','paused'})), warning('The Simulink run did not start (status: %s).',stt); end

% ---- live loop
LOG = struct('t',[]);
for k = 1:nSig, LOG.(names{k}) = []; end
tLast = -1; lastMode = 0; events = {}; actions = cell(0,2); uiRows = 0; rPeak = zeros(1,Ncell);
curInj = 0; curNoi = 0; curAck = 0; curRe = 0; ackRelease = Inf; ackDone = false; curTrip = 0; tripRelease = Inf;
modeTxt = {'NORMAL','WARNING','SUPPLY STOPPED','RECHECK'};
a0buf = []; carry = ''; vA0 = NaN; uiTimer = tic; tcur = 0; vinj = 0; vnoi = 0;
onoff = {'open','closed'}; fanTxt = {'off','on'};
while isvalid(fig) && ~getappdata(fig,'stop')
    stt = get_param(mdl,'SimulationStatus');
    if strcmp(stt,'stopped'), break; end
    try, tcur = get_param(mdl,'SimulationTime'); catch, end

    % 1) wanted injection: Arduino if connected, otherwise the sliders (or the scripted demo)
    vinj = sld.Value; vnoi = sldN.Value;
    if LV.autotest
        vinj = 0.15*(tcur >= 400 && tcur < 700);          % offset fault
        vnoi = 0.10*(tcur >= 900 && tcur < 1000);         % noise fault
        btnRe.Value = (tcur >= 760 && tcur < 800) || (tcur >= 1060);
        if tcur >= 940 && ~ackDone, setappdata(fig,'ack',1); ackDone = true; end
    end
    if ~isempty(ard)
        try
            if ard.NumBytesAvailable > 0
                raw = [carry char(read(ard,ard.NumBytesAvailable,'char'))];
                iLF = find(raw == newline,1,'last');
                if ~isempty(iLF)
                    carry = raw(iLF+1:end);                      % keep an unfinished line for the next round
                    vals = str2double(regexp(strtrim(raw(1:iLF)),'[\r\n]+','split'));
                    vals = vals(~isnan(vals) & vals >= -0.1 & vals <= 5.5);
                    if ~isempty(vals), a0buf = [a0buf; vals(:)]; a0buf = a0buf(max(1,end-hw_nwin+1):end); end %#ok<AGROW>
                else
                    carry = raw;
                end
            end
            if ~isempty(a0buf)
                vA0  = mean(a0buf(max(1,end-9):end));            % A0 level  -> injected offset
                vinj = hw_gain*(vA0 - hw_zero);
                vnoi = 0;
                if numel(a0buf) >= 8                              % A0 wiggle -> injected noise (robust std of the sample-to-sample change)
                    dd = diff(a0buf); nz = 1.4826*median(abs(dd - median(dd)))/sqrt(2);
                    if hw_gain*nz >= 0.002, vnoi = hw_gain*nz; end
                end
            end
        catch
        end
    end

    % the BMS cannot detect faults before t = warm (the observer is still learning): nothing is injected until then
    if tcur < warm, vinj = 0; vnoi = 0; end

    % 2) put the changes into the RUNNING model (block parameters are tuned while it runs)
    try
        chg = abs(vinj - curInj);                                  % offset: apply changes above 2 mV, log the real ones
        if chg > 1e-9 && (chg > 0.002 || vinj == 0)
            set_param(bInj,'Value',sprintf('%.6g',vinj));
            if chg > 0.01 || vinj == 0 || curInj == 0
                actions(end+1,:) = {tcur, sprintf('Offset on the cell %d sensor set to %.3f V',fc,vinj)}; %#ok<SAGROW>
                events{end+1} = sprintf('t=%5d s: offset %.3f V',round(tcur),vinj); %#ok<SAGROW>
            end
            curInj = vinj;
        end
        chg = abs(vnoi - curNoi);                                  % noise: same rule
        if chg > 1e-9 && (chg > 0.002 || vnoi == 0)
            set_param(bNoi,'Gain',sprintf('%.6g',vnoi));
            if chg > 0.01 || vnoi == 0 || curNoi == 0
                actions(end+1,:) = {tcur, sprintf('Noise on the cell %d sensor set to %.3f V (std dev)',fc,vnoi)}; %#ok<SAGROW>
                events{end+1} = sprintf('t=%5d s: noise %.3f V',round(tcur),vnoi); %#ok<SAGROW>
            end
            curNoi = vnoi;
        end
        if getappdata(fig,'ack') && curAck == 0
            set_param(bAck,'Value','1'); curAck = 1; ackRelease = tcur + 3; setappdata(fig,'ack',0);
            actions(end+1,:) = {tcur, 'Acknowledge warning pressed'}; %#ok<SAGROW>
            events{end+1} = sprintf('t=%5d s: acknowledge',round(tcur)); %#ok<SAGROW>
        end
        if curAck == 1 && tcur >= ackRelease, set_param(bAck,'Value','0'); curAck = 0; end
        if getappdata(fig,'trip') && curTrip == 0
            setappdata(fig,'trip',0);
            if ~isempty(bTrip)
                set_param(bTrip,'Value','1'); curTrip = 1; tripRelease = tcur + 3;
                actions(end+1,:) = {tcur, 'Reset protection trip pressed'}; %#ok<SAGROW>
                events{end+1} = sprintf('t=%5d s: reset protection trip',round(tcur)); %#ok<SAGROW>
            end
        end
        if curTrip == 1 && tcur >= tripRelease, set_param(bTrip,'Value','0'); curTrip = 0; end
        reWant = double(btnRe.Value);
        if reWant ~= curRe
            set_param(bRec,'Value',sprintf('%d',reWant)); curRe = reWant;
            if reWant, aTxt = 'Sensor replaced - recheck pressed'; else, aTxt = 'Recheck button released'; end
            actions(end+1,:) = {tcur, aTxt}; %#ok<SAGROW>
            events{end+1} = sprintf('t=%5d s: %s',round(tcur),lower(aTxt)); %#ok<SAGROW>
        end
    catch ME
        fprintf('Could not change the running model: %s\n',ME.message);
    end

    % 3) read the signals from the running model
    row = cell(1,nSig); okRow = true;
    for k = 1:nSig
        if k == iFltI, continue; end
        if srcH(k) == 0, row{k} = NaN; continue; end         % signal that could not be traced
        try
            rto = get_param(srcH(k),'RuntimeObject');
            dv  = rto.OutputPort(srcP(k)).Data;
            row{k} = double(dv(:)).';
        catch
            okRow = false; break;
        end
    end
    if okRow, row{iFltI} = double(all(row{iFltCell} > 0.5)); end
    if okRow && tcur > tLast && ~(numel(row{strcmp(names,'V_true')}) >= fc && row{strcmp(names,'V_true')}(fc) < 0.5)   % (skip the empty reading before the first step)
        LOG.t(end+1,1) = tcur; tLast = tcur;
        for k = 1:nSig, LOG.(names{k})(end+1,1:numel(row{k})) = row{k}; end
    end

    % 4) update the dashboard (about 3 times per second)
    if ~isempty(LOG.t) && toc(uiTimer) > 0.35
        uiTimer = tic;
        if size(LOG.residual,1) > uiRows
            rPeak = 1e3*max(abs(LOG.residual(uiRows+1:end,:)),[],1);
        end
        uiRows = size(LOG.residual,1);
        tNow  = LOG.t(end);
        f_now = LOG.fault_cell(end,:) > 0.5;
        md    = round(LOG.mode(end)); ack = LOG.acked(end) > 0.5; ifl = LOG.i_fault(end) > 0.5;
        for c = 1:Ncell
            gau(c).Value = min(rPeak(c),barMax);
            if f_now(c),               lmp(c).Color = [0.85 0.2 0.2];
            elseif rPeak(c) > 1e3*thr, lmp(c).Color = [0.95 0.8 0.1];
            else,                      lmp(c).Color = [0.3 0.75 0.3]; end
        end
        if ifl, who = 'current sensor'; elseif any(f_now), who = sprintf('voltage sensor of cell %d',find(f_now,1)); else, who = ''; end
        % the injected fault is back to 0 and the sensor reads healthy, but the BMS still holds the fault until "recheck" is pressed
        healthyNow = false;
        if any(md == [1 2]) && abs(vinj) < 0.005 && vnoi < 0.005
            nn = size(LOG.residual,1);
            healthyNow = all(abs(LOG.residual(max(1,nn-9):nn,fc)) < thr);
        end
        tripNow = LOG.prot_trip(end) > 0.5;
        if ~slOn && tNow >= warm, sld.Enable = 'on'; sldN.Enable = 'on'; slOn = true; end
        if tripNow
            banner.Text = 'PROTECTION TRIP - a voltage, current or temperature limit was crossed. Supply stopped. Press "Reset protection trip" when the cause is gone (a successful recheck also resets it).';
            banner.BackgroundColor = [0.75 0.1 0.1];
        elseif md == 0 && tNow < warm
            banner.Text = sprintf('WARM-UP - the BMS is learning the cells (%d of %d s). Fault sliders unlock at %d s.',round(tNow),round(warm),round(warm));
            banner.BackgroundColor = [0.30 0.40 0.60];
        elseif md == 0
            banner.Text = 'NORMAL - all sensors healthy'; banner.BackgroundColor = [0.20 0.55 0.25];
        elseif healthyNow && md == 2
            banner.Text = 'SUPPLY STOPPED - the sensor reads healthy again (injected fault is 0). Press "Sensor replaced - recheck" to restart the supply.';
            banner.BackgroundColor = [0.75 0.1 0.1];
        elseif healthyNow && ~ack
            banner.Text = sprintf('WARNING - the sensor reads healthy again (injected fault is 0). Press "Sensor replaced - recheck" within %d s or the supply will be stopped.',round(LOG.time_left(end)));
            banner.BackgroundColor = [0.90 0.50 0.05];
        elseif healthyNow
            banner.Text = 'FAULT STILL HELD - the sensor reads healthy again (injected fault is 0). Press "Sensor replaced - recheck" to return to normal operation.';
            banner.BackgroundColor = [0.80 0.60 0.05];
        elseif md == 1 && ~ack
            banner.Text = sprintf('WARNING: SENSOR FAULT OCCURRED (%s). Acknowledge within %d s or the supply will be stopped.',who,round(LOG.time_left(end)));
            banner.BackgroundColor = [0.90 0.50 0.05];
        elseif md == 1
            banner.Text = sprintf('SENSOR FAULT ACKNOWLEDGED (%s). Running on the estimated voltage at reduced current. Replace the sensor, then press Recheck.',who);
            banner.BackgroundColor = [0.80 0.60 0.05];
        elseif md == 2
            banner.Text = sprintf('SUPPLY STOPPED - sensor fault was not acknowledged (%s). Replace the sensor, then press Recheck.',who);
            banner.BackgroundColor = [0.75 0.1 0.1];
        else
            banner.Text = sprintf('RECHECK - comparing the sensor with the model (%s). The sensor is accepted after %d healthy samples.',who,N_recheck);
            banner.BackgroundColor = [0.15 0.35 0.70];
        end
        if healthyNow, btnRe.BackgroundColor = [1.00 0.85 0.35]; else, btnRe.BackgroundColor = btnReColor; end
        if tripNow, btnTrip.BackgroundColor = [1.00 0.85 0.35]; else, btnTrip.BackgroundColor = btnTripColor; end
        if md ~= lastMode
            events{end+1} = sprintf('t=%5d s: %s -> %s',round(tNow),modeTxt{lastMode+1},modeTxt{md+1}); %#ok<SAGROW>
            if lastMode == 3 && md ~= 3 && btnRe.Value && ~LV.autotest, btnRe.Value = false; end   % release the recheck button when a recheck ends
            lastMode = md;
        end
        wdw = LOG.t >= tNow - 600;
        set(hl1(1),'XData',LOG.t(wdw),'YData',LOG.V_meas(wdw,fc));
        set(hl1(2),'XData',LOG.t(wdw),'YData',LOG.V_bms(wdw,fc));
        set(hl1(3),'XData',LOG.t(wdw),'YData',LOG.V_true(wdw,fc));
        yc = LOG.V_true(wdw,fc); yc = yc(yc > 0.5); if isempty(yc), yc = 4; end; ylim(ax1,[min(yc)-0.35 max(yc)+0.65]);
        for c = 1:Ncell, set(hl2(c),'XData',LOG.t(wdw),'YData',LOG.residual(wdw,c)); end
        xl = [max(0,tNow-600) max(tNow,60)]; xlim(ax1,xl); xlim(ax2,xl); ylim(ax2,[-4*thr 4*thr*1.7]);
        set(hth(1),'XData',xl,'YData',[thr thr]); set(hth(2),'XData',xl,'YData',[-thr -thr]);
        S1 = {sprintf('Time        %6d s',round(tNow)), ...
              sprintf('State       %s',modeTxt{md+1}), ...
              sprintf('Contactor   %s',onoff{(LOG.contactor(end)>0.5)+1}), ...
              sprintf('Current     %6.2f A',LOG.I_pack(end)), ...
              sprintf('Inj. offset %6.3f V',curInj), ...
              sprintf('Inj. noise  %6.3f V',curNoi), '', ...
              'Cell        1     2     3     4', ...
              ['SOC  %    ' sprintf('%6.1f',100*LOG.SOC_hat(end,:))], ...
              ['V sensor  ' sprintf('%6.2f',LOG.V_meas(end,:))], ...
              ['V used    ' sprintf('%6.2f',LOG.V_bms(end,:))], ...
              ['Temp C    ' sprintf('%6.1f',LOG.T_cell(end,:))], ...
              ['Bleed     ' sprintf('%6d',round(LOG.bal_cmd(end,:)))], ...
              ['SOH cap % ' sprintf('%6.0f',100*LOG.SOH_Q(end,:))], ...
              ['SOH res % ' sprintf('%6.0f',100*LOG.SOH_R(end,:))], ...
              ['R0 mOhm   ' sprintf('%6.1f',1e3*LOG.R0_hat(end,:))], '', ...
              sprintf('Fan         %s',fanTxt{(LOG.fan_cmd(end)>0.5)+1}), '', 'Events:'};
        txt.Value = [S1, events(max(1,end-8):end)];
        if ~isempty(ard)
            try, write(ard,sprintf('W%dC%d\n',md>0,LOG.contactor(end)>0.5),'char'); catch, end
            if ~isnan(vA0), hwLabel.Text = sprintf('%s   A0 = %.2f V',hw_status,vA0); end
        end
        drawnow limitrate;
        if ~isempty(LV.capture) && tNow >= LV.capture(1)
            drawnow; capName = fullfile(thisdir,sprintf('BMS_dashboard_%04ds.png',round(tNow)));
            try
                exportapp(fig,capName,'Resolution',200);
            catch
                try, exportapp(fig,capName); catch, try, exportgraphics(fig,capName,'Resolution',200); catch, end, end
            end
            LV.capture(1) = [];
        end
    end
    pause(0.08);
end

% ---- finish: stop the model, restore it, save everything
try
    if ~strcmp(get_param(mdl,'SimulationStatus'),'stopped')
        set_param(mdl,'SimulationCommand','stop');
        t0 = tic; while ~strcmp(get_param(mdl,'SimulationStatus'),'stopped') && toc(t0) < 60, pause(0.1); end
    end
catch
end
pause(0.5);
try, set_param(bInj,'Value','hw_inject'); set_param(bNoi,'Gain','hw_noise'); catch, end
try, set_param(bAck,'Value','op_ack_btn'); set_param(bRec,'Value','op_recheck_btn'); catch, end
try, if ~isempty(bTrip), set_param(bTrip,'Value','op_trip_reset'); end, catch, end
try, set_param(mdl,'EnablePacing','off','StopTime','Tstop'); catch, end
for k = 1:numel(tpPorts), try, set_param(tpPorts(k),'TestPoint','off'); catch, end, end
if ~isempty(ard), try, write(ard,sprintf('W0C0\n'),'char'); catch, end, clear ard, end
hw_inject = 0; hw_noise = 0; op_ack_btn = 0; op_recheck_btn = 0; op_trip_reset = 0;

% all signals: the model's own complete log if it is there, otherwise what the dashboard read
sig = struct(); useOut = false;
if exist('out','var') && isa(out,'Simulink.SimulationOutput')
    try
        tS = out.tout(:); nS = numel(tS);
        for k = 1:nSig
            d = out.(['log_' names{k}]); if isvector(d), d = d(:); end
            nS = min(nS,size(d,1));
        end
        tS = tS(1:nS);
        for k = 1:nSig
            d = out.(['log_' names{k}]); if isvector(d), d = d(:); end
            sig.(names{k}) = double(d(1:nS,:));
        end
        useOut = nS > 5;
    catch
        useOut = false;
    end
end
if ~useOut
    fprintf('The complete model log was not available, so the values read by the dashboard are saved.\n');
    tS = LOG.t(:);
    for k = 1:nSig, sig.(names{k}) = LOG.(names{k}); end
end
cfg = struct('thr',thr,'Ncell',Ncell,'fault_cell',fc,'warm',warm,'T_ack',T_ack,'N_recheck',N_recheck,'Ts',Ts,'speed',LV.speed,'from_model_log',useOut, ...
    'soh_cap_true',soh_cap_true,'R0c',R0c,'Tamb',Tamb);
Ssave = struct('t',tS,'sig',sig,'cfg',cfg,'actions',{actions},'events',{events},'stamp',datestr(now,'yyyy-mm-dd HH:MM:SS'));
save(fullfile(thisdir,'BMS_pack_live_session.mat'),'-struct','Ssave');
try
    M = tS(:); H = {'time_s'};
    for k = 1:nSig
        w = size(sig.(names{k}),2);
        for c = 1:w
            M = [M sig.(names{k})(:,c)]; %#ok<AGROW>
            if w == 1, H{end+1} = names{k}; else, H{end+1} = sprintf('%s_%d',names{k},c); end %#ok<AGROW>
        end
    end
    writetable(array2table(M,'VariableNames',H),fullfile(thisdir,'BMS_pack_live_session.csv'));
catch ME
    fprintf('CSV file not written: %s\n',ME.message);
end
fid = fopen(fullfile(thisdir,'BMS_pack_live_events.txt'),'w');
fprintf(fid,'Live run ended at t = %g s\r\n',tcur); fprintf(fid,'%s\r\n',events{:}); fclose(fid);
fprintf('Live run ended at t = %g s. Saved: BMS_pack_live_session.mat / .csv\n',tcur);
fprintf('  %s\n',events{:});
if LV.report
    bms_live_report = true; bms_pack_main;
end

%% ------------------------------------------------------------------ local functions
function b = findBlk(mdl,nm)
    c = find_system(mdl,'Name',nm);
    if isempty(c), error('Block "%s" not found in the model. Run bms_pack_main once to rebuild the model.',nm); end
    b = c{1};
end
function [blk,pn] = srcOf(ip)
    % block (and its output port number) that really produces the signal arriving at input port ip
    ln  = get_param(ip,'Line');
    sp  = get_param(ln,'SrcPortHandle');
    blk = get_param(sp,'Parent'); pn = get_param(sp,'PortNumber');
    bt  = get_param(blk,'BlockType');
    if strcmp(bt,'SubSystem') && strcmp(get_param(blk,'Mask'),'off')
        ob = find_system(blk,'SearchDepth',1,'BlockType','Outport','Port',num2str(pn));
        p2 = get_param(ob{1},'PortHandles');
        [blk,pn] = srcOf(p2.Inport(1));
    elseif strcmp(bt,'Inport')
        par = get_param(blk,'Parent'); n = str2double(get_param(blk,'Port'));
        pp  = get_param(par,'PortHandles');
        [blk,pn] = srcOf(pp.Inport(n));
    end
end
