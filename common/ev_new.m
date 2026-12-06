function ev_new(mdl, Tstop, Ts, mode)
%EV_NEW Create an empty model set up for Simscape circuit simulation.
%  mode = 'fixed' (switching circuits) or 'variable' (slow system models)
if nargin < 4, mode = 'fixed'; end
if bdIsLoaded(mdl), close_system(mdl,0); end
if isfile([mdl '.slx']), delete([mdl '.slx']); end
load_system('simulink'); load_system('fl_lib'); load_system('ee_lib');
load_system('nesl_utility');
new_system(mdl);
setappdata(0,'ev_conn',cell(0,4));      % wiring list used by ev_netcheck
set_param(mdl,'StopTime',num2str(Tstop,10));
if strcmp(mode,'fixed')
    set_param(mdl,'SolverType','Fixed-step','Solver','ode3','FixedStep',sprintf('%.17g',Ts));
else
    set_param(mdl,'SolverType','Variable-step','Solver','ode23t','MaxStep',num2str(Ts,10));
end
set_param(mdl,'ReturnWorkspaceOutputs','on');
end
