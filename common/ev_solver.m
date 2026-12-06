function ev_solver(mdl, pos, refBlock, refPort, Ts)
%EV_SOLVER Add electrical reference + solver configuration to a circuit node.
%  Ts > 0 uses the Simscape local fixed-step solver (fast for switching).
if ~isempty(Ts)
    ev_add(mdl,'nesl_utility/Solver Configuration','Solver_Config',[pos(1) pos(2) 40 30], ...
        'UseLocalSolver','on','LocalSolverSampleTime',Ts);
else
    ev_add(mdl,'nesl_utility/Solver Configuration','Solver_Config',[pos(1) pos(2) 40 30]);
end
ev_add(mdl,'fl_lib/Electrical/Electrical Elements/Electrical Reference','GND',[pos(1)+70 pos(2) 30 30]);
ev_ssc(mdl,'GND','V',refBlock,refPort);
ev_ssc(mdl,'Solver_Config','port',refBlock,refPort);
end
