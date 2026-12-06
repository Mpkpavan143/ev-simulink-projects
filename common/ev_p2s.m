function ev_p2s(mdl, name, pos, unit)
%EV_P2S Physical -> Simulink signal converter
ev_add(mdl,'nesl_utility/PS-Simulink Converter',name,[pos(1) pos(2) 22 18],'Unit',unit);
end
