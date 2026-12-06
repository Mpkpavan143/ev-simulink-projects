function ev_s2ps(mdl, name, pos, unit)
%EV_S2PS Simulink -> physical signal converter
ev_add(mdl,'nesl_utility/Simulink-PS Converter',name,[pos(1) pos(2) 22 18],'Unit',unit);
end
