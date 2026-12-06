function ev_sl(mdl, src, dst)
%EV_SL Connect Simulink signal ports, e.g. ev_sl(mdl,'A/1','B/2')
add_line(mdl, src, dst, 'autorouting', 'smart');
end
