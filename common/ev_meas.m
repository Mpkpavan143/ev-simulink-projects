function ev_meas(mdl, kind, name, pos, tag)
%EV_MEAS Add a voltage ('V') or current ('I') sensor and publish it as Goto tag.
%  Connect the electrical ports 'p' and 'n' of block NAME afterwards.
if kind == 'V'
    ev_add(mdl,'fl_lib/Electrical/Electrical Sensors/Voltage Sensor',name,[pos(1) pos(2) 34 34]);
    port = 'V'; unit = 'V';
else
    ev_add(mdl,'fl_lib/Electrical/Electrical Sensors/Current Sensor',name,[pos(1) pos(2) 34 34]);
    port = 'I'; unit = 'A';
end
ev_p2s(mdl,[name '_PS'],[pos(1)+55 pos(2)-30],unit);
ev_ssc(mdl,name,port,[name '_PS'],'input');
ev_goto(mdl,[name '_goto'],[pos(1)+100 pos(2)-31],tag);
ev_sl(mdl,[name '_PS/1'],[name '_goto/1']);
end
