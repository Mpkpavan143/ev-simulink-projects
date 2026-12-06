function [srcSign, senSign] = ev_signs()
%EV_SIGNS Find the sign convention of the torque source and torque sensor.
%  srcSign : +1 if a positive input (R on shaft, C on frame) speeds the shaft up
%  senSign : multiply the sensor reading by this to get motoring torque
m = 'ev_signtest';
ev_new(m, 0.1, 1e-3, 'variable');
ev_add(m,'fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source','Src',[100 100 40 40]);
ev_add(m,'fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor','Sen',[200 100 40 40]);
ev_add(m,'fl_lib/Mechanical/Rotational Elements/Inertia','J',[300 100 40 40],'inertia','1');
ev_add(m,'fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational Motion Sensor','W',[400 100 40 40]);
ev_add(m,'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference','Ref',[200 220 30 30]);
ev_add(m,'nesl_utility/Solver Configuration','Cfg',[100 220 40 30]);
ev_add(m,'simulink/Sources/Constant','One',[20 40 30 30],'Value','1');
ev_s2ps(m,'In',[80 45],'N*m');
ev_sl(m,'One/1','In/1');
ev_ssc(m,'In','output','Src','S');
ev_ssc(m,'Src','R','Sen','R'); ev_ssc(m,'Src','C','Ref','W');
ev_ssc(m,'Sen','C','J','I'); ev_ssc(m,'W','R','J','I'); ev_ssc(m,'W','C','Ref','W');
ev_ssc(m,'Cfg','port','Ref','W');
ev_p2s(m,'Wp',[470 60],'rad/s'); ev_p2s(m,'Tp',[270 40],'N*m');
ev_ssc(m,'W','W','Wp','input'); ev_ssc(m,'Sen','T','Tp','input');
ev_goto(m,'g1',[520 60],'w'); ev_goto(m,'g2',[320 40],'T');
ev_sl(m,'Wp/1','g1/1'); ev_sl(m,'Tp/1','g2/1');
ev_log(m,[500 200],{'w','T'});
out = sim(m);
[~,w] = ev_get(out,'w'); [~,T] = ev_get(out,'T');
srcSign = sign(w(end));
senSign = sign(T(end))*sign(w(end));
close_system(m,0);
end
