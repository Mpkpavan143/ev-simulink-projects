function s = ev_wirecheck(mdl, Tc)
%EV_WIRECHECK Short logged run (0..Tc) that verifies every connection of a model
old = get_param(mdl,'SimscapeLogType');
set_param(mdl,'SimscapeLogType','all','SimscapeLogName','simlog');
o = sim(mdl,'StopTime',num2str(Tc,10));
[nbad, nok, txt] = ev_netcheck(o.simlog);
set_param(mdl,'SimscapeLogType',old);
fprintf('wiring check %s: %d connections confirmed, %d missing\n%s', mdl, nok, nbad, txt);
if nbad > 0, error('ev:wiring','%s',txt); end
s = sprintf(' | wiring check %d/%d', nok, nok+nbad);
end
