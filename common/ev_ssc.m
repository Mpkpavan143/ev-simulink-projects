function ev_ssc(mdl, a, pa, b, pb)
%EV_SSC Connect two physical (Simscape) ports by name
%  The request is also remembered so that EV_NETCHECK can verify the wiring.
simscape.addConnection([mdl '/' a], pa, [mdl '/' b], pb, 'autorouting', 'smart');
c = getappdata(0,'ev_conn'); if isempty(c), c = cell(0,4); end
c(end+1,:) = {a, pa, b, pb};
setappdata(0,'ev_conn',c);
end
