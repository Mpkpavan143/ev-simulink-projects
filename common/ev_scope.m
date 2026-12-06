function ev_scope(mdl, name, pos, tags)
%EV_SCOPE Scope with one axis per cell of TAGS. A cell can itself be a cell of
%  tags, which are muxed onto the same axis.
n = numel(tags);
ev_add(mdl,'simulink/Sinks/Scope',name,[pos(1) pos(2) 45 max(40,35*n)],'NumInputPorts',num2str(n));
try
    c = get_param([mdl '/' name],'ScopeConfiguration');
    c.LayoutDimensions = [n 1];
    for k = 1:n
        c.ActiveDisplay = k; t = tags{k};
        if iscell(t), t = strjoin(t,', '); c.ShowLegend = true; end
        c.Title = t; c.ShowGrid = true;
    end
catch
end
for k = 1:n
    t = tags{k};
    y = pos(2) + 35*(k-1);
    if iscell(t)
        mx = sprintf('%s_mux%d',name,k);
        ev_add(mdl,'simulink/Signal Routing/Mux',mx,[pos(1)-50 y 5 30],'Inputs',num2str(numel(t)));
        for j = 1:numel(t)
            fn = sprintf('%s_f%d_%d',name,k,j);
            ev_from(mdl,fn,[pos(1)-140 y+(j-1)*11-6],t{j});
            ev_sl(mdl,[fn '/1'],sprintf('%s/%d',mx,j));
        end
        ev_sl(mdl,[mx '/1'],sprintf('%s/%d',name,k));
    else
        fn = sprintf('%s_f%d',name,k);
        ev_from(mdl,fn,[pos(1)-140 y+5],t);
        ev_sl(mdl,[fn '/1'],sprintf('%s/%d',name,k));
    end
end
end
