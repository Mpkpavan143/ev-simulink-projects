function ev_log(mdl, pos, tags, dec)
%EV_LOG Send each Goto tag to the workspace (out.log_<tag>)
if nargin < 4, dec = 1; end
for k = 1:numel(tags)
    y = pos(2) + 32*(k-1);
    ev_from(mdl,['Lf_' tags{k}],[pos(1) y],tags{k});
    ev_add(mdl,'simulink/Sinks/To Workspace',['Log_' tags{k}],[pos(1)+90 y-2 80 24], ...
        'VariableName',['log_' tags{k}],'SaveFormat','Structure With Time', ...
        'Decimation',num2str(dec),'ShowName','off');
    ev_sl(mdl,['Lf_' tags{k} '/1'],['Log_' tags{k} '/1']);
end
end
