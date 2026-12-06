function ev_plot(out, tags, file, ttl, xl)
%EV_PLOT Save a stacked waveform picture of logged signals
f = figure('Visible','off','Position',[100 100 1000 190*numel(tags)]);
for k = 1:numel(tags)
    subplot(numel(tags),1,k); hold on; grid on
    g = tags{k}; if ~iscell(g), g = {g}; end
    for j = 1:numel(g)
        [t,y] = ev_get(out,g{j}); plot(t,y);
    end
    legend(g,'Interpreter','none','Location','eastoutside');
    if nargin > 4 && ~isempty(xl), xlim(xl); end
    if k == 1, title(ttl,'Interpreter','none'); end
end
xlabel('Time (s)');
exportgraphics(f,file,'Resolution',90); close(f);
end
