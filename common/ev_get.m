function [t, y] = ev_get(out, tag)
%EV_GET Read a logged signal from the simulation output
s = out.get(['log_' tag]);
t = s.time; y = squeeze(s.signals.values);
if size(y,1) ~= numel(t), y = y.'; end
end
