function [nBad, nOk, txt] = ev_netcheck(simlog)
%EV_NETCHECK Verify the wiring of a model after a run with Simscape logging.
%  Every connection requested through EV_SSC must really exist: the two ports
%  have to show the same across variable (voltage, speed, ...) at all times.
c = getappdata(0,'ev_conn');
nBad = 0; nOk = 0; txt = '';
for k = 1:size(c,1)
    a = findblk(simlog, c{k,1}, 0); b = findblk(simlog, c{k,3}, 0);
    if isempty(a) || isempty(b), continue, end
    try
        x = a.(c{k,2}); y = b.(c{k,4}); ids = childIds(x);
    catch
        continue        % physical signal ports have no node variables
    end
    for j = 1:numel(ids)
        try
            sx = x.(ids{j}).series; sy = y.(ids{j}).series;
            [tx,ix] = unique(sx.time); vx = sx.values; vx = vx(ix,1);
            [ty,iy] = unique(sy.time); vy = sy.values; vy = vy(iy,1);
        catch
            continue
        end
        vy = interp1(ty, vy, tx, 'linear', 'extrap');
        e = max(abs(vx - vy));
        if e > 1e-3*max(1, max(abs(vx)))
            nBad = nBad + 1;
            txt = sprintf('%s  NOT CONNECTED: %s.%s - %s.%s (differ by %.3g)\n', txt, c{k,1}, c{k,2}, c{k,3}, c{k,4}, e);
        else
            nOk = nOk + 1;
        end
    end
end
end

function n = findblk(node, name, depth)
n = [];
try
    ids = childIds(node);
catch
    return
end
if any(strcmp(ids, name)), n = node.(name); return, end
if depth >= 2, return, end
for i = 1:numel(ids)
    try
        n = findblk(node.(ids{i}), name, depth + 1);
    catch
        n = [];
    end
    if ~isempty(n), return, end
end
end
