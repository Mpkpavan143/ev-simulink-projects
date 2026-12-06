function p = ev_add(mdl, lib, name, pos, varargin)
%EV_ADD Add a library block at position [x y width height] and set parameters
p = [mdl '/' name];
add_block(lib, p, 'Position', [pos(1) pos(2) pos(1)+pos(3) pos(2)+pos(4)]);
if ~isempty(varargin), set_param(p, varargin{:}); end
end
