function ev_vars(mdl, s)
%EV_VARS Store parameters in the model workspace (they are saved in the .slx)
w = get_param(mdl,'ModelWorkspace');
f = fieldnames(s);
for k = 1:numel(f), assignin(w, f{k}, s.(f{k})); end
end
