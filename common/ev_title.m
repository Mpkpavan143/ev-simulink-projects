function ev_title(mdl, pos, txt)
%EV_TITLE Put a text note on the model canvas
try
    a = Simulink.Annotation(mdl, txt);
    a.Position = [pos(1) pos(2)];
catch
end
end
