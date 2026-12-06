function ev_finish(mdl, resDir)
%EV_FINISH Save the model and a picture of its diagram
save_system(mdl);
try
    set_param(mdl,'ZoomFactor','FitSystem');
    print(['-s' mdl],'-dpng','-r90',fullfile(resDir,[mdl '_diagram.png']));
catch
end
end
