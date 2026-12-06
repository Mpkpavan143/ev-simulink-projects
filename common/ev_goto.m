function ev_goto(mdl, name, pos, tag)
ev_add(mdl,'simulink/Signal Routing/Goto',name,[pos(1) pos(2) 55 20],'GotoTag',tag,'ShowName','off');
end
