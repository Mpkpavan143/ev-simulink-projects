function ok = ev_run(name, fcn, logFile)
%EV_RUN Run one build/test step and record success or the error in LOGFILE
t0 = tic; ok = true;
try
    msg = fcn();
    line = sprintf('OK   | %s | %.0f s | %s', name, toc(t0), msg);
catch e
    ok = false;
    r = getReport(e,'extended','hyperlinks','off');
    line = sprintf('FAIL | %s | %.0f s\n%s\n', name, toc(t0), r);
end
fid = fopen(logFile,'a'); fprintf(fid,'%s\n',line); fclose(fid);
disp(line)
end
