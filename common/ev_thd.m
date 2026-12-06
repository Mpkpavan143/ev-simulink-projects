function [A1rms, thd, rmsT] = ev_thd(t, x, f0, ncyc)
%EV_THD Fundamental RMS and total harmonic distortion over the last NCYC cycles
T = ncyc/f0; N = 20000*ncyc;
ti = t(end) - T + (0:N-1)'*T/N;
xi = interp1(t, x, ti, 'linear');
X = fft(xi)/N;
A1rms = 2*abs(X(ncyc+1))/sqrt(2);
rmsT = sqrt(mean(xi.^2));
thd = 100*sqrt(max(rmsT^2 - real(X(1))^2 - A1rms^2, 0))/A1rms;
end
