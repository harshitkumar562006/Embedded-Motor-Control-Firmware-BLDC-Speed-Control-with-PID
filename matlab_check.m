% Cross-check of the C simulation in MATLAB (Control System Toolbox). NOTE: untested script - run and verify it yourself.
R = 0.8; L = 1.2e-3; Ke = 0.05; Kt = 0.05; J = 1.5e-4; B = 1e-5; Vbus = 24;
A  = [-R/L, -Ke/L; Kt/J, -B/J];       % states: [i; w]
Bm = [Vbus/L; 0];                     % input: duty
Cm = [0, 60/(2*pi)];                  % output: speed in rpm
G  = ss(A, Bm, Cm, 0);                % duty -> rpm
C  = pid(0.002, 0.025);               % same gains as the firmware
T  = feedback(C*G, 1);
[y, t] = step(1500*T, 0.5);
plot(t, y); grid on; xlabel('Time (s)'); ylabel('Speed (rpm)');
title('Closed-loop step response, same plant and gains as the C firmware');
% Continuous-time check only: the firmware adds a 1 kHz sample, a duty limit [0,1] and a reference ramp.
