% Sital Khatiwada
% Aerodynamic Constant Calibration

clc
close all
clear all

% Load Cell Calibraton Data
w = [0 14 64 114 214 314 414 514 764 1014]; % Weights tested in grams
w = w*0.001; % Conversion to kg
F = w*9.81; % Conversion to Force
V_w = [5.1467 5.1516 5.1699 5.1885 5.2252 5.2618 5.2984 5.3351 5.4268 5.5184]; %Voltage output of weights
% Line of Best Fit
p = polyfit(V_w, F, 1); 
p_lc = polyval(p,V_w);
% Best Fit Line: Force = 26.7512*Voltage - 137.6776 

figure;
plot(V_w, F, 'o');
grid on
hold on
plot(V_w,p_lc);
dim = [.18 .53 .3 .3];
str = 'Line of Best Fit: y = 26.7512*V - 137.6776';
annotation('textbox',dim,'String',str,'FitBoxToText','on');
xlabel('Voltage (V)');
ylabel('Force (N)');
title('10lb Load Cell Calibration Curve')

%% Aerodynamic Force Constant Calculation 
% 1 RPM = 0.104719755 rads/s
speed = 0.104719755.*[ 600.6 1097.4 1497.8 1863.4 2234.8 2592.3 2917.9 3220.8]'; % 3411.7]; %RPM Values
motor_speed = (speed).^2; % RPM Values Squared to linearize relationship
V_t = [5.1096 5.1147 5.1210 5.1286 5.1379 5.1487 5.1603 5.1727]'; % 5.1916]; % Voltage output of thrust
V_F = 26.7512.*V_t - 137.6776; % Voltage Converted to Force
V_F = V_F + 1.037820640000007;
% p_af = polyfit(speed, V_F, 1); 
% % m = p(1);
% % b = exp(p(2));
% p_afc = polyval(p_af,speed);
[fitresult, gof] = powerfit(speed, V_F); % y = a*x^b (a = 1.648e-07, b = 2)

figure;
plot(fitresult, speed,V_F, 'o');
grid on
dim = [.45 0 .3 .3];
str = 'Line of Best Fit: y = 1.648e-07(RPM)^2';
annotation('textbox',dim,'String',str,'FitBoxToText','on');
xlabel('Rotor Speed (RPM)');
ylabel('Force (N)');
title('Thruster Speed/Force Ratio (MultiStar 980kV BLDC)')
legend('Force Result','Power Fit','Location','NorthWest')





