% Sital Khatiwada
% Quadcopter Modeling and Simulation

clc
close all
clear all

% System Parameters
Ixx = 0.01548; %kg-m^2
Iyy = 0.01548; %kg-m^2
Izz = 0.03024; %kg-m^2
l = 0.17; % meters
J_r = 6e-5; %kg-m^2
m = 0.98; %kg
Kf = 3.13e-5; %N-s^2
Km = 7.5e-7; %N-m-s^2
g = 9.81; %m/s^2

a1 = (Iyy-Izz)/Ixx;
a2 = J_r/Ixx;
a3 = (Izz-Ixx)/Iyy;
a4 = J_r/Iyy;
a5 = (Ixx-Iyy)/Izz;

b1 = l/Ixx;
b2 = l/Iyy;
b3 = 1/Izz;

% Desired values
x_des = 0;
xd_des = 0;
y_des = 0;
yd_des = 0;
z_des = 10;
zd_des = 0; 
phi_des = 0*(pi/180);
phid_des = 0;
theta_des = 0*(pi/180);
thetad_des = 0;
psi_des = 0*(pi/180);
psid_des = 0;

G = [Kf Kf Kf Kf;
    0 -Kf 0 Kf;
    Kf 0 -Kf 0;
    Km -Km Km -Km]; % Gamma Matrix 

%SMC Control Values
% K: Reaching Phase Gains
% C: Sliding Phase Gains
k1_z = 196.2554; % SMC Design constraint k1 > 0

k1_x = 29.69; % SMC Design constraint k1 > 0

k1_y = 29.69; % SMC Design constraint k1 > 0

k1_phi = 13.5668; % SMC Design constraint k1 > 0 

k1_theta = 13.5668; % SMC Design constraint k1 > 0 

k1_psi = 15.2801; % SMC Design constraint k1 > 0 

c_z = 1.9726;

c_x = 1.04;

c_y = 1.84;

c_phi = 1.7492;

c_theta = 1.2950;

c_psi = 1.2840;

% Fault Gains
F1 = 0;
F2 = 0.3;
F3 = 0;
F4 = 0.4;

% Observability Analysis
A = zeros(12);
C = 

% Sliding Mode Control Simulation Results for States
close all
%sim('NLquad');
sim('QuadFDI');
phi = phi*(180/pi);
theta = theta*(180/pi);
psi = psi*(180/pi);
phi_i = phi_i*(180/pi);
theta_i = theta_i*(180/pi);
psi_i = psi_i*(180/pi);

% % Tracking Error Calculation
% te_phi = abs((phi-phi_i)./(phi_i))*100;
% te_theta = abs((theta-theta_i)./(theta_i))*100; 
% te_psi = abs((psi-psi_i)./(psi_i))*100; 
% te_z = abs((z-z_des)./(z_des))*100; 
% 
% mean_te_phi = mean(te_phi(2:length(te_phi),:))
% mean_te_theta = mean(te_theta(2:length(te_theta),:))
% mean_te_psi = mean(te_psi(2:length(te_psi),:))
% mean_te_z = mean(te_z(140000:length(te_z),:))

% States Plot
figure;
% title('Fault System Response [Mass: 0.6kg]')
subplot(2,2,1);
p = plot(time, phi, '--', time, phi_i);
grid on
xlabel('Time (s)');
ylabel('Pitch Angle \phi (\circ)');
% title('Pitch Angle vs. Time');
legend ('System Response', 'Desired Pitch', 'Location', 'best');
p(1).LineWidth = 2;

subplot(2,2,2);
p = plot(time, theta, '--', time, theta_i);
grid on
xlabel('Time (s)');
ylabel('Roll Angle \theta (\circ)');
% title('Roll Angle vs. Time');
legend ('System Response', 'Desired Roll', 'Location', 'best');
p(1).LineWidth = 2;

subplot(2,2,3);
p = plot(time, psi, '--', time, psi_i);
grid on
xlabel('Time (s)');
ylabel('Yaw Angle \psi (\circ)');
% title('Yaw Angle vs. Time');
legend ('System Response', 'Desired Yaw', 'Location', 'best');
p(1).LineWidth = 2;

subplot(2,2,4);
p = plot(time, z, '--', time, z_i);
grid on
xlabel('Time (s)');
ylabel('Altitude (m)');
% title('Altitude vs. Time');
legend ('System Response', 'Desired Altitude', 'Location', 'best');
p(1).LineWidth = 2;

% % Psi Rate
% figure;
% plot(time, psi_rate);
% xlabel('Time (s)');
% ylabel('Yaw Angle Rate');
% grid on
% 
% % Translational States Plot
% figure;
% subplot(2,1,1);
% plot(time, x, time, x_i);
% grid on
% xlabel('Time (s)');
% ylabel('Altitude (m)');
% title('X vs. Time');
% subplot(2,1,2);
% plot(time, y, time, y_i);
% grid on
% xlabel('Time (s)');
% ylabel('Altitude (m)');
% title('Y vs. Time');
% 
% % Flight Path Plot
% figure;
% plot3(x, y, z);
% hold on
% plot3(0, 0, z_i);
% grid on;
% legend('Quadcopter Flight Path', 'Desired Flight Path');
% xlabel('X Postion (m)');
% ylabel('Y Position (m)');
% zlabel('Altitude (m)');
% xlim([-0.1 0.1]);
% ylim([-0.1 0.1]);
%% Phase Plane Analysis
figure;
plot(e_z, e_zd);
xlabel('Altitude Error');
ylabel('Altitude Rate Error');
title('Altitude Phase Plane')
hold on;
plot(e_z(1,1),e_zd(1,1),'o');
hold on;
plot(e_z(length(e_z),1),e_zd(length(e_zd),1),'*');
grid on
legend('Phase Response', 'Initial State', 'Final State');

figure;
plot(e_phi, e_phid);
xlabel('Phi Error');
ylabel('Phi Rate Error');
title('Pitch Phase Plane')
hold on;
plot(e_phi(1,1),e_phid(1,1),'o');
hold on;
plot(e_phi(length(e_phi),1),e_phid(length(e_phid),1),'*');
grid on
legend('Phase Response', 'Initial State', 'Final State');

figure;
plot(e_theta, e_thetad);
xlabel('Theta Error');
ylabel('Theta Rate Error');
title('Roll Phase Plane')
hold on;
plot(e_theta(1,1),e_thetad(1,1),'o');
hold on;
plot(e_theta(length(e_theta),1),e_thetad(length(e_thetad),1),'*');
grid on
legend('Phase Response', 'Initial State', 'Final State');

figure;
plot(e_psi, e_psid);
xlabel('Psi Error');
ylabel('Psi Rate Error');
title('Yaw Phase Plane')
hold on;
plot(e_psi(1,1),e_psid(1,1),'o');
hold on;
plot(e_psi(length(e_psi),1),e_psid(length(e_psid),1),'*');
grid on
legend('Phase Response', 'Initial State', 'Final State');
%% Relative Rotor Speed
% figure;
% plot(time, o_r);
% xlabel('Time (s)')
% ylabel('Rotor Speed (rads/s)')
% title('Relative Rotor Speed')
% grid on