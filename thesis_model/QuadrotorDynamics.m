% Sital Khatiwada
% Quadcopter Modeling and Simulation

clc
close all
clear all

% System Parameters
Ixx = 0.01548; %kg-m^2
Iyy = 0.01565; %kg-m^2
Izz = 0.03024; %kg-m^2
l = 0.17; % meters
J_r = 6e-5; %kg-m^2
m = 1; %kg
Kf = 3.13e-5; %N-s^2
Km = 7.5e-7; %N-m-s^2
g = 9.81; %m/s^2

% Paramter Normalization
a1 = (Iyy-Izz)/Ixx;
a2 = J_r/Ixx;
a3 = (Izz-Ixx)/Iyy;
a4 = J_r/Iyy;
a5 = (Ixx-Iyy)/Izz;

b1 = l/Ixx;
b2 = l/Iyy;
b3 = 1/Izz;

% Aerodynamic Constant Matrix for Rotor Speed to Control Input Transformation
G = [Kf Kf Kf Kf;
    0 -Kf 0 Kf;
    Kf 0 -Kf 0;
    Km -Km Km -Km]; % Gamma Matrix


%SMC Control Values
% K: Reaching Phase Gains
% C: Sliding Phase Gains
k1_z = 123.7173; % SMC Design constraint k1 > 0 123.7173

k1_phi = 20.1745; % SMC Design constraint k1 > 0 20.1745

k1_theta = 19.7145; % SMC Design constraint k1 > 0 19.7145

k1_psi = 8.5217; % SMC Design constraint k1 > 0 8.5217

c_z = 3.4678;

c_phi = 2.5823;

c_theta = 2.3369;

c_psi = 2.0841;

% Rerun optimization with new gain bounds and see if it stabalizes higher
% faults/harsh input singal changes.
%% Sliding Mode Control Simulation Results for States
close all

% Fault Levels
F1 = 0;
F2 = 0;
F3 = 0;
F4 = 0;

% Desired values, _d designates order of derivative
x_des = 10;
xd_des = 0;
y_des = 10;
yd_des = 0;
z_des = 30;
zd_des = 0; 
phi_des = 0*(pi/180);
phid_des = 0;
theta_des = 0*(pi/180);
thetad_des = 0;
psi_des = 0*(pi/180);
psid_des = 0;

% Change model name here!
sim('QuadSimTrans');
phi = phi*(180/pi);
theta = theta*(180/pi);
psi = psi*(180/pi);
phi_i = phi_i*(180/pi);
theta_i = theta_i*(180/pi);
psi_i = psi_i*(180/pi);
psi_d = psi_d*(180/pi);

% States Plot
figure;
subplot(2,3,1);
plot(time, phi,'--', 'LineWidth', 2);
hold on
plot(time, phi_i);
% hold on
% plot(time,o_phi,'g');
grid on
xlabel('Time (s)');
ylabel('Pitch Angle \phi (\circ)');
% ylim([-15 15])
% title('Quadrotor Pitch Angle \phi');
legend('System Response','Desired Response', 'Location', 'best')%,'Observer')

% figure;
subplot(2,3,2);
plot(time, theta,'--','LineWidth', 2);
hold on
plot(time, theta_i);
% hold on
% plot(time,o_theta, 'g');
grid on
xlabel('Time (s)');
ylabel('Roll Angle \theta (\circ)');
% ylim([-15 15])
% % title('Quadrotor Roll Angle');
legend('System Response','Desired Response', 'Location', 'best')%, 'Observer')

% figure;
subplot(2,3,3);
plot(time, psi,'--', 'LineWidth', 2);
hold on
plot(time, psi_i);
% hold on
% plot(time,o_psi, 'g');
grid on
xlabel('Time (s)');
ylabel('Yaw Angle \psi (\circ)');
% ylim([-15 15])
% title('Quadrotor Yaw Angle');
legend('System Response','Desired Response', 'Location', 'best')%, 'Observer')

% figure;
subplot(2,3,4);
plot(time, z, '--', 'LineWidth', 2);
hold on
plot(time, z_i);
% hold on
% plot(time,o_z, 'g');
grid on
xlabel('Time (s)');
ylabel('Altitude (m)');
% title('Quadrotor Altitude');
legend('System Response','Desired Response', 'Location', 'best')%, 'Observer')

% figure;
subplot(2,3,5);
plot(time, x, '--', 'LineWidth', 2);
hold on
plot(time, x_i);
% hold on
% plot(time,o_z, 'g');
grid on
xlabel('Time (s)');
ylabel('X-Position (m)');
% title('Quadrotor Altitude');
legend('System Response','Desired Response', 'Location', 'best')%, 'Observer')
% 
% figure;
subplot(2,3,6);
plot(time, y, '--', 'LineWidth', 2);
hold on
plot(time, y_i);
% hold on
% plot(time,o_z, 'g');
grid on
xlabel('Time (s)');
ylabel('Y-Position (m)');
% title('Quadrotor Altitude');
legend('System Response','Desired Response', 'Location', 'best')%, 'Observer')
hold off

figure;
subplot(2,2,1);
plot(time, U1c, time, U1);
grid on
xlabel('Time (s)');
ylabel('Contol Input U1')
subplot(2,2,2);
plot(time, U2c, time, U2);
grid on
xlabel('Time (s)');
ylabel('Contol Input U2')
subplot(2,2,3);
plot(time, U3c, time, U3);
grid on
xlabel('Time (s)');
ylabel('Contol Input U3')
subplot(2,2,4);
plot(time, U4c, time, U4);
grid on
xlabel('Time (s)');
ylabel('Contol Input U4')

figure;
plot3(x,y,z,'--', 'LineWidth', 2);
hold on
plot3(x_i, y_i, z_i);
grid on;
xlabel('X-Position');
ylabel('Y-Position');
zlabel('Altitude');
legend('System Response','Desired Response');
%% State Phase Plane Analysis
figure;
subplot(2,3,1)
plot(e_phi, e_phid);
xlabel('Phi Error');
ylabel('Phi Rate Error');
title('Phi Phase Plane')
hold on;
plot(e_phi(1,1),e_phid(1,1),'o','MarkerSize',10);
hold on;
plot(e_phi(length(e_phi),1),e_phid(length(e_phid),1),'*','MarkerSize',10);
grid on
% legend('Phase Trajectory','Inital State', 'Final State','Location','best');

subplot(2,3,2)
plot(e_theta, e_thetad);
xlabel('Theta Error');
ylabel('Theta Rate Error');
title('Theta Phase Plane')
hold on;
plot(e_theta(1,1),e_thetad(1,1),'o','MarkerSize',10);
hold on;
plot(e_theta(length(e_theta),1),e_thetad(length(e_thetad),1),'*','MarkerSize',10);
grid on
% legend('Phase Trajectory','Inital State', 'Final State','Location','best');

subplot(2,3,3)
plot(e_psi, e_psid);
xlabel('Psi Error');
ylabel('Psi Rate Error');
title('Psi Phase Plane')
hold on;
plot(e_psi(1,1),e_psid(1,1),'o','MarkerSize',10);
hold on;
plot(e_psi(length(e_psi),1),e_psid(length(e_psid),1),'*','MarkerSize',10);
grid on
legend('Phase Trajectory','Inital Error', 'Final Error','Location','best');

subplot(2,3,4)
plot(e_z, e_zd);
xlabel('Altitude Error');
ylabel('Altitude Rate Error');
title('Altitude Phase Plane')
hold on;
plot(e_z(1,1),e_zd(1,1),'o','MarkerSize',10);
hold on;
plot(e_z(length(e_z),1),e_zd(length(e_zd),1),'*','MarkerSize',10);
grid on
% legend('Phase Trajectory','Inital State', 'Final State','Location','best');

subplot(2,3,5)
plot(e_x, e_xd);
xlabel('X-Position Error');
ylabel('X-Position Rate Error');
title('X-Position Phase Plane')
hold on;
plot(e_x(1,1),e_xd(1,1),'o','MarkerSize',10);
hold on;
plot(e_x(length(e_x),1),e_xd(length(e_xd),1),'*','MarkerSize',10);
grid on
% legend('Phase Trajectory','Inital State', 'Final State','Location','best');

subplot(2,3,6)
plot(e_y, e_yd);
xlabel('Y-Position Error');
ylabel('Y-Position Rate Error');
title('Y-Position Phase Plane')
hold on;
plot(e_y(1,1),e_yd(1,1),'o','MarkerSize',10);
hold on;
plot(e_y(length(e_x),1),e_yd(length(e_yd),1),'*','MarkerSize',10);
grid on
% legend('Phase Trajectory','Inital State', 'Final State','Location','best');
%% 3D Phase Analysis

s_phi = (c_phi*e_phi)+e_phid;
s_theta = (c_theta*e_theta)+e_thetad;
s_psi = (c_psi*e_psi)+e_psid;
s_z = (c_z*e_z)+e_z;


figure;
plot3(e_phi, e_phid,s_phi);
xlabel('Phi Error');
ylabel('Phi Rate Error');
zlabel('Sliding Surface');
grid on
% title('Phi Phase Plane')
% hold on;
% plot(e_phi(1,1),e_phid(1,1),'o','MarkerSize',10);
% hold on;
% plot(e_phi(length(e_phi),1),e_phid(length(e_phid),1),'*','MarkerSize',10);
% grid on
% % legend('Phase Trajectory','Inital State', 'Final State','Location','best');

figure;
plot3(e_theta, e_thetad, s_theta);
xlabel('Theta Error');
ylabel('Theta Rate Error');
zlabel('Sliding Surface');
grid on
% title('Theta Phase Plane')
% hold on;
% plot(e_theta(1,1),e_thetad(1,1),'o','MarkerSize',10);
% hold on;
% plot(e_theta(length(e_theta),1),e_thetad(length(e_thetad),1),'*','MarkerSize',10);
% grid on
% legend('Phase Trajectory','Inital State', 'Final State','Location','best');

figure;
plot3(e_psi, e_psid,s_psi);
xlabel('Psi Error');
ylabel('Psi Rate Error');
zlabel('Sliding Surface');
grid on
% title('Psi Phase Plane')
% hold on;
% plot(e_psi(1,1),e_psid(1,1),'o','MarkerSize',10);
% hold on;
% plot(e_psi(length(e_psi),1),e_psid(length(e_psid),1),'*','MarkerSize',10);
% grid on
% legend('Phase Trajectory','Inital Error', 'Final Error','Location','best');

figure;
plot3(e_z, e_zd,s_z);
xlabel('Altitude Error');
ylabel('Altitude Rate Error');
zlabel('Sliding Surface');
grid on

%% Observer Phase Plane Analysis
% figure;
% subplot(2,2,1)
% plot(e_obs(:,4), e_obsd(:,4));
% xlabel('Altitude Observation Error');
% ylabel('Altitude Rate Observation Error');
% title('Altitude (z) Observation Phase Plane')
% hold on;
% plot(e_obs(1,4),e_obsd(1,4),'o','MarkerSize',10);
% hold on;
% plot(e_obs(length(e_obs),4),e_obsd(length(e_obsd),4),'*','MarkerSize',10);
% grid on
% % legend('Phase Trajectory','Inital State', 'Final State','Location','best');
% 
% subplot(2,2,2)
% plot(e_obs(:,1), e_obsd(:,1));
% xlabel('Pitch Observation Error');
% ylabel('Pitch Rate Observation Error');
% title('Pitch (\phi) Observation Phase Plane')
% hold on;
% plot(e_obs(1,1),e_obsd(1,1),'o','MarkerSize',10);
% hold on;
% plot(e_obs(length(e_obs),1),e_obsd(length(e_obsd),1),'*','MarkerSize',10);
% grid on
% % legend('Phase Trajectory','Inital State', 'Final State','Location','best');
% 
% subplot(2,2,3)
% plot(e_obs(:,2), e_obsd(:,2));
% xlabel('Roll Observation Error');
% ylabel('Roll Rate Observation Error');
% title('Roll (\theta) Observation Phase Plane')
% hold on;
% plot(e_obs(1,2),e_obsd(1,2),'o','MarkerSize',10);
% hold on;
% plot(e_obs(length(e_obs),2),e_obsd(length(e_obsd),2),'*','MarkerSize',10);
% grid on
% % legend('Phase Trajectory','Inital State', 'Final State','Location','best');
% 
% subplot(2,2,4)
% plot(e_obs(:,3), e_obsd(:,3));
% xlabel('Yaw Observation Error');
% ylabel('Yaw Rate Observation Error');
% title('Yaw (\psi) Observation Phase Plane')
% hold on;
% plot(e_obs(1,3),e_obsd(1,3),'o','MarkerSize',10);
% hold on;
% plot(e_obs(length(e_obs),3),e_obsd(length(e_obsd),3),'*','MarkerSize',10);
% grid on
% % legend('Phase Trajectory','Inital State', 'Final State','Location','best');
