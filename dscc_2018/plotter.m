% Sital Khatiwada
% Plot Editor

clc
close all
clear all

% Load variables
phi_no_pid = load('phi_no_pid.mat');
phi_pid = load('phi_pid.mat');
phi_des = load('phi_des.mat');

theta_no_pid = load('theta_no_pid.mat');
theta_pid = load('theta_pid.mat');
theta_des = load('theta_des.mat');

psi_no_pid = load('psi_no_pid.mat');
psi_pid = load('psi_pid.mat');
psi_des = load('psi_des.mat');

z_no_pid = load('z_no_pid.mat');
z_pid = load('z_pid.mat');
z_des = load('z_des.mat');

time = load('time.mat');

% Structure Setup
phi_no_pid = phi_no_pid.phi;
theta_no_pid = theta_no_pid.theta;
psi_no_pid = psi_no_pid.psi;
z_no_pid = z_no_pid.z;

phi_pid = phi_pid.phi;
theta_pid = theta_pid.theta;
psi_pid = psi_pid.psi;
z_pid = z_pid.z;

phi_des = phi_des.phi_i;
theta_des = theta_des.theta_i;
psi_des = psi_des.psi_i;
z_des = z_des.z_i;

time = time.time;

yaw_rate_nopid = diff(psi_no_pid);
yaw_rate_pid = diff(psi_pid);
%% Plots
% Pitch Angle
figure;
% subplot(2,2,1);
p1 = plot(time, phi_no_pid, '-.', time, phi_des, time, phi_pid, 'g--');
grid on
xlabel('Time (s)')
ylabel('Pitch Angle \phi (\circ)')
legend('System Response: SMC','Desired Input',...
    'System Response: SMC-PID','Location', 'best')
p1(1).LineWidth = 2;
p1(2).LineWidth = 2;
p1(3).LineWidth = 2;
% ylim([0 6])
% axes('position',[.6 .25 .25 .25])
% plot(time,phi_pid);
% ylabel('SMC-PID')
% grid on

% Roll Angle
figure;
% subplot(2,2,2)
p2 = plot(time, theta_no_pid, '-.', time, theta_des, time, theta_pid, 'g--');
grid on
xlabel('Time (s)')
ylabel('Roll Angle \theta (\circ)')
legend('System Response: SMC','Desired Input',...
    'System Response: SMC-PID','Location', 'best')
p2(1).LineWidth = 2;
p2(2).LineWidth = 2;
p2(3).LineWidth = 2;
% ylim([0 6])
% axes('position',[.6 .2 .25 .25])
% plot(time,theta_pid);
% ylabel('SMC-PID')
% grid on

% Yaw Angle
% subplot(2,2,3)
figure;
p3 = plot(time, psi_no_pid, '-.', time, psi_des, time, psi_pid, 'g--');
grid on
xlabel('Time (s)')
ylabel('Yaw Angle \psi (\circ)')
legend('System Response: SMC','Desired Input',...
    'System Response: SMC-PID','Location', 'best')
p3(1).LineWidth = 2;
p3(2).LineWidth = 2;
p3(3).LineWidth = 2;
% ylim([0 6])
% axes('position',[.25 .45 .25 .25])
% plot(time,psi_pid);
% ylabel('SMC-PID')
% grid on

% Altitude
% subplot(2,2,4)
figure;
p4 = plot(time, z_no_pid, '-.', time, z_des, time, z_pid, 'g--');
grid on
xlabel('Time (s)')
ylabel('Altitude (m)')
legend('System Response: SMC','Desired Input',...
    'System Response: SMC-PID','Location', 'SouthEast')
p4(1).LineWidth = 2;
p4(2).LineWidth = 2;
p4(3).LineWidth = 2;
% ylim([0 6])
% axes('position',[.6 .25 .25 .25])
% plot(time,z_pid);
% ylabel('SMC-PID')
% grid on