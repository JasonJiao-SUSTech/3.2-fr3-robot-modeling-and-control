% 2-DoF Manipulator Third-Order Polynomial Trajectory Planning
clear; clc; close all;

% 定义时间向量 (0 到 3 秒，取 300 个点以保证曲线平滑)
t = linspace(0, 3, 300);

% --- 关节 1 (theta 1) 的运动学方程 ---
% 角度 (rad)
theta1 = pi/6 + (pi/9).*t.^2 - (2*pi/81).*t.^3;
% 角速度 (rad/s)
d_theta1 = (2*pi/9).*t - (2*pi/27).*t.^2;
% 角加速度 (rad/s^2)
dd_theta1 = (2*pi/9) - (4*pi/27).*t;

% --- 关节 2 (theta 2) 的运动学方程 ---
% 角度 (rad)
theta2 = pi/5 + (pi/10).*t.^2 - (pi/45).*t.^3;
% 角速度 (rad/s)
d_theta2 = (pi/5).*t - (pi/15).*t.^2;
% 角加速度 (rad/s^2)
dd_theta2 = (pi/5) - (2*pi/15).*t;

% --- 绘制图像 ---
figure('Name', 'Trajectory Planning', 'Position', [100, 100, 600, 800]);

% 1. 绘制角度与时间的关系
subplot(3, 1, 1);
plot(t, theta1, 'r-', 'LineWidth', 2); hold on;
plot(t, theta2, 'b--', 'LineWidth', 2);
title('Angles vs Time (\theta)');
xlabel('Time t (s)');
ylabel('Angle (rad)');
legend('\theta_1', '\theta_2', 'Location', 'best');
grid on;

% 2. 绘制角速度与时间的关系
subplot(3, 1, 2);
plot(t, d_theta1, 'r-', 'LineWidth', 2); hold on;
plot(t, d_theta2, 'b--', 'LineWidth', 2);
title('Angular Velocities vs Time (\omega)');
xlabel('Time t (s)');
ylabel('Velocity (rad/s)');
legend('\omega_1', '\omega_2', 'Location', 'best');
grid on;

% 3. 绘制角加速度与时间的关系
subplot(3, 1, 3);
plot(t, dd_theta1, 'r-', 'LineWidth', 2); hold on;
plot(t, dd_theta2, 'b--', 'LineWidth', 2);
title('Angular Accelerations vs Time (\alpha)');
xlabel('Time t (s)');
ylabel('Acceleration (rad/s^2)');
legend('\alpha_1', '\alpha_2', 'Location', 'best');
grid on;