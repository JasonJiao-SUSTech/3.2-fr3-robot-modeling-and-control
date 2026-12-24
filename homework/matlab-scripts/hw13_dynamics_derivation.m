%% 机器人动力学方程推导 (Homework #13)
clear; clc;

% 1. 定义符号变量 (使用 th 代表 theta，贴合物理直觉)
syms th1 th2 dth1 dth2 ddth1 ddth2 real
syms m1 m2 l g positive
syms tau1 tau2 real

% 定义状态向量
th = [th1; th2];
dth = [dth1; dth2];
ddth = [ddth1; ddth2];
tau = [tau1; tau2];

% 2. 运动学：计算各连杆质心位置
% 连杆 1 的质心位于 l/2 处
xc1 = (l/2) * cos(th1);
yc1 = (l/2) * sin(th1);

% 连杆 2 的质心位于 连杆1末端 + l/2 处
xc2 = l * cos(th1) + (l/2) * cos(th1 + th2);
yc2 = l * sin(th1) + (l/2) * sin(th1 + th2);

% 3. 速度与动能计算 (Kinetic Energy)
% 使用雅可比矩阵计算平动速度平方和，代码更简洁
Jv1 = jacobian([xc1; yc1], th);
Jv2 = jacobian([xc2; yc2], th);
v1_sq = sum((Jv1 * dth).^2);
v2_sq = sum((Jv2 * dth).^2);

% 转动惯量 (质量均匀分布的细杆)
I1 = (1/12) * m1 * l^2;
I2 = (1/12) * m2 * l^2;

% 计算总动能 = 平动能 + 转动能
K_trans = 0.5 * m1 * v1_sq + 0.5 * m2 * v2_sq;
K_rot = 0.5 * I1 * dth1^2 + 0.5 * I2 * (dth1 + dth2)^2;
K = simplify(K_trans + K_rot);

% 4. 势能计算 (Potential Energy)
P = simplify(m1 * g * yc1 + m2 * g * yc2);

% ==========================================
% 5. 提取动力学方程核心矩阵 (重点差异化区域)
% ==========================================

% [核心点 1]：利用海森矩阵 (Hessian) 极速提取惯性矩阵 D
D = simplify(hessian(K, dth));

% [核心点 2]：计算科里奥利与离心力矩阵 C (基于第一类克里斯托费尔符号)
n = 2;
C = sym(zeros(n, n));
for i = 1:n
    for j = 1:n
        for k = 1:n
            C(i,j) = C(i,j) + 0.5 * (diff(D(i,j), th(k)) + diff(D(i,k), th(j)) - diff(D(j,k), th(i))) * dth(k);
        end
    end
end
C = simplify(C);

% [核心点 3]：利用雅可比矩阵提取重力项 G
G = simplify(jacobian(P, th).');

% 6. 输出最终形式
EOM = D * ddth + C * dth + G == tau;

disp('----- 惯性矩阵 D -----');
disp(D);
disp('----- 科氏力矩阵 C -----');
disp(C);
disp('----- 重力向量 G -----');
disp(G);
disp('----- 最终动力学方程 -----');
disp(EOM);