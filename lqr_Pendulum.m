g = 9.81;
L = 1;
A = [0 1; g/L, 0];
B = [0; -1];
C = eye(2);
D = [0; 0];

% 1. LQR 设计
Q = [100 0; 0 10]; 
R = 1;
[K, ~, ~] = lqr(A, B, Q, R);

% 2. 参数设置
t = 0:0.01:5;
theta_target = 0.4; % 目标角度 (rad)
x_target = [theta_target; 0];
x0 = [0; 0]; % 初始状态

% --- 写法一：基于调节器的误差空间法 (Regulator with Error) ---
% 这种方法不需要输入 u，而是让系统从“初始误差”自行恢复到 0
e0 = x0 - x_target; 
sys_cl1 = ss(A - B*K, zeros(size(B)), C, D); 
[~, ~, e_method1] = lsim(sys_cl1, zeros(size(t)), t, e0);
x_method1 = e_method1 + x_target'; % 还原回绝对坐标

% --- 写法二：带前馈 Nf 的闭环追踪法 (Tracking with Nf) ---
% 计算前馈增益 Nf，使得稳态时第一个输出等于参考值
% 公式: Nf = -1 / (C(1,:) * inv(A - B*K) * B)
Nf = -1 / (C(1,:) * ((A - B*K) \ B));
sys_cl2 = ss(A - B*K, B * Nf, C, D); 
u_ref = theta_target * ones(size(t)); % 参考指令
[~, ~, x_method2] = lsim(sys_cl2, u_ref, t, x0);

% --- 绘图对比 ---
figure('Color', 'w');

% 子图1：角度追踪
subplot(2,1,1);
plot(t, x_method1(:,1), 'b-', 'LineWidth', 2); hold on;
plot(t, x_method2(:,1), 'r--', 'LineWidth', 2);
yline(theta_target, 'k:', 'Target', 'LineWidth', 1.5);
ylabel('摆杆角度 \theta (rad)');
legend('方法A: 调节器(e_0)', '方法B: 前馈(N_f)', 'Location', 'best');
title('两种误差追踪写法对比'); grid on;

% 子图2：控制量对比
subplot(2,1,2);
u_eff1 = -K * e_method1';
% 方法B的控制量包含了反馈和前馈: u = -Kx + Nf*r
u_eff2 = -K * x_method2' + Nf * theta_target; 

plot(t, u_eff1, 'b-', 'LineWidth', 2); hold on;
plot(t, u_eff2, 'r--', 'LineWidth', 2);
ylabel('控制力 u (N)'); xlabel('时间 (s)');
legend('u_A = -Ke', 'u_B = -Kx + N_f r');
grid on;