m=2;
%创建模型
A=[0 1
   0 0];
B=[0 ;1/m];
C=eye(2);
D = [0; 0]; % 注意：由于 C 是 2x2，D 必须是 2x1 以匹配维度
sys = ss(A, B, C, D);

% 1. 检查可控性
Qc = ctrb(A, B);
fprintf('可控性矩阵的秩为: %d\n', rank(Qc));

Q = [30 0; 
     0 10];   % 重点关注位移误差，其次是速度
R = 1;      % 较小的 R 意味着允许使用较大的控制力以换取速度

[K, S, P] = lqr(A, B, Q, R);
fprintf('计算出的 LQR 反馈增益 K 为: [%.2f, %.2f]\n', K(1), K(2));
% --- 参数设置 ---


target_pos = 10;
x_target = [target_pos; 0]; % 目标状态

% --- 初始状态误差 ---
% 如果初始位置是 5，目标是 10，那么初始误差 e0 是 -5
e0 = x0 - x_target; 

% --- 运行仿真 ---
% 注意：此时我们仿真对象是“误差 e”，而不是“状态 x”
% 方程是 de/dt = (A-BK)e
sys_error_space = ss(A - B*K, zeros(size(B)), eye(2), zeros(2,1));
[~, t, e] = lsim(sys_error_space, zeros(size(t)), t, e0);

% --- 从误差还原回状态 ---
% x = e + x_target
x_res = e + repmat(x_target', length(t), 1);

% --- 计算控制量 ---
% u = -K * e (直接对误差进行反馈)
u_eff = -K * e';
 
% --- 绘图 ---
figure;
subplot(3,1,1);
plot(t, x_res(:,1), 'b', 'LineWidth', 1.5); hold on;
yline(target_pos, 'k--', '目标线');
ylabel('实际位移 (m)'); title('基于误差建模的 LQR 控制'); grid on;

subplot(3,1,2);
plot(t, e(:,1), 'r', 'LineWidth', 1.5);
ylabel('位移误差 (m)'); grid on;

subplot(3,1,3);
plot(t, u_eff, 'g', 'LineWidth', 1.5);
ylabel('控制力 u (N)'); xlabel('时间 (s)'); grid on;