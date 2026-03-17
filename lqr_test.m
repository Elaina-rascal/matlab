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

sys_cl=ss(A-K*B,B,C,D);
% 2. 仿真设置
t = 0:0.1:10;     % 时间向量
x0 = [5; -1];      % 初始状态：位移5，速度-1
u = zeros(size(t)); % 假设没有外部推力，看它如何回到平衡点

u_dist = zeros(size(t));
u_dist(t >= 2 & t <= 3) = 1;



% 3. 运行仿真
[y, t, x] = lsim(sys_cl, u_dist, t, x0);

% 5. 计算控制量 u = -K*x
u_eff = -K * x';

% 6. 绘图
figure;
subplot(3,1,1);
plot(t, x(:,1), 'b', 'LineWidth', 1.5);
ylabel('位移 (m)'); title('LQR 闭环控制效果'); grid on;

subplot(3,1,2);
plot(t, x(:,2), 'r', 'LineWidth', 1.5);
ylabel('速度 (m/s)'); grid on;

subplot(3,1,3);
plot(t, u_eff, 'g', 'LineWidth', 1.5);
ylabel('控制力 u (N)'); xlabel('时间 (s)'); grid on;