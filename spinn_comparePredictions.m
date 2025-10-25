function metrics = spinn_comparePredictions()
% 一键对比：PID 基线  vs  NN v2（学生） + 2D 末端轨迹对比
% 变更要点：
%   - 速度/功率曲线：各自“裁到首次命中帧”，X 轴统一到 max(t_hit_PID, t_hit_v2)
%   - 仍保留稳健对齐：功率矩阵 T×3、自适配 + 对齐时间向量

    %% 1) 与动画脚本一致的“数据块” → params25
    L = [0.24 0.214 0.324];
    m = [3.2, 2.4, 1.6];
    dq0   = [0 0 0];
    damp  = [0.6 0.5 0.4];
    zeta  = [0.9 0.9 0.9];
    q0deg = [0 0 0];
    qTdeg = [35 40 20];
    dtheta_deg = qTdeg - q0deg;
    Pmax   = 70;                   % 总功率预算（W）
    Prated = [110 110 110];         % 三轴额定功率（W）

    params25 = zeros(1,25);
    params25(1:3)    = m;
    params25(4:6)    = dq0;
    params25(7)      = damp(1); params25(8)  = zeta(1);
    params25(9)      = damp(2); params25(10) = zeta(2);
    params25(11)     = damp(3); params25(12) = zeta(3);
    params25(13:15)  = q0deg;
    params25(16:18)  = qTdeg;
    params25(19:21)  = dtheta_deg;
    params25(22)     = Pmax;
    params25(23:25)  = Prated;

    %% 2) 统一 opts（对齐两内核）
    opts = struct('dt',0.002,'t_final',6.0,'radius',0.03, ...
                  'Kp_xy',[80 80],'Kd_xy',[14 14], ...
                  'limiter_gamma',0.5, ...
                  'tau_smooth_tau',0.01,'tau_rate_max',600, ...
                  'ddq_abs_max',600, ...
                  'w_floor',0.12,'w_cap',[0.45 0.60 0.60], ...
                  'Pmax_gate',[], 'fill_power',true,'fill_alpha',0.95,'p_boost_max',8, ...
                  'omega_eps',1e-3,'debug',false);

    %% 3) 自动定位 v2 学生模型 / HNN（缺就报错）
    model_path = first_exist({'trained_model_spinn_v2.mat', fullfile(pwd,'trained_model_spinn_v2.mat')});
    assert(~isempty(model_path), '找不到 v2 模型 trained_model_spinn_v2.mat。');

    hnn_path = '';
    try
        M = load(model_path);
        if isfield(M,'meta') && isfield(M.meta,'hnn') && isfield(M.meta.hnn,'model_path') ...
                && ~isempty(M.meta.hnn.model_path) && isfile(M.meta.hnn.model_path)
            hnn_path = M.meta.hnn.model_path;
        end
    catch, end
    if isempty(hnn_path)
        hnn_path = first_exist({'spinn_hnn_model.mat', fullfile(pwd,'spinn_hnn_model.mat')});
    end
    assert(~isempty(hnn_path), '找不到 HNN 模型 spinn_hnn_model.mat。');

    opts_v2 = opts;  opts_v2.hnn_model_path = hnn_path;  opts_v2.verbose = false;

    %% 4) 两条仿真（两个输出口径）
    [t0, log0] = spinn_mechanical_arm_pid (params25, opts);                 % PID
    [t1, log1] = spinn_mechanical_arm_nn_v2(params25, model_path, opts_v2); % v2

    %% 5) 统一字段 + 兜底功率
    t_pid=fget(log0,'t'); q_pid=fget(log0,{'q','q_history'}); dq_pid=fget(log0,{'dq','dq_history'});
    t_v2 =fget(log1,'t'); q_v2 =fget(log1,{'q','q_history'}); dq_v2 =fget(log1,{'dq','dq_history'});

    p_pid=fget(log0,{'p_abs','p'}); Psum_pid=fget(log0,{'sum_p_abs','sum_p'});
    p_v2 =fget(log1,{'p_abs','p'}); Psum_v2 =fget(log1,{'sum_p_abs','sum_p'});

    if isempty(p_pid) || isempty(Psum_pid)
        tau = fget(log0,{'tau','tau_history'}); if isempty(tau), tau=zeros(size(q_pid)); end
        p_pid = abs(dq_pid .* tau);  Psum_pid = sum(p_pid,2);
    end
    if isempty(p_v2) || isempty(Psum_v2)
        tau = fget(log1,{'tau','tau_history'}); if isempty(tau), tau=zeros(size(q_v2)); end
        p_v2  = abs(dq_v2 .* tau);  Psum_v2 = sum(p_v2,2);
    end

    % —— 功率矩阵/时间向量：转为 T×3，并与 t 对齐
    [t_pid, p_pid] = align_tp_to_Tx3(t_pid, p_pid, log0);
    [t_v2 , p_v2 ] = align_tp_to_Tx3(t_v2 , p_v2 , log1);
    [t_pid, Psum_pid] = align_psum_to_t(t_pid, Psum_pid);
    [t_v2 , Psum_v2 ] = align_psum_to_t(t_v2 , Psum_v2 );

    %% 6) 2D 末端轨迹（解析 FK，命中即截断）
    [XE_pid,YE_pid,t_pid_eff2D] = xy_traj_until_hit(q_pid, t_pid, log0, L, params25);
    [XE_v2 ,YE_v2 ,t_v2_eff2D ] = xy_traj_until_hit(q_v2,  t_v2,  log1, L, params25);

    % === 新增：命中裁剪（速度/功率页都只画到首次命中帧） ===
    i0 = min(first_hit_or_end(log0), numel(t_pid));
    i1 = min(first_hit_or_end(log1), numel(t_v2));

    t_pid_e   = t_pid(1:i0);         t_v2_e   = t_v2(1:i1);
    p_pid_e   = p_pid(1:i0,:);       p_v2_e   = p_v2(1:i1,:);
    Psum_pid_e= Psum_pid(1:i0);      Psum_v2_e= Psum_v2(1:i1);

    %% 7) 速度曲线（统一 J*dq；并与 t 对齐 → 再裁剪到命中）
    v_pid = speed_from_qdq(q_pid, dq_pid, L);
    v_v2  = fget(log1,'v'); 
    if isempty(v_v2) || numel(v_v2)~=numel(t_v2), v_v2 = speed_from_qdq(q_v2,dq_v2,L); end
    [t_pid, v_pid] = align_psum_to_t(t_pid, v_pid);
    [t_v2 , v_v2 ] = align_psum_to_t(t_v2 , v_v2 );
    v_pid_e = v_pid(1:i0);
    v_v2_e  = v_v2 (1:i1);

    % 统一 x 轴上限：两条曲线“较长的命中时间”
    Tmax = max(t_pid_e(end), t_v2_e(end));

    %% 8) 绘图
    % 8.1 2D 末端轨迹
    figure('Name','2D 末端轨迹对比','Color','w'); hold on; axis equal; grid on;
    plot(XE_pid, YE_pid, '-',  'LineWidth',1.8, 'DisplayName','PID');
    plot(XE_v2 , YE_v2 , '--', 'LineWidth',1.8, 'DisplayName','NN v2');
    qT = deg2rad(params25(16:18)); [xT,yT] = fk_end(qT, L);
    th = linspace(0,2*pi,256);
    plot(xT + opts.radius*cos(th), yT + opts.radius*sin(th), ':', 'Color',[.5 .5 .5], 'DisplayName','hit radius');
    plot(xT, yT, 'o','MarkerSize',6,'MarkerEdgeColor',[0 0.45 0.74],'LineWidth',1.5,'DisplayName','target');
    pad=0.1; xr=[XE_pid(:);XE_v2(:);xT]; yr=[YE_pid(:);YE_v2(:);yT];
    axis([min(xr)-pad, max(xr)+pad, min(yr)-pad, max(yr)+pad]);
    title(sprintf('2D 末端轨迹（PID vs NN v2） | t_{PID}=%.3f s, t_{v2}=%.3f s', t_pid_eff2D, t_v2_eff2D));
    xlabel('x / m'); ylabel('y / m'); legend('show','Location','best');

    % 8.2 速度
    figure('Name','速度对比'); hold on; grid on;
    plot(t_pid_e, v_pid_e, '-',  'LineWidth', 2, 'DisplayName','PID baseline');
    plot(t_v2_e,  v_v2_e,  '--', 'LineWidth', 2, 'DisplayName','NN v2');
    xlabel('时间 (s)'); ylabel('末端速度 ||J dq|| (m/s)'); title('速度对比（PID vs NN v2）'); legend('show');
    xlim([0, Tmax]);

    % 8.3 功率（三轴 + 总功率）
    figure('Name','功率对比');
    for ax=1:3
        subplot(4,1,ax); hold on; grid on;
        plot(t_pid_e, p_pid_e(:,ax), '-',  'LineWidth',1.4);
        plot(t_v2_e,  p_v2_e(:,ax),  '--', 'LineWidth',1.4);
        ylabel('W'); title(sprintf('轴%d功率（限幅后）',ax));
        if ax==1, legend('PID','NN v2'); end
        xlim([0, Tmax]);
    end
    subplot(4,1,4); hold on; grid on;
    plot(t_pid_e, Psum_pid_e, '-',  'LineWidth',1.6);
    plot(t_v2_e,  Psum_v2_e,  '--', 'LineWidth',1.6);
    if isfinite(Pmax), yline(Pmax,'r--'); end
    xlabel('时间 (s)'); ylabel('\Sigma|p_i| / W'); title('总功率（限幅后）'); legend('PID','NN v2');
    xlim([0, Tmax]);

    %% 9) 指标
    i0_hit = min(first_hit_or_end(log0), numel(v_pid));
    i1_hit = min(first_hit_or_end(log1), numel(v_v2));
    v0 = v_pid(i0_hit); 
    v1 = v_v2 (i1_hit);
    timesaved   = (t0 - t1)/max(t0,eps);
    speed_delta = (v0 - v1)/max(v0,1e-9);

    fprintf('PID baseline: t_hit=%.3f s, v_hit=%.3f m/s\n', t0, v0);
    fprintf('NN v2      : t_hit=%.3f s, v_hit=%.3f m/s\n', t1, v1);
    fprintf('Time saved: %.1f%%, Speed at hit ↓ %.1f%%\n', 100*timesaved, 100*speed_delta);

    metrics = struct('t_baseline',t0,'t_spinn_v2',t1,'timesaved',timesaved, ...
                     'v_baseline',v0,'v_spinn_v2',v1,'speed_reduction',speed_delta, ...
                     'Pmax',Pmax,'Prated',Prated);
end

%% ===== 辅助函数（与演示/内核口径一致 & 稳健对齐） =====
function [XE,YE,t_eff] = xy_traj_until_hit(Q, t, log, L, params25)
    if isempty(Q), XE=[]; YE=[]; t_eff=NaN; return; end
    k_end = numel(t);
    if isfield(log,'reached') && any(log.reached)
        k_end = min(k_end, find(log.reached,1,'first'));
    end
    Q = Q(1:k_end,:);  t = t(1:k_end);
    XE=zeros(k_end,1); YE=XE;
    for k=1:k_end, [XE(k),YE(k)] = fk_end(Q(k,:).', L); end
    t_eff = t(end);
end

function v = speed_from_qdq(q, dq, L)
    T=size(q,1); v=zeros(T,1);
    for k=1:T
        q1=q(k,1); q2=q(k,2); q3=q(k,3);
        J=[-L(1)*sin(q1)-L(2)*sin(q1+q2)-L(3)*sin(q1+q2+q3), -L(2)*sin(q1+q2)-L(3)*sin(q1+q2+q3), -L(3)*sin(q1+q2+q3);
            L(1)*cos(q1)+L(2)*cos(q1+q2)+L(3)*cos(q1+q2+q3),  L(2)*cos(q1+q2)+L(3)*cos(q1+q2+q3),  L(3)*cos(q1+q2+q3)];
        v(k)=norm(J*dq(k,:).');
    end
end

function [x3,y3] = fk_end(q, L)
    q1=q(1); q2=q(2); q3=q(3);
    x1=L(1)*cos(q1);            y1=L(1)*sin(q1);
    x2=x1+L(2)*cos(q1+q2);      y2=y1+L(2)*sin(q1+q2);
    x3=x2+L(3)*cos(q1+q2+q3);   y3=y2+L(3)*sin(q1+q2+q3);
end

function A = fget(S, names)
    if ischar(names)||isstring(names), names={char(names)}; end
    A=[];
    for i=1:numel(names)
        if isfield(S,names{i}) && ~isempty(S.(names{i})), A=S.(names{i}); return; end
    end
end

function p = first_exist(cands)
    p=''; for i=1:numel(cands), if ischar(cands{i}) && isfile(cands{i}), p=cands{i}; return; end, end
end

function idx = first_hit_or_end(log)
    idx = numel(fget(log,'t'));
    r = fget(log,'reached'); if ~isempty(r) && any(r), idx = find(r,1,'first'); end
end

% === 把功率矩阵自适配为 T×3 并与 t 对齐 ===
function [t_out, P3] = align_tp_to_Tx3(t_in, P_in, log)
    t_out = t_in(:);
    T = numel(t_out);
    P3 = P_in;

    if isempty(P3)
        dq  = fget(log, {'dq','dq_history'});
        tau = fget(log, {'tau','tau_history'});
        if isempty(dq) || isempty(tau)
            P3 = zeros(T,3);
        else
            R = min([size(dq,1), size(tau,1), T]);
            P3 = abs(dq(1:R,:) .* tau(1:R,:));
            t_out = t_out(1:R);
            return;
        end
    end

    [r,c] = size(P3);
    if c==3
        % ok
    elseif r==3
        P3 = P3.';  [r,c] = size(P3);
    elseif r==T && c==1
        P3 = repmat(P3,1,3);
    elseif c==T && r==1
        P3 = repmat(P3.',1,3);
    else
        P3 = zeros(T,3);
    end

    R = min(size(P3,1), T);
    P3   = P3(1:R,:);
    t_out = t_out(1:R);
end

% === 把任意“列向量”裁剪到与 t 同长（通用，速度/总功率都用它）===
function [t_out, S_out] = align_psum_to_t(t_in, S_in)
    t_out = t_in(:); S = S_in(:);
    R = min(numel(t_out), numel(S));
    t_out = t_out(1:R);
    S_out = S(1:R);
end
