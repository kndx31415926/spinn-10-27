function spinn_demo_animation_NN(params25_override, opts_override, nn_conf_override)
% 3R 机械臂（NN 分配 w + 双顶帽功率限幅）— 单次演示（仅改显示层）
% 左：RViz 风格三维（竖放 XZ、圆柱连杆、目标 3D 球、三维虚线立方体网格）
% 右：三轴功率 / 总功率（2D）
% 注：仿真/数据链路保持和你工程一致（字段/列义同原脚本）。  —— 基于你的原 NN 脚本。 

%% ============= ① 数据块（与你原脚本一致） =============
L = [0.24 0.214 0.324];
m = [3.2, 2.4, 1.6];

dq0   = [0 0 0];
damp  = [0.6 0.5 0.4];
zeta  = [0.9 0.9 0.9];
q0deg = [0 0 0];
qTdeg = [35 40 20];
dtheta_deg = qTdeg - q0deg;

Pmax   = 20;                   % ← 总功率预算（W）
Prated = [110 110 110];        % 三轴额定功率（W）

% 25 维输入（22=Pmax）
params25 = zeros(1,25);
params25(1:3)    = m;
params25(4:6)    = dq0;
params25(7)      = damp(1); params25(8)  = zeta(1);
params25(9)      = damp(2); params25(10) = zeta(2);
params25(11)     = damp(3); params25(12) = zeta(3);
params25(13:15)  = q0deg;
params25(16:18)  = qTdeg;
params25(19:21)  = dtheta_deg;
params25(22)     = Pmax;       % ★ 右下虚线也用它
params25(23:25)  = Prated;

if nargin>=1 && ~isempty(params25_override)
    p = double(params25_override(:).');  assert(numel(p)==25, 'params25 必须 1x25');
    params25 = p;
end

%% ============= ② 选项（与你原脚本一致） =============
opts = struct();
opts.dt      = 0.002;  opts.t_final = 10.0;
opts.radius  = 0.03;   opts.g       = 9.81;  opts.L = L;
opts.Kp_xy = [80 80];  opts.Kd_xy = [14 14];

opts.limiter_gamma = 0.5;
opts.tau_smooth_tau = 0.01;
opts.tau_rate_max  = 600;
opts.ddq_abs_max   = 800;
opts.w_floor       = 0.12;
opts.w_cap         = [0.45 0.60 0.60];
opts.fill_power    = true;
opts.fill_alpha    = 0.95;
opts.p_boost_max   = 8;
opts.Pmax_gate     = [];

if nargin>=2 && ~isempty(opts_override)
    f = fieldnames(opts_override);
    for i=1:numel(f), opts.(f{i}) = opts_override.(f{i}); end
end

%% ============= ③ NN 配置（与你原脚本一致） =============
nn_conf = struct( ...
    'mode','auto', ...                        % 'auto'|'v2'|'v1'|'ratio'|'equal'
    'model_v2','trained_model_spinn_v2.mat', ...
    'model_v1','trained_model_spinn.mat', ...
    'hnn_model','spinn_hnn_model.mat', ...
    'w_floor', opts.w_floor);
if nargin>=3 && ~isempty(nn_conf_override)
    f = fieldnames(nn_conf_override);
    for i=1:numel(f), nn_conf.(f{i}) = nn_conf_override.(f{i}); end
end

%% ============= ④ 跑仿真（与原 NN 一致） =============
[t_hit, log] = spinn_mechanical_arm_nn(params25, opts, nn_conf); %#ok<NASGU>

%% ============= ⑤ 提取/截断（与你原脚本一致） =============
t  = fget(log,'t');
Q  = fget(log,{'q','q_history'});
DQ = fget(log,{'dq','dq_history'});
P3 = fget(log,{'p','p_abs'});
PS = fget(log,{'sum_p','sum_p_abs'});

k_end = numel(t);
if isfield(log,'reached') && any(log.reached)
    k_end = min(k_end, find(log.reached,1,'first'));
elseif exist('t_hit','var') && isfinite(t_hit)
    k_hit = find(t<=t_hit,1,'last'); if ~isempty(k_hit), k_end = min(k_end, k_hit); end
end
t  = t(1:k_end); Q = Q(1:k_end,:); DQ = DQ(1:k_end,:);
if ~isempty(P3), P3 = P3(1:k_end,:); end
if ~isempty(PS), PS = PS(1:k_end,:); end

% 回退功率
if isempty(P3) || isempty(PS)
    TAU = fget(log,{'tau','tau_history'}); if isempty(TAU), TAU=zeros(size(Q)); end
    TAU = TAU(1:k_end,:);
    P3  = abs(DQ .* TAU);
    PS  = sum(P3,2);
end

%% ============= ⑥ 目标点 + 末端轨迹（解析 FK，与内核一致） =============
qT = deg2rad(params25(16:18));
[xT2d, yT2d] = fk_end(qT, L);
XE2d = zeros(k_end,1); YE2d = XE2d;
for k=1:k_end, [XE2d(k),YE2d(k)] = fk_end(Q(k,:).', L); end

% —— 仅用于“显示映射”：(x,y) → (X,Y,Z) = (x, 0, y)（竖放 XZ）
[XE, YE, ZE] = xy2xz(XE2d, YE2d);
[Xt, Yt, Zt] = xy2xz(xT2d, yT2d);

%% ============= ⑦ 可视化（RViz 风格 3D + 2D 功率） =============
% 显示参数（按你给的数值）
cfg.scale         = 1.14;
cfg.margin_ratio  = 0.08;
cfg.grid_step     = 0.10;
cfg.camva_deg     = 10;

Pmax_show = params25(22);
fig = figure('Color','w','Position',[40 40 1320 660]); set(fig,'Renderer','opengl');

% 中文字体兜底，防乱码
cjk = pickCJKFont(); set(fig,'DefaultAxesFontName',cjk,'DefaultTextFontName',cjk);

use_tiled = ~isempty(which('tiledlayout'));
if use_tiled
    tl = tiledlayout(fig, 2, 3, 'TileSpacing','compact', 'Padding','compact');
    ax1 = nexttile(tl, [2 2]); hold(ax1,'on');
else
    ax1 = subplot(1,3,1); hold(ax1,'on');
end

% ---- 左：RViz 3D ----
axis(ax1,'equal'); axis(ax1,'vis3d');
set(ax1,'Projection','perspective'); view(ax1, [-48 28]);
set(ax1,'Box','off'); grid(ax1,'off');
xlabel(ax1,'x / m','Interpreter','tex'); ylabel(ax1,'y / m','Interpreter','tex'); zlabel(ax1,'z (up)','Interpreter','tex');

% 自动计算立方体空间 + 留白
pad = 0.10;  x_all=[XE;Xt];  z_all=[ZE;Zt];
cx = (min(x_all)+max(x_all))/2;  cz = (min(z_all)+max(z_all))/2;
half2D   = max(max(x_all)-min(x_all), max(z_all)-min(z_all))/2 + pad;
baseHalf = max(half2D, 0.35*sum(L));
half     = baseHalf * cfg.scale;     marg = cfg.margin_ratio * half;

% 三维虚线正方体网格（六面）
rviz_cube_grid(ax1, [cx 0 cz], half, cfg.grid_step, [0.86 0.86 0.86]);

% 世界坐标轴 + 重力方向（-Z）
rviz_world_axes(ax1, [0 0 0], 0.16);
quiver3(ax1,0,0,0, 0,0,-0.12,'AutoScale','off','MaxHeadSize',0.8,'Color',[0.45 0.6 0.95],'LineStyle','--');

% 末端轨迹（按速度着色）
v = [sqrt(diff(XE2d).^2 + diff(YE2d).^2)./max(diff(t),eps); 0];
line3_color_by(ax1, XE, YE, ZE, v, 2.2);

% 机械臂末帧（圆柱连杆 + 关节球）
rviz_draw_arm_cyl(ax1, Q(end,:).', L, 0.010, 0.016, [0.12 0.12 0.12]);

% 目标 3D 球
rviz_target_sphere(ax1, [Xt Yt Zt], opts.radius, [0.2 0.5 1.0], 0.15);

% 视域 + 相机
axis(ax1, [cx-half-marg, cx+half+marg, -half-marg, half+marg, cz-half-marg, cz+half+marg]);
try, camva(ax1, cfg.camva_deg); end
title(ax1, sprintf('PID 控制 | t=%.3f s | reached=%d', t(end), isfield(log,'reached') && any(log.reached)), 'Interpreter','tex');

rviz_set_lighting(ax1);
try, hrot = rotate3d(fig); hrot.Enable='on'; setAllowAxesRotate(hrot, ax1, true); catch, rotate3d(ax1,'on'); end

% ---- 右上：三轴功率（2D）----
if use_tiled, ax2 = nexttile(tl, 3); else, ax2 = subplot(2,3,2); end
hold(ax2,'on'); grid(ax2,'on'); set(ax2,'Projection','orthographic'); view(ax2, 2);
plot(ax2, t, P3(:,1),'LineWidth',1.4); plot(ax2, t, P3(:,2),'LineWidth',1.4); plot(ax2, t, P3(:,3),'LineWidth',1.4);
legend(ax2,'P_1','P_2','P_3','Location','northeast'); title(ax2,'三轴功率（限幅后）','Interpreter','tex');
xlabel(ax2,'t / s','Interpreter','tex'); ylabel(ax2,'|p_i| / W','Interpreter','tex'); xlim(ax2,[0 t(end)]);

% ---- 右下：总功率（2D）----
if use_tiled, ax3 = nexttile(tl, 6); else, ax3 = subplot(2,3,5); end
hold(ax3,'on'); grid(ax3,'on'); set(ax3,'Projection','orthographic'); view(ax3, 2);
plot(ax3, t, PS,'LineWidth',1.9);

% —— Pmax 虚线 + 文字（跨版本安全）
xlim(ax3,[0 t(end)]);               % 先锁定 x 轴，便于定位文字
yline(ax3, Pmax_show,'r--');        % 只画线，不给 Label
xr = xlim(ax3);
text(ax3, xr(2), Pmax_show, '  P_{max}', ...
     'Interpreter','tex', 'Color',[0.85 0.10 0.10], ...
     'HorizontalAlignment','left', 'VerticalAlignment','bottom');

title(ax3,'总功率（限幅后）');
xlabel(ax3,'t / s');
ylabel(ax3,'\Sigma |p_i| / W');

try, setAllowAxesRotate(hrot, ax2, false); setAllowAxesRotate(hrot, ax3, false); catch, rotate3d(ax2,'off'); rotate3d(ax3,'off'); end

% 角标信息（若字段存在）
w_last  = lastrow(fget(log,{'w','w_history'}), [NaN NaN NaN]);
sat_tot = lasts(fget(log,'sat_total'), NaN);
sat_ax  = lastrow(fget(log,'sat_axis'), [NaN NaN NaN]);
if all(isfinite([sat_tot sat_ax]))
    text(ax1, Xt, Yt, Zt, sprintf('  sat_total=%.1f%% | sat_axis=[%.1f %.1f %.1f]%% | w=[%.2f %.2f %.2f] | P_{max}=%.0f W', ...
        100*sat_tot,100*sat_ax(1),100*sat_ax(2),100*sat_ax(3), w_last(1),w_last(2),w_last(3), Pmax_show), ...
        'Color',[0.25 0.25 0.25], 'FontSize',9, 'Interpreter','tex', 'FontName',cjk);
end
end

%% ============ 工具（与 MA 版一致，仅用于显示） ============
function [X,Y,Z] = xy2xz(x, y), X=x; Y=zeros(size(x)); Z=y; end

function rviz_world_axes(ax, origin, len)
o = origin(:).';
quiver3(ax,o(1),o(2),o(3), len,0,0,'AutoScale','off','MaxHeadSize',0.8,'Color',[0.85 0.1 0.1]);
quiver3(ax,o(1),o(2),o(3), 0,len,0,'AutoScale','off','MaxHeadSize',0.8,'Color',[0.1 0.7 0.1]);
quiver3(ax,o(1),o(2),o(3), 0,0,len,'AutoScale','off','MaxHeadSize',0.8,'Color',[0.1 0.4 0.9]);
end

function rviz_set_lighting(ax)
axes(ax); camlight(ax,'headlight'); lighting(ax,'gouraud'); material(ax,'dull');
end

function line3_color_by(ax, x, y, z, c, lw)
if nargin<6, lw=2.0; end
C = [c c]; X = [x x]; Y = [y y]; Z = [z z];
surface(ax, X, Y, Z, C, 'EdgeColor','interp','FaceColor','none','LineWidth',lw);
try colormap(ax, turbo); catch, colormap(ax, parula); end
end

function rviz_draw_arm_cyl(ax, q, L, link_r, joint_r, color)
if nargin<6, color=[0.12 0.12 0.12]; end
if nargin<5, joint_r = 0.016; end
if nargin<4, link_r  = 0.010; end
q1=q(1); q2=q(2); q3=q(3);
x0=0; y0=0;
x1=L(1)*cos(q1);            y1=L(1)*sin(q1);
x2=x1+L(2)*cos(q1+q2);      y2=y1+L(2)*sin(q1+q2);
x3=x2+L(3)*cos(q1+q2+q3);   y3=y2+L(3)*sin(q1+q2+q3);
[p0x,p0y,p0z] = xy2xz(x0,y0);
[p1x,p1y,p1z] = xy2xz(x1,y1);
[p2x,p2y,p2z] = xy2xz(x2,y2);
[p3x,p3y,p3z] = xy2xz(x3,y3);
rviz_cylinder_between(ax, [p0x p0y p0z], [p1x p1y p1z], link_r, color);
rviz_cylinder_between(ax, [p1x p1y p1z], [p2x p2y p2z], link_r, color);
rviz_cylinder_between(ax, [p2x p2y p2z], [p3x p3y p3z], link_r, color);
rviz_joint_sphere(ax, [p0x p0y p0z], joint_r, [0.05 0.05 0.05]);
rviz_joint_sphere(ax, [p1x p1y p1z], joint_r, [0.05 0.05 0.05]);
rviz_joint_sphere(ax, [p2x p2y p2z], joint_r, [0.05 0.05 0.05]);
rviz_joint_sphere(ax, [p3x p3y p3z], joint_r*1.1, [0.07 0.07 0.07]);
end

function rviz_cylinder_between(ax, p0, p1, r, color)
if nargin<5, color=[0.2 0.2 0.2]; end
v = p1 - p0; len = norm(v); if len < eps, return; end
[XC, YC, ZC] = cylinder(r, 28);  ZC = ZC * len;
zhat=[0 0 1]; vhat=v/len; axis_rot=cross(zhat,vhat); s=norm(axis_rot); c=dot(zhat,vhat);
if s < 1e-12, R = eye(3)*sign(c);
else
    axis_rot=axis_rot/s;
    K=[0 -axis_rot(3) axis_rot(2); axis_rot(3) 0 -axis_rot(1); -axis_rot(2) axis_rot(1) 0];
    R=eye(3)+K*s+K*K*((1-c));
end
P=[XC(:) YC(:) ZC(:)]*R.'; XR=reshape(P(:,1),size(XC))+p0(1); YR=reshape(P(:,2),size(YC))+p0(2); ZR=reshape(P(:,3),size(ZC))+p0(3);
surf(ax, XR, YR, ZR, 'FaceColor', color, 'EdgeColor','none', 'FaceLighting','gouraud');
end

function rviz_joint_sphere(ax, c, r, color)
if nargin<4, color=[0.08 0.08 0.08]; end
[XS, YS, ZS] = sphere(24);
surf(ax, r*XS + c(1), r*YS + c(2), r*ZS + c(3), 'FaceColor', color, 'EdgeColor','none', 'FaceLighting','gouraud');
end

function rviz_target_sphere(ax, p, r, color, alpha)
if nargin<5, color=[0.2 0.5 1.0]; end
if nargin<6, alpha=0.15; end
[XS,YS,ZS] = sphere(36);
surf(ax, r*XS + p(1), r*YS + p(2), r*ZS + p(3), ...
    'FaceColor', color, 'FaceAlpha', alpha, 'EdgeColor','none');
plot3(ax, p(1),p(2),p(3), 'o', 'MarkerFaceColor',[1 1 1], 'MarkerEdgeColor',[0 0.45 0.74], 'MarkerSize',6, 'LineWidth',1.2);
end

function rviz_cube_grid(ax, center, half, step, col)
if nargin<5, col=[0.86 0.86 0.86]; end
c = center(:).'; cx=c(1); cy=c(2); cz=c(3);
xs = (cx-half):step:(cx+half); ys = (cy-half):step:(cy+half); zs = (cz-half):step:(cz+half);
for z = [cz-half, cz+half]
    for y = ys, plot3(ax,[cx-half cx+half],[y y],[z z],':','Color',col); end
    for x = xs, plot3(ax,[x x],[cy-half cy+half],[z z],':','Color',col); end
end
for y = [cy-half, cy+half]
    for z = zs, plot3(ax,[cx-half cx+half],[y y],[z z],':','Color',col); end
    for x = xs, plot3(ax,[x x],[y y],[cz-half cz+half],':','Color',col); end
end
for x = [cx-half, cx+half]
    for z = zs, plot3(ax,[x x],[cy-half cy+half],[z z],':','Color',col); end
    for y = ys, plot3(ax,[x x],[y y],[cz-half cz+half],':','Color',col); end
end
end

function fn = pickCJKFont()
cands = {'Microsoft YaHei UI','Microsoft YaHei','SimHei','PingFang SC','Heiti SC','Noto Sans CJK SC','Noto Sans SC','WenQuanYi Zen Hei','Arial Unicode MS'};
try, avail = listfonts; catch, avail = {}; end
fn=''; for i=1:numel(cands), if any(strcmpi(avail, cands{i})), fn=cands{i}; break; end, end
if isempty(fn), fn=get(groot,'defaultAxesFontName'); end
end

%% ============ 共用日志/FK 工具（与你原脚本一致接口） ============
function A = fget(S, names)
if ischar(names) || isstring(names), names={char(names)}; end
A=[]; for i=1:numel(names)
    if isfield(S, names{i}) && ~isempty(S.(names{i})), A=S.(names{i}); return; end
end
end
function v = lasts(vAll, def), if isempty(vAll), v=def; else, v=vAll(end); end, end
function r = lastrow(M, def),  if isempty(M), r=def; else, r=M(end,:); end, end

function [x3,y3] = fk_end(q, L)
q1=q(1); q2=q(2); q3=q(3);
x1=L(1)*cos(q1);            y1=L(1)*sin(q1);
x2=x1+L(2)*cos(q1+q2);      y2=y1+L(2)*sin(q1+q2);
x3=x2+L(3)*cos(q1+q2+q3);   y3=y2+L(3)*sin(q1+q2+q3);
end
