% plot_switching.m
% When does each part of the NF+radar+twin+cal system switch?
% Runs one world of scenario C (GE packet loss, radar outage 25-40 s, 60 deg
% fault on element 11 of car 3 at 30 s) with the v5 settings (h0 = 0.3 s,
% uncertainty-aware spacing) and plots, for the car whose antenna breaks:
%
%   switching_timeline.png  whole run: V2X messages received/lost, radar on/out,
%                           NF fixes used/rejected, radar-aided calibration steps,
%                           antenna masking, which sensors feed the gap
%                           (radar+NF / radar only / NF only / nothing), the
%                           controller mode (CACC / dCACC / ACC), and the filter
%                           std, spacing margin and real gap error
%   switching_zoom.png      (a) message loss with radar -> dCACC, (b) message loss
%                           without radar -> ACC (both via the 0.5 s timeout),
%                           (c) the twin's health check catching the fault
%
% Two independent questions:
%   sensing  - where does the gap measurement come from?  radar, NF, both, or nothing
%   control  - what does the controller do with it?       CACC, dCACC or ACC
%
% Needs: platoon_config, platoon_sim and everything platoon_sim needs.
% Runtime: well under a minute per run (it tries up to 15 seeds to find
% one in which car 3 shows all three controller modes).
clear; clc; close all;

cfg = platoon_config();
cfg.h             = 0.3;
cfg.radar.bias    = 0.03;      cfg.odo_bias = 0.002;
cfg.nf.sig_cal    = 3*pi/180;  cfg.nf.drift_deg = 0.01;
cfg.crn           = true;      cfg.fus.q_odo = 0.008;
cfg.adapt.kappa   = 3;         cfg.adapt.h_fb = 0.8;
cfg.loss.type     = 'ge';      cfg.radar.outage = [25 40];
cfg.nf.fault      = [30 3 11 60];
scheme = 'nf_radar_twin_cal';
j  = cfg.nf.fault(2) - 1;      % follower row of the faulty car (row j = vehicle j+1)
to = cfg.radar.outage; tf = cfg.nf.fault(1);

% first seed in which this car uses all three controller modes
seed = 15;
for s = 1:15
  o = platoon_sim(cfg, scheme, s);
  if any(o.mode(j,:) == 1) && any(o.mode(j,:) == 2), seed = s; break; end
end
fprintf('plot_switching: seed %d\n', seed);

t  = o.t; dt = t(2) - t(1);
md = double(o.mode(j,:)); rx = o.rx(j,:); nfu = o.nf_fix(j,:); cal = o.cal_step(j,:);
hq = o.health(j,:); sg = o.sig_gap(j,:); mg = o.margin(j,:); er = abs(o.est_err(j,:));

% which sensors feed the gap right now (NF counts if a fix was used in the last 0.15 s)
radar_on = ~(t >= to(1) & t < to(2));
nf_on = false(size(t)); last = -Inf;
for k = 1:numel(t)
  if nfu(k) == 1, last = t(k); end
  nf_on(k) = t(k) - last <= 0.15;
end
src = 3*ones(size(t));                       % 0 radar+NF, 1 radar only, 2 NF only, 3 nothing
src(radar_on & nf_on) = 0; src(radar_on & ~nf_on) = 1; src(~radar_on & nf_on) = 2;

% age of the newest predecessor message the controller holds
age = nan(size(t)); last = -Inf;
for k = 1:numel(t)
  if rx(k) == 1, last = t(k) - cfg.lat_c; end
  age(k) = t(k) - last;
end
m_dof = cfg.nf.Ka - 1;                        % differential phases per packet
thr = 2*gammaincinv(1 - 1e-4, (m_dof - 2)/2)/(m_dof - 2);   % alarm level per dof

C_MODE = [0.039 0.675 0.137; 0.984 0.702 0.082; 0.863 0.235 0.239];  % CACC dCACC ACC
N_MODE = {'CACC', 'dCACC', 'ACC'};
C_SRC  = [0.145 0.490 0.878; 0 0.722 0.580; 0.416 0.298 0.886; 0.612 0.612 0.612];
N_SRC  = {'radar + NF', 'radar only', 'NF only', 'nothing (prediction)'};
BLUE = [0.145 0.490 0.878]; ORANGE = [0.957 0.447 0.188]; AQUA = [0 0.722 0.580];
VIOLET = [0.416 0.298 0.886]; RED = [0.863 0.235 0.239]; GREY = [0.612 0.612 0.612];

%% ===================== Figure 1: whole run =====================
f1 = figure('Color', 'w', 'Position', [40 40 1150 950]);
L = 0.13; W = 0.70;
a0 = axes('Position', [L 0.86 W 0.10]);
a1 = axes('Position', [L 0.50 W 0.33]);
as = axes('Position', [L 0.43 W 0.045]);
a2 = axes('Position', [L 0.36 W 0.045]);
a3 = axes('Position', [L 0.07 W 0.25]);

axes(a0); plot(t, o.v(1,:), 'k', 'LineWidth', 1.6); ylabel({'leader', 'speed [m/s]'});
title(sprintf(['Scheme NF+radar+twin+cal: when does each part switch?  Scenario C, car %d ' ...
      '(antenna breaks at %g s), h_0 = %.1f s, run %d'], cfg.nf.fault(2), tf, cfg.h, seed), 'FontWeight', 'normal');

axes(a1); hold on;
yM = 5; yR = 4; yN = 3; yC = 2; yT = 1;
kr = find(rx == 1); kl = find(rx == 0);
plot([t(kr); t(kr)], [yM-0.3; yM+0.3]*ones(1,numel(kr)), 'Color', GREY, 'LineWidth', 0.5);
plot([t(kl); t(kl)], [yM-0.38; yM+0.38]*ones(1,numel(kl)), 'Color', RED, 'LineWidth', 1.3);
rectangle('Position', [0 yR-0.25 to(1) 0.5], 'FaceColor', AQUA, 'EdgeColor', 'none');
rectangle('Position', [to(1) yR-0.25 to(2)-to(1) 0.5], 'FaceColor', 'w', 'EdgeColor', RED, 'LineWidth', 1.2);
text(to(1)/2, yR, 'radar working', 'Color', 'w', 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
text(mean(to), yR, sprintf('radar out (%g-%g s)', to), 'Color', RED, 'HorizontalAlignment', 'center');
ku = find(nfu == 1); kj = find(nfu == 0);
plot([t(ku); t(ku)], [yN-0.3; yN+0.3]*ones(1,numel(ku)), 'Color', BLUE, 'LineWidth', 0.5);
plot(t(kj), yN*ones(size(kj)), 'x', 'Color', RED, 'MarkerSize', 10, 'LineWidth', 2.2);
text(cfg.fus.t_nf/2, yN, {'warm-up', '(no NF yet)'}, 'FontSize', 7, 'Color', [0.4 0.4 0.4], 'HorizontalAlignment', 'center');
kc = find(cal);
plot([t(kc); t(kc)], [yC-0.3; yC+0.3]*ones(1,numel(kc)), 'Color', VIOLET, 'LineWidth', 0.5);
d = o.detect{j};
if ~isempty(d)
  d = d(d(:,1) >= tf, :);
  if ~isempty(d)
    plot(d(1,1), yT, 'p', 'MarkerSize', 16, 'MarkerFaceColor', RED, 'MarkerEdgeColor', 'k');
    text(d(1,1) - 0.6, yT, sprintf('fault at %.2f s, %d fixes rejected, element masked at %.2f s  ', ...
         tf, numel(kj), d(1,1)), 'HorizontalAlignment', 'right', 'FontSize', 8);
  end
end
set(a1, 'YTick', [yT yC yN yR yM], 'YTickLabel', {'Twin: antenna off', 'Radar calibrates array', ...
    'NF fix used', 'Radar', 'V2X message (10 Hz)'}, 'XTickLabel', []);
ylim([0.3 5.7]);
h = gobjects(1,5);
h(1) = plot(NaN, NaN, '-', 'Color', GREY, 'LineWidth', 1.5);  h(2) = plot(NaN, NaN, '-', 'Color', RED, 'LineWidth', 2);
h(3) = plot(NaN, NaN, '-', 'Color', BLUE, 'LineWidth', 1.5);  h(4) = plot(NaN, NaN, 'x', 'Color', RED, 'LineWidth', 2);
h(5) = plot(NaN, NaN, '-', 'Color', VIOLET, 'LineWidth', 1.5);
legend(h, {'message received', 'message lost', 'NF fix used', 'NF fix rejected by twin', 'calibration step'}, ...
       'Orientation', 'horizontal', 'Location', 'northoutside', 'Box', 'off', 'FontSize', 7.5);

axes(as); hold on; band(t, src, C_SRC, 0, t(end));
set(as, 'YTick', 0.5, 'YTickLabel', {'gap measured by'}, 'XTickLabel', []); ylim([0 1]);
hs = gobjects(1,4); for q = 1:4, hs(q) = patch(NaN, NaN, C_SRC(q,:), 'EdgeColor', 'none'); end
legend(hs, N_SRC, 'Location', 'eastoutside', 'Box', 'off', 'FontSize', 7.5);

axes(a2); hold on; band(t, md, C_MODE, 0, t(end));
set(a2, 'YTick', 0.5, 'YTickLabel', {'controller mode'}, 'XTickLabel', []); ylim([0 1]);
hm = gobjects(1,3); for q = 1:3, hm(q) = patch(NaN, NaN, C_MODE(q,:), 'EdgeColor', 'none'); end
legend(hm, N_MODE, 'Location', 'eastoutside', 'Box', 'off', 'FontSize', 7.5);

axes(a3);
semilogy(t, sg, 'Color', BLUE, 'LineWidth', 1.4); hold on;
semilogy(t, max(mg, 1e-3), 'Color', ORANGE, 'LineWidth', 1.6);
semilogy(t, max(er, 1e-4), 'Color', AQUA, 'LineWidth', 0.8);
ylim([1e-3 5]); xlabel('time [s]'); ylabel('metres (log)');
legend({'filter gap std \sigma', 'spacing margin m(t)', '|belief - truth|'}, 'Orientation', 'horizontal', ...
       'Location', 'northwest', 'Box', 'off', 'FontSize', 7.5);

for ax = [a0 a1 as a2 a3]
  axes(ax); xlim([0 t(end)]); yl = ylim; hold on;
  patch([to(1) to(2) to(2) to(1)], [yl(1) yl(1) yl(2) yl(2)], 'k', 'FaceAlpha', 0.05, ...
        'EdgeColor', 'none', 'HandleVisibility', 'off');
  plot([tf tf], yl, ':', 'Color', RED, 'HandleVisibility', 'off'); ylim(yl);
  set(ax, 'Box', 'off', 'XGrid', 'on');
end
print(f1, 'switching_timeline.png', '-dpng', '-r160');

%% ===================== Figure 2: zooms =====================
f2 = figure('Color', 'w', 'Position', [60 60 1250 480]);
zoom_mode(md, 1, t, age, rx, cfg, C_MODE, N_MODE, GREY, RED, BLUE, [0.06 0.28 0.25 0.62], [0.06 0.12 0.25 0.11], ...
          '(a) messages lost, radar working: age > 0.5 s \rightarrow dCACC');
zoom_mode(md, 2, t, age, rx, cfg, C_MODE, N_MODE, GREY, RED, BLUE, [0.38 0.28 0.25 0.62], [0.38 0.12 0.25 0.11], ...
          '(b) messages lost, no radar: age > 0.5 s \rightarrow ACC');
axes('Position', [0.72 0.12 0.26 0.78]); hold on;
w = t >= tf - 0.5 & t <= tf + 0.95 & ~isnan(hq);
tt = t(w); vv = hq(w);
for q = 1:numel(tt)
  if vv(q) > thr, c = RED; else, c = BLUE; end
  plot([tt(q) tt(q)], [0.3 vv(q)], 'Color', c, 'LineWidth', 4);
end
plot([tf - 0.5, tf + 0.95], [thr thr], 'k--');
text(tf + 0.25, thr*1.8, sprintf('alarm level (\\chi^2/dof = %.2f)', thr), 'FontSize', 8);
plot([tf tf], [0.3 1e6], ':', 'Color', RED);
set(gca, 'YScale', 'log'); ylim([0.3 1e6]); xlim([tf - 0.5, tf + 0.95]); grid on;
xlabel('time [s]'); ylabel('fit quality \chi^2/dof (log)');
title('(c) twin health check, one bar per packet', 'FontWeight', 'normal');
text(tf + 0.2, 3e4, {'red: fix rejected', 'after 3 failures: leave-one-out,', 'faulty element masked'}, 'FontSize', 8);
print(f2, 'switching_zoom.png', '-dpng', '-r160');

%% ---------------- local functions ----------------
function band(t, cat, C, t0, t1)
  % coloured strip, one rectangle per run of equal category
  idx = find(t >= t0 & t <= t1); c = cat(idx); dt = t(2) - t(1);
  br = [1, find(diff(c) ~= 0) + 1, numel(c) + 1];
  for b = 1:numel(br) - 1
    k1 = idx(br(b)); k2 = idx(br(b+1) - 1);
    rectangle('Position', [t(k1) 0 t(k2) - t(k1) + dt 1], 'FaceColor', C(c(br(b)) + 1, :), 'EdgeColor', 'none');
  end
  xlim([t0 t1]);
end

function zoom_mode(md, which, t, age, rx, cfg, C_MODE, N_MODE, GREY, RED, BLUE, pos_top, pos_bot, ttl)
  % zoom on the first episode of mode 'which' (1 dCACC, 2 ACC)
  k1 = find(md == which, 1);
  if isempty(k1)
    axes('Position', pos_top); axis off; text(0.5, 0.5, sprintf('no %s episode in this run', N_MODE{which+1}), ...
         'HorizontalAlignment', 'center'); return;
  end
  k2 = k1 + find(md(k1:end) ~= which, 1) - 2; if isempty(k2), k2 = numel(t); end
  t0 = t(k1) - 0.6; t1 = t(k2) + 0.6;
  w = t >= t0 & t <= t1;
  axes('Position', pos_top); hold on;
  plot(t(w), age(w), 'Color', BLUE, 'LineWidth', 1.6);
  plot([t0 t1], cfg.ff_timeout*[1 1], 'k--');
  text(t0 + 0.03*(t1 - t0), cfg.ff_timeout + 0.04, sprintf('%.1f s timeout', cfg.ff_timeout), 'FontSize', 8);
  kk = find(w & rx == 0); plot(t(kk), -0.06*ones(size(kk)), '|', 'Color', RED, 'MarkerSize', 10, 'LineWidth', 2);
  kk = find(w & rx == 1); plot(t(kk), -0.06*ones(size(kk)), '|', 'Color', GREY, 'MarkerSize', 7);
  xlim([t0 t1]); ylim([-0.12, max(0.9, max(age(w)) + 0.1)]); grid on; set(gca, 'XTickLabel', []);
  ylabel({'age of newest', 'message [s]'}); title(ttl, 'FontWeight', 'normal', 'FontSize', 9);
  axes('Position', pos_bot); hold on; band(t, md, C_MODE, t0, t1);
  idx = find(w); c = md(idx); br = [1, find(diff(c) ~= 0) + 1, numel(c) + 1];
  for b = 1:numel(br) - 1
    ta = t(idx(br(b))); tb = t(idx(br(b+1) - 1));
    if tb - ta > 0.12*(t1 - t0)
      text((ta + tb)/2, 0.5, N_MODE{c(br(b)) + 1}, 'HorizontalAlignment', 'center', 'FontWeight', 'bold');
    end
  end
  set(gca, 'YTick', []); ylim([0 1]); xlabel('time [s]');
end
