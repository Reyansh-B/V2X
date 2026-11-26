% platoon_twin_v5.m
% Uncertainty-aware spacing on top of the v4 near-field + radar fusion, with a
% fair Monte Carlo comparison.
%
% What is new vs platoon_twin_v4.m
%   * common random numbers (cfg.crn = true): in run r, every scheme sees exactly
%     the same packet losses, phase drift, phase noise and radar noise, so the
%     differences between schemes are caused by the schemes, not by luck
%   * honest filter: the fused Kalman filter's gap variance grows with distance
%     driven on odometry (cfg.fus.q_odo), so its own gap std sigma_gap matches its
%     real error (checked below: share of time |error| <= 3 sigma_gap)
%   * uncertainty-aware spacing (cfg.adapt): desired gap = r + h*v + m(t), where
%     m -> kappa*sigma_gap + h_fb*v while in ACC fallback (no feedforward, no radar),
%     slew-limited. The car keeps a tight gap when it knows the gap well and backs
%     off only when it does not.
%   * tighter platoon (h = 0.3 s) and scenario D: a 30 s radar outage
% Needs: platoon_config, platoon_sim, leader_profile, snr_linkbudget,
%        nearfieldBounds, nf_phase_meas, nf_estimate, nf_phase, nf_fit,
%        nf_coarse, twin_init, twin_step.
% Runtime: about 15-30 min in MATLAB. Set Nruns = 5 for a quick look.
clear; clc; close all;

Nruns = 20;
base = platoon_config();
base.h            = 0.3;                  % tight platoon: this is where spacing policy matters
base.radar.bias   = 0.03;                 % PLACEHOLDER per-vehicle radar range bias std [m]
base.odo_bias     = 0.002;                % PLACEHOLDER speed-sensor scale error (0.2 %)
base.nf.sig_cal   = 3*pi/180;             % per-element phase calibration error (NF schemes)
base.nf.drift_deg = 0.01;                 % slow drift of that error [deg per packet]
base.crn          = true;                 % common random numbers (fair comparison)
base.fus.q_odo    = 0.008;                % makes the filter's gap std honest (see 'in 3 sigma' column)
AD = {'adapt.kappa', 3, 'adapt.h_fb', 0.8};   % uncertainty-aware spacing

% ---- schemes: {label, sensor, field-overrides} ----
schemes = {
  'ideal',                       'ideal',             {};
  'ACC (radar)',                 'acc',               {};
  'CACC radar',                  'radar',             {};
  'dCACC radar',                 'dcacc',             {};
  'CACC NF only',                'nf',                {};
  'NF+radar',                    'nf_radar',          {};
  'NF+radar+twin',               'nf_radar_twin',     {};
  'NF+radar+twin+cal',           'nf_radar_twin_cal', {};
  'dCACC adaptive',              'dcacc',             AD;
  'NF+radar+twin adaptive',      'nf_radar_twin',     AD;
  'NF+radar+twin+cal adaptive',  'nf_radar_twin_cal', AD;
};
% ---- scenarios: {label, loss type, radar outage [t0 t1], array fault [t veh el deg]} ----
scen = {
  'A: no loss',                                 'none', [],      [];
  'B: Gilbert-Elliott loss',                    'ge',   [],      [];
  'C: GE loss + radar outage 25-40 s + fault',  'ge',   [25 40], [30 3 11 60];
  'D: GE loss + radar outage 10-40 s',          'ge',   [10 40], [];
};

fid = fopen('results_v5.csv', 'w');
fprintf(fid, ['scenario,scheme,P_collision,min_gap_worst,mean_gap,rms_err_mean,gamma_a,est_rms,' ...
              'within_3sigma,mean_margin,margin_in_outage,detect_delay,detect_correct,worst_seed\n']);
nS = size(scen,1); nM = size(schemes,1);
SUM = nan(nS, nM, 5);   % [P_col, worst min gap, mean margin in outage, est_rms, within 3 sigma]
WS  = ones(nS, nM);     % seed of the worst run
for s = 1:nS
  fprintf('\n%s  (h = %.2f s, %d runs, %s)\n', scen{s,1}, base.h, Nruns, base.scenario);
  fprintf('  %-27s %6s %7s %7s %7s %7s %7s %7s %7s %7s\n', 'scheme', 'P(col)', 'worst', 'meangap', ...
          'RMSe', 'gamma', 'est', 'in3sig', 'margin', 'm@outg');
  for m = 1:nM
    cfg = scen_cfg(base, scen(s,:), schemes{m,3});
    R = nan(Nruns, 11);
    for r = 1:Nruns
      o = platoon_sim(cfg, schemes{m,2}, r);
      [dly, okel] = detection(o, cfg);
      t = o.t; k3 = t > 3;
      sg = o.sig_gap(:, k3); ee = o.est_err(:, k3);
      if all(isnan(sg(:))), ins = NaN; else, z = abs(ee./sg); ins = mean(z(:) <= 3); end
      if isempty(cfg.radar.outage), mo = 0;
      else, w = t >= cfg.radar.outage(1) & t < cfg.radar.outage(2); mw = o.margin(:, w); mo = mean(mw(:)); end
      gg = o.gap(:, k3); mg = o.margin(:, k3);
      R(r,:) = [o.collision, o.min_gap, mean(gg(:)), mean(o.rms_err), o.gamma_a, o.est_rms, ins, ...
                mean(mg(:)), mo, dly, okel];
    end
    [~, iw] = min(R(:,2)); WS(s,m) = iw;
    dd = R(~isnan(R(:,10)), 10); ok = R(~isnan(R(:,11)), 11);
    if isempty(dd), dmean = NaN; else, dmean = mean(dd); end
    if isempty(ok), okm = NaN; else, okm = mean(ok); end
    in3 = R(~isnan(R(:,7)), 7); if isempty(in3), in3m = NaN; else, in3m = mean(in3); end
    if isnan(in3m), itxt = '-'; else, itxt = sprintf('%.1f%%', 100*in3m); end
    fprintf('  %-27s %6.2f %7.2f %7.2f %7.3f %7.4f %7.3f %7s %7.3f %7.3f\n', schemes{m,1}, mean(R(:,1)), ...
            min(R(:,2)), mean(R(:,3)), mean(R(:,4)), mean(R(:,5)), mean(R(:,6)), itxt, mean(R(:,8)), mean(R(:,9)));
    fprintf(fid, '%s,%s,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.2f,%d\n', scen{s,1}, schemes{m,1}, ...
            mean(R(:,1)), min(R(:,2)), mean(R(:,3)), mean(R(:,4)), mean(R(:,5)), mean(R(:,6)), in3m, ...
            mean(R(:,8)), mean(R(:,9)), dmean, okm, iw);
    SUM(s,m,:) = [mean(R(:,1)), min(R(:,2)), mean(R(:,9)), mean(R(:,6)), in3m];
  end
end
fclose(fid);
save('results_v5.mat', 'SUM', 'WS', 'schemes', 'scen', 'base', 'Nruns');

%% Figure 1: scenario D, the run where fixed-spacing dCACC came closest to a crash
sD = 4; show = [4 8 9 11];                        % dCACC / full, fixed and adaptive
seed = WS(sD, 4);
cols = [0.85 0.33 0.10; 0.00 0.45 0.74; 0.85 0.33 0.10; 0.00 0.45 0.74];
sty  = {'--', '--', '-', '-'};
O = cell(1, numel(show));
for j = 1:numel(show), O{j} = platoon_sim(scen_cfg(base, scen(sD,:), schemes{show(j),3}), schemes{show(j),2}, seed); end
t = O{1}.t; to = scen{sD,3};
figure('Color', 'w', 'Position', [60 60 1000 900]);
subplot(4,1,1);
plot(t, O{1}.v(1,:), 'k', 'LineWidth', 2); grid on; ylabel('leader speed [m/s]');
title(sprintf('Scenario D (run %d): GE V2X loss, radar outage %g-%g s (grey), h_0 = %.1f s', seed, to, base.h));
subplot(4,1,2); hold on;
for j = 1:numel(show), plot(t, min(O{j}.gap, [], 1), sty{j}, 'Color', cols(j,:), 'LineWidth', 1.3); end
yline(0, 'r'); grid on; ylabel({'smallest gap in', 'the platoon [m]'});
legend(schemes(show,1), 'Location', 'eastoutside');
subplot(4,1,3); hold on;
for j = 1:numel(show), plot(t, max(O{j}.margin, [], 1), sty{j}, 'Color', cols(j,:), 'LineWidth', 1.3); end
grid on; ylabel({'largest spacing', 'margin m(t) [m]'});
legend(schemes(show,1), 'Location', 'eastoutside');
subplot(4,1,4); hold on;
for j = [1 2], semilogy(t, max(O{j}.sig_gap, [], 1), 'Color', cols(j,:), 'LineWidth', 1.3); end
set(gca, 'YScale', 'log'); grid on; xlabel('t [s]'); ylabel({'filter gap std', '\sigma_{gap} (worst car) [m]'});
legend({'dCACC', 'NF+radar+twin+cal'}, 'Location', 'eastoutside');
for sp = 1:4
  subplot(4,1,sp); yl = ylim;
  patch([to(1) to(2) to(2) to(1)], [yl(1) yl(1) yl(2) yl(2)], 'k', 'FaceAlpha', 0.08, ...
        'EdgeColor', 'none', 'HandleVisibility', 'off');
end
print(gcf, 'platoon_v5.png', '-dpng', '-r150');

%% Figure 2: summary
figure('Color', 'w', 'Position', [80 80 1250 420]);
sel = [4 8 9 10 11];
ttl = {'worst minimum gap [m] (< 0 = crash)', 'spacing margin during radar outage [m]', ...
       'share of time |gap error| \leq 3\sigma_{gap}'};
qq = [2 3 5];
for q = 1:3
  subplot(1,3,q);
  bar(squeeze(SUM(:, sel, qq(q))).'); grid on;
  set(gca, 'XTick', 1:numel(sel), 'XTickLabel', schemes(sel,1), 'XTickLabelRotation', 30, 'FontSize', 7);
  title(ttl{q}, 'FontSize', 9);
  if q == 1, legend({'A', 'B', 'C', 'D'}, 'Location', 'southwest'); end
end
sgtitle(sprintf('v5 summary, h_0 = %.1f s, %d runs (A none, B GE loss, C + outage 25-40 s + fault, D + outage 10-40 s)', ...
        base.h, Nruns));
print(gcf, 'platoon_v5_summary.png', '-dpng', '-r150');

%% ---------------- local functions ----------------
function cfg = scen_cfg(base, sc, ov)
  cfg = base;
  cfg.loss.type = sc{2}; cfg.radar.outage = sc{3}; cfg.nf.fault = sc{4};
  for q = 1:2:numel(ov), pp = strsplit(ov{q}, '.'); cfg = setfield(cfg, pp{:}, ov{q+1}); end
end

function [dly, okel] = detection(o, cfg)
  % Twin fault detection on the faulty follower: delay [s] and whether the right element was masked.
  dly = NaN; okel = NaN;
  if isempty(cfg.nf.fault), return; end
  d = o.detect{cfg.nf.fault(2) - 1};
  if isempty(d), return; end
  hit = d(d(:,1) >= cfg.nf.fault(1), :);
  if isempty(hit), return; end
  kc = (cfg.nf.Ka + 1)/2;
  el = hit(1,2) + (hit(1,2) >= kc);              % masked index (centre removed) -> element
  dly = hit(1,1) - cfg.nf.fault(1); okel = double(el == cfg.nf.fault(3));
end
