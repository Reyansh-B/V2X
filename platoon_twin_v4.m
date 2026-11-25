% platoon_twin_v4.m
% Near-field V2X + radar fusion with an online-calibrated array (digital twin),
% compared with radar, graceful-degradation CACC and near-field-only CACC.
%
% What is new vs platoon_twin_v3.m
%   * every v4 follower has radar AND the CAM link; one Kalman filter on
%     [gap; relative speed; relative accel] fuses radar, CAM and near-field
%   * digital twin of each follower's 41-element array (twin_step.m): learns the
%     per-element phase errors, chi-square health test, masks a faulty element
%   * radar-aided calibration: the radar gap is the reference for the part of
%     the array error the twin cannot learn from the packets alone
%   * dCACC baseline (Ploeg et al., T-ITS 2015): estimated predecessor accel as
%     feedforward when packets stop
%   * stress scenario: bursty V2X loss + radar outage + an antenna fault
% Every near-field scheme has a 3 deg rms per-element calibration error and
% 0.01 deg/packet drift; every radar has a 3 cm per-vehicle bias (PLACEHOLDERS).
% Needs: platoon_config, platoon_sim, leader_profile, snr_linkbudget,
%        nearfieldBounds, nf_phase_meas, nf_estimate, nf_phase, nf_fit,
%        nf_coarse, twin_init, twin_step.
clear; clc; close all;

Nruns = 20;
base = platoon_config();
base.radar.bias   = 0.03;                 % PLACEHOLDER per-vehicle radar range bias std [m]
base.odo_bias     = 0.002;                % PLACEHOLDER speed-sensor scale error (0.2 %)
base.nf.sig_cal   = 3*pi/180;             % per-element phase calibration error (NF schemes)
base.nf.drift_deg = 0.01;                 % slow drift of that error [deg per packet]

% ---- schemes: {label, sensor, field-overrides} ----
schemes = {
  'ideal',                  'ideal',             {};
  'ACC (radar)',            'acc',               {};
  'CACC radar',             'radar',             {};
  'dCACC radar',            'dcacc',             {};
  'CACC NF only',           'nf',                {};
  'NF+radar',               'nf_radar',          {};
  'NF+radar+twin',          'nf_radar_twin',     {};
  'NF+radar+twin+cal',      'nf_radar_twin_cal', {};
};
% ---- scenarios: {label, loss type, radar outage [t0 t1], array fault [t veh el deg]} ----
scen = {
  'A: no loss',                                 'none', [],      [];
  'B: Gilbert-Elliott loss',                    'ge',   [],      [];
  'C: GE loss + radar outage 25-40 s + fault',  'ge',   [25 40], [30 3 11 60];
};

fid = fopen('results_v4.csv', 'w');
fprintf(fid, ['scenario,scheme,P_collision,min_gap_mean,min_gap_worst,rms_err_last,rms_err_mean,max_err,' ...
              'gamma_a,min_ttc,est_rms,nf_rejected,detect_delay,detect_correct\n']);
SUM = nan(size(scen,1), size(schemes,1), 3);     % [rms_err mean over followers, min_gap_worst, est_rms]
for s = 1:size(scen,1)
  fprintf('\n%s  (h = %.2f s, %d runs, %s)\n', scen{s,1}, base.h, Nruns, base.scenario);
  fprintf('  %-18s %6s %8s %8s %8s %8s %8s %7s %8s %8s\n', 'scheme', 'P(col)', 'mingap', 'worst', ...
          'RMSe_last', 'RMSe_all', 'max|e|', 'gamma', 'est RMS', 'detect');
  for m = 1:size(schemes,1)
    cfg = scen_cfg(base, scen(s,:), schemes{m,3});
    R = zeros(Nruns, 11);
    for r = 1:Nruns
      o = platoon_sim(cfg, schemes{m,2}, r);
      [dly, okel] = detection(o, cfg);
      R(r,:) = [o.collision, o.min_gap, o.rms_err(end), max(o.max_err), o.gamma_a, ...
                max(o.min_ttc, 0), o.est_rms, dly, okel, o.nf_rejected, mean(o.rms_err)];
    end
    dd = R(:,8); dd = dd(~isnan(dd));
    if isempty(dd), dtxt = '-'; else, dtxt = sprintf('%.2fs', mean(dd)); end
    fprintf('  %-18s %6.2f %8.2f %8.2f %8.3f %8.3f %8.2f %7.3f %8.3f %8s\n', schemes{m,1}, mean(R(:,1)), ...
            mean(R(:,2)), min(R(:,2)), mean(R(:,3)), mean(R(:,11)), mean(R(:,4)), mean(R(:,5)), mean(R(:,7)), dtxt);
    if isempty(dd), dmean = NaN; else, dmean = mean(dd); end
    fprintf(fid, '%s,%s,%.3f,%.3f,%.3f,%.4f,%.4f,%.3f,%.4f,%.2f,%.4f,%d,%.3f,%.2f\n', scen{s,1}, schemes{m,1}, ...
            mean(R(:,1)), mean(R(:,2)), min(R(:,2)), mean(R(:,3)), mean(R(:,11)), mean(R(:,4)), mean(R(:,5)), ...
            min(R(:,6)), mean(R(:,7)), round(mean(R(:,10))), dmean, mean(R(~isnan(R(:,8)),9)));
    SUM(s,m,:) = [mean(R(:,11)), min(R(:,2)), mean(R(:,7))];
  end
end
fclose(fid);
save('results_v4.mat', 'SUM', 'schemes', 'scen', 'base', 'Nruns');

%% Figure 1: one world of scenario C
cfg0 = scen_cfg(base, scen(3,:), {});
show = [3 4 5 6 7 8];
cols = lines(numel(show));
O = cell(1, numel(show));
for j = 1:numel(show), O{j} = platoon_sim(cfg0, schemes{show(j),2}, 1); end
fv = cfg0.nf.fault(2) - 1;                        % row of the faulty follower
t = O{1}.t;
figure('Color', 'w', 'Position', [60 60 1000 900]);
subplot(4,1,1);
plot(t, O{1}.v(1,:), 'k', 'LineWidth', 2); grid on; ylabel('leader speed [m/s]');
title(sprintf('Scenario C: GE V2X loss, radar outage %g-%g s (grey), antenna fault on vehicle %d at %g s (red)', ...
      cfg0.radar.outage, cfg0.nf.fault(2), cfg0.nf.fault(1)));
subplot(4,1,2); hold on;
for j = 1:numel(show), plot(t, O{j}.err(end,:), 'Color', cols(j,:), 'LineWidth', 1.3); end
grid on; ylabel('spacing error, last follower [m]'); ylim([-3 3]);
legend(schemes(show,1), 'Location', 'eastoutside');
subplot(4,1,3); hold on;
for j = 1:numel(show), plot(t, O{j}.est_err(fv,:), 'Color', cols(j,:), 'LineWidth', 1.1); end
grid on; ylabel({'gap belief - truth [m]', sprintf('faulty follower (vehicle %d)', fv+1)}); ylim([-1.5 1.5]);
legend(schemes(show,1), 'Location', 'eastoutside');
subplot(4,1,4); hold on;
oc = O{end}; hv = oc.health(fv,:); ok = ~isnan(hv);
semilogy(t(ok), max(hv(ok), 0.3), '.', 'Color', [0.84 0.15 0.16], 'MarkerSize', 4);
yline(2.1, 'k:'); set(gca, 'YScale', 'log'); ylim([0.3 1e5]); grid on;
xlabel('t [s]'); ylabel({'twin health \chi^2/dof', 'faulty follower'});
legend({'NF+radar+twin+cal', 'alarm level'}, 'Location', 'eastoutside');
for sp = 1:4
  subplot(4,1,sp); yl = ylim;
  patch([cfg0.radar.outage(1) cfg0.radar.outage(2) cfg0.radar.outage(2) cfg0.radar.outage(1)], ...
        [yl(1) yl(1) yl(2) yl(2)], 'k', 'FaceAlpha', 0.08, 'EdgeColor', 'none', 'HandleVisibility', 'off');
  xline(cfg0.nf.fault(1), 'r:', 'LineWidth', 1.2, 'HandleVisibility', 'off');
end
print(gcf, 'platoon_v4.png', '-dpng', '-r150');

%% Figure 2: summary over all runs
figure('Color', 'w', 'Position', [80 80 1150 420]);
ttl = {'RMS spacing error, mean over followers [m]', 'worst minimum gap [m]', 'gap estimate RMS error [m]'};
lab = {'A', 'B', 'C'};
sel = 2:size(schemes,1);                          % skip 'ideal'
for q = 1:3
  subplot(1,3,q);
  bar(squeeze(SUM(:,sel,q)).'); grid on;
  set(gca, 'XTick', 1:numel(sel), 'XTickLabel', schemes(sel,1), 'XTickLabelRotation', 35, 'FontSize', 7);
  if q ~= 2, set(gca, 'YScale', 'log'); end
  title(ttl{q}, 'FontSize', 9);
  if q == 1, legend(lab, 'Location', 'northwest'); end
end
sgtitle(sprintf('v4 summary over %d runs (A: no loss, B: GE loss, C: GE loss + radar outage + antenna fault)', Nruns));
print(gcf, 'platoon_v4_summary.png', '-dpng', '-r150');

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
