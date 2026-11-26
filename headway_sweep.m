% headway_sweep.m  (v5)
% Minimum time headway h at which each sensing scheme keeps the platoon
% collision-free and (empirically) string stable, including the radar +
% near-field fusion schemes with the array digital twin and, new in v5,
% uncertainty-aware spacing. v5 uses common random numbers (cfg.crn), so in run
% r every scheme sees the same packet losses and noise: differences between
% schemes are real, not luck (in v4 they were not, see README).
%
% Empirical criterion over Nruns Monte Carlo runs of the manoeuvre:
%   min gap >= gap_safe in EVERY run (no collision, safety margin kept)  AND
%   mean worst-case acceleration amplification
%   gamma_a = max_i ||a_i||_2 / ||a_{i-1}||_2  <= 1 + tol.
% NOTE: this is a time-domain check on one manoeuvre. For the paper, pair it
% with the frequency-domain condition |Gamma(jw)| <= 1 (Ploeg et al. 2014).
%
% Impairments common to all schemes (PLACEHOLDERS, as in platoon_twin_v4.m):
%   radar: 3 cm per-vehicle bias; near-field array: 3 deg rms per-element
%   calibration error (except 'CACC NF', kept at 0 for comparison with v3),
%   0.01 deg/packet drift.
% Loss settings: none | Gilbert-Elliott V2X loss | GE loss + radar outage 25-40 s |
%                GE loss + radar outage 10-40 s.
% For the adaptive schemes, h is the base headway h0; the margin comes on top.
%
% Outputs
%   headway_sweep_v5.csv         h_min per scheme and loss setting
%   headway_sweep_v5_detail.csv  every tested h: min gap, gamma_a, which test failed
%   headway_sweep_v5.png         figure (plot_headway_sweep)
% The v3 and v4 results (headway_sweep.csv/.png, headway_sweep_v4*) are left untouched.
% Runtime: about 1-3 h in MATLAB (twin schemes dominate). Set Nruns = 3 for a quick look.
clear; clc; close all;

Nruns = 10; tol = 0.01; gap_safe = 1.0;   % [m]
h_grid = 0.1:0.1:1.6;
base = platoon_config();
base.radar.bias   = 0.03;
base.odo_bias     = 0.002;                % PLACEHOLDER speed-sensor scale error (0.2 %)
base.nf.drift_deg = 0.01;
base.crn          = true;                 % common random numbers (fair comparison)
base.fus.q_odo    = 0.008;                % honest filter gap std
cal3 = 3*pi/180;
AD = {'adapt.kappa', 3, 'adapt.h_fb', 0.8};   % uncertainty-aware spacing
schemes = {
  'ideal',              'ideal',             {};
  'ACC (radar)',        'acc',               {};
  'CACC radar',         'radar',             {};
  'dCACC radar',        'dcacc',             {};
  'CACC GNSS-DGNSS',    'gnss',              {'gnss.sig_rel', 0.5};
  'CACC GNSS-RTK',      'gnss',              {'gnss.sig_rel', 0.02};
  'CACC NF',            'nf',                {'nf.sig_cal', 0};
  'CACC NF cal3deg',    'nf',                {'nf.sig_cal', cal3};
  'NF+radar',           'nf_radar',          {'nf.sig_cal', cal3};
  'NF+radar+twin',      'nf_radar_twin',     {'nf.sig_cal', cal3};
  'NF+radar+twin+cal',  'nf_radar_twin_cal', {'nf.sig_cal', cal3};
  'dCACC adaptive',     'dcacc',             AD;
  'NF+radar+twin+cal adaptive', 'nf_radar_twin_cal', [{'nf.sig_cal', cal3}, AD];
};
losses = {'none', [];  'ge', [];  'ge', [25 40];  'ge', [10 40]};
lossname = {'noloss', 'ge', 'ge_outage', 'ge_long'};

hmin = nan(size(schemes,1), size(losses,1));
fd = fopen('headway_sweep_v5_detail.csv', 'w');
fprintf(fd, 'loss,scheme,h,runs_done,min_gap_worst,gamma_mean,collision,passed,failed_test\n');
for L = 1:size(losses,1)
  for m = 1:size(schemes,1)
    for j = 1:numel(h_grid)
      cfg = base; cfg.h = h_grid(j); cfg.loss.type = losses{L,1}; cfg.radar.outage = losses{L,2};
      ov = schemes{m,3};
      for q = 1:2:numel(ov), p = strsplit(ov{q}, '.'); cfg = setfield(cfg, p{:}, ov{q+1}); end
      mg = inf; g = zeros(Nruns,1); col = false;
      for r = 1:Nruns
        o = platoon_sim(cfg, schemes{m,2}, r);
        mg = min(mg, o.min_gap); g(r) = o.gamma_a; col = col || o.collision;
        if mg < gap_safe, break; end      % already failed
      end
      gm_ = mean(g(1:r));
      gap_ok = mg >= gap_safe; str_ok = gm_ <= 1 + tol;
      if gap_ok && str_ok, why = 'none';
      elseif ~gap_ok && ~str_ok, why = 'gap+string';
      elseif ~gap_ok, why = 'gap';
      else, why = 'string'; end
      fprintf(fd, '%s,%s,%.1f,%d,%.3f,%.4f,%d,%d,%s\n', lossname{L}, schemes{m,1}, h_grid(j), r, mg, gm_, ...
              col, gap_ok && str_ok, why);
      if gap_ok && str_ok
        hmin(m,L) = h_grid(j); break;   % smallest passing h
      end
    end
    fprintf('loss=%-10s %-18s h_min = %.1f s\n', lossname{L}, schemes{m,1}, hmin(m,L));
  end
end
fclose(fd);

fid = fopen('headway_sweep_v5.csv', 'w');
fprintf(fid, 'scheme%s\n', sprintf(',hmin_%s', lossname{:}));
for m = 1:size(schemes,1)
  fprintf(fid, '%s%s\n', schemes{m,1}, sprintf(',%.2f', hmin(m,:)));
end
fclose(fid);

plot_headway_sweep('headway_sweep_v5.csv', 'headway_sweep_v5.png');
