function out = platoon_sim(cfg, sensor, seed)
% PLATOON_SIM  One run of a CACC platoon with a given gap-sensing scheme.
%   out = platoon_sim(cfg, sensor, seed)
%
%   sensor : 'ideal'    perfect, undelayed gap/velocity/feedforward (reference)
%            'acc'      radar only, NO V2X feedforward (ACC baseline)
%            'radar'    radar gap + range-rate, V2X CAM only for feedforward
%            'gnss'     gap from GNSS positions exchanged in the CAM
%            'nf_crlb'  near-field gap, error SAMPLED from the CRLB (old v2 approach)
%            'nf'       near-field gap from the ACTUAL estimator (nf_estimate.m)
%                       run on simulated phases at every received packet
%
%   v4 schemes: every follower has radar AND the CAM link, and one Kalman filter
%   on [gap; relative speed; relative acceleration] combines what it receives.
%            'dcacc'             radar + CAM. When the CAM goes stale the
%                                predecessor's acceleration is estimated from the
%                                radar-fed filter and used as feedforward
%                                (graceful degradation, Ploeg et al., T-ITS 2015)
%            'nf_radar'          + near-field gap from the array, no correction
%            'nf_radar_twin'     + digital twin of the array (twin_step.m):
%                                learns per-element phase errors, health test,
%                                masks faulty elements, rejects bad fixes
%            'nf_radar_twin_cal' + radar-aided calibration: the radar gap is used
%                                as a reference to learn the part of the array
%                                error the twin cannot see on its own
%   With no V2X packet for cfg.ff_timeout, the v4 schemes use the estimated
%   predecessor acceleration while the radar works, and fall back to ACC
%   otherwise.
%
%   GNSS and near-field ranging ride on the SAME CAM packet as the feedforward,
%   so a lost packet costs both. Radar ranging does not depend on the V2X link.
%
%   Between measurements, the follower dead-reckons the gap with its own
%   odometry and the predecessor's last reported speed/acceleration.

  if nargin < 3, seed = 1; end
  rng(seed);
  dt = cfg.dt; t = 0:dt:cfg.T; N = numel(t); Nv = cfg.Nv;
  h = cfg.h; r = cfg.r;
  cacc = ~strcmp(sensor, 'acc');
  fused     = any(strcmp(sensor, {'dcacc', 'nf_radar', 'nf_radar_twin', 'nf_radar_twin_cal'}));
  nf_fused  = fused && ~strcmp(sensor, 'dcacc');
  use_twin  = any(strcmp(sensor, {'nf_radar_twin', 'nf_radar_twin_cal'}));
  use_ref   = strcmp(sensor, 'nf_radar_twin_cal');
  use_radar = any(strcmp(sensor, {'acc', 'radar'}));

  %% States (row 1 = leader)
  x = zeros(Nv,N); v = x; a = x; u = x;
  gap0 = r + h*cfg.v0;
  x(:,1) = -(0:Nv-1)'*gap0;  v(:,1) = cfg.v0;
  ulead = leader_profile(t, cfg.scenario);

  %% GNSS errors: common-mode + receiver-specific (OU processes)
  ac = exp(-dt/cfg.gnss.corr_common); ar = exp(-dt/cfg.gnss.corr_rel);
  sr = cfg.gnss.sig_rel/sqrt(2);                 % per receiver -> gap std = sig_rel
  gc = zeros(1,N); gr = zeros(Nv,N);
  gc(1) = cfg.gnss.sig_common*randn; gr(:,1) = sr*randn(Nv,1);
  for k = 2:N
    gc(k)   = ac*gc(k-1)   + sqrt(1-ac^2)*cfg.gnss.sig_common*randn;
    gr(:,k) = ar*gr(:,k-1) + sqrt(1-ar^2)*sr*randn(Nv,1);
  end
  gnss = x*0;   % filled on the fly: gnss(i,k) = x(i,k) + gc(k) + gr(i,k)

  %% Near-field setup
  nf = cfg.nf;
  cal = nf.sig_cal*randn(Nv, nf.Ka);             % fixed per-vehicle calibration error
  if strcmp(sensor, 'nf_crlb')
    dg = linspace(0.5, 80, 160); sg = zeros(size(dg));
    for q = 1:numel(dg)
      o = nearfieldBounds(nf.theta, dg(q), nf.x, nf.Mp, nf.Np, ...
            snr_linkbudget(dg(q), nf.lam, nf.margin_dB), nf.eta, nf.fc, 'paper');
      sg(q) = o.longitudinal;
    end
  end
  % v4 impairments: drawn only when switched on, so v3 runs are unchanged
  crn = isfield(cfg, 'crn') && cfg.crn;
  if crn                                         % always draw, so later draws line up across schemes
    rb = cfg.radar.bias*randn(Nv,1); ob = cfg.odo_bias*randn(Nv,1);
    if strcmp(sensor, 'ideal'), ob = zeros(Nv,1); end
  else
    if cfg.radar.bias > 0, rb = cfg.radar.bias*randn(Nv,1); else, rb = zeros(Nv,1); end
    if cfg.odo_bias > 0 && ~strcmp(sensor, 'ideal'), ob = cfg.odo_bias*randn(Nv,1); else, ob = zeros(Nv,1); end   % speed-sensor scale error
  end
  fault = cfg.nf.fault; fault_done = isempty(fault);
  routage = cfg.radar.outage;

  %% Timing
  spp = round(cfg.Tg/dt); lc = round(cfg.lat_c/dt);
  nr  = round(cfg.radar.Tr/dt); lr = round(cfg.radar.lat/dt);
  ph  = randi(spp, Nv, 1) - 1;                   % CAM phase offsets
  if crn   % common random numbers, indexed by CAM slot / radar scan
    ncam = floor(N/spp) + 2; nrad = floor(N/nr) + 2;
    UL = rand(Nv, ncam); UG = rand(Nv, ncam);                      % packet loss, GE state
    DR = randn(Nv, nf.Ka, ncam); EN = randn(Nv, nf.Ka, ncam);      % phase drift, phase noise
    RR = randn(Nv, nrad, 2);                                       % radar range / range-rate noise
  end
  ad = cfg.adapt; marg = zeros(Nv,1);
  marg_log = zeros(Nv,N); sig_log = nan(Nv,N);

  %% Follower memory
  gm = gap0*ones(Nv,1); vpm = cfg.v0*ones(Nv,1); apm = zeros(Nv,1); km = ones(Nv,1);
  uff = zeros(Nv,1); kff = ones(Nv,1); uc = zeros(Nv,1);
  ge_bad = false(Nv,1);
  merr = nan(Nv*ceil(N/spp)+10, 2); nme = 0;     % [true gap, measured - true]
  nlost = 0; npk = 0;
  ghat_log = nan(Nv,N);                          % gap the follower believes
  src_log  = zeros(Nv,N,'int8');                 % gap source used: 0 none, 1 radar, 2 NF, 3 GNSS
  hq_log   = nan(Nv,N);                          % twin health (chi2/dof) per packet
  mode_log = zeros(Nv,N,'int8');                 % controller mode: 0 CACC, 1 dCACC, 2 ACC
  rx_log   = nan(Nv,N);                          % V2X message slot: 1 received, 0 lost
  nfu_log  = nan(Nv,N);                          % NF fix: 1 used by the filter, 0 rejected by the twin
  cal_log  = false(Nv,N);                        % radar-aided calibration step applied

  %% v4: fused filter + array twin
  if fused
    S  = repmat([gap0; 0; 0], 1, Nv);            % [gap; v_pred - v_own; a_pred - a_own]
    PS = repmat(diag([1e-2 1e-2 1e-2]), [1 1 Nv]);
    Fm = [1 dt dt^2/2; 0 1 dt; 0 0 1];
    Qm = cfg.fus.sig_jerk^2*[dt^5/20 dt^4/8 dt^3/6; dt^4/8 dt^3/3 dt^2/2; dt^3/6 dt^2/2 dt];
    grf = gap0*ones(Nv,1); Prf = 1e-2*ones(Nv,1);   % radar-only gap (calibration reference)
    kw = 2*pi/nf.lam; kc = (nf.Ka+1)/2;
    keepK = true(1, nf.Ka); keepK(kc) = false; xr = nf.x(keepK).';
    tw = cell(Nv,1); pprev = cell(Nv,1);
    if use_twin, for i = 2:Nv, tw{i} = twin_init(nf.Ka, cfg.twin.drift_deg); end, end
    last_nf = -inf(Nv,1);
    nf_used = 0; nf_rej = 0;
  end

  for k = 2:N
    ks = k-1;                                    % "now" (latest known state)
    gnss(:,ks) = x(:,ks) + gc(ks) + gr(:,ks);
    u(1,ks) = ulead(ks);
    radar_ok = isempty(routage) || ~(t(ks) >= routage(1) && t(ks) < routage(2));
    if ~fault_done && t(ks) >= fault(1)          % hidden hardware fault on one element
      cal(fault(2), fault(3)) = cal(fault(2), fault(3)) + fault(4)*pi/180;
      fault_done = true;
    end
    for i = 2:Nv
      p = i-1;

      if fused
        %% ================= v4: radar + CAM (+ NF) in one Kalman filter =================
        vo = v(i,ks)*(1 + ob(i));                % own speed as the car measures it
        S(:,i) = Fm*S(:,i); PS(:,:,i) = Fm*PS(:,:,i)*Fm.' + Qm;
        PS(1,1,i) = PS(1,1,i) + (cfg.fus.q_odo*vo)^2*dt;   % odometry-driven gap uncertainty
        grf(i) = grf(i) + S(2,i)*dt; Prf(i) = Prf(i) + cfg.fus.q_ref*dt;

        % ---------- V2X CAM reception ----------
        if mod(ks - ph(i), spp) == 0
          npk = npk + 1;
          cs = (ks - ph(i))/spp + 1;             % CAM slot index
          if nf_fused && nf.drift_deg > 0       % hidden array drift
            if crn, w = DR(i,:,cs); else, w = randn(1, nf.Ka); end
            cal(i,:) = cal(i,:) + nf.drift_deg*pi/180*w;
          end
          if crn, u1 = UL(i,cs); u2 = UG(i,cs); else, u1 = []; u2 = []; end
          lost = packet_lost(cfg.loss, t(ks), ge_bad(i), u1);
          rx_log(i,ks) = ~lost;
          if strcmp(cfg.loss.type, 'ge'), ge_bad(i) = ge_next(cfg.loss, ge_bad(i), u2); end
          if lost
            nlost = nlost + 1;
          else
            kd = max(1, ks - lc); lat = (ks - kd)*dt;
            uff(i) = u(p,kd); kff(i) = kd;
            % predecessor's reported speed and acceleration -> relative states
            z = [v(p,kd)*(1 + ob(p)) - v(i,kd)*(1 + ob(i)) + S(3,i)*lat; a(p,kd) - a(i,kd)];
            [S(:,i), PS(:,:,i)] = kf_upd(S(:,i), PS(:,:,i), z, [0 1 0; 0 0 1], ...
                                         diag([cfg.fus.sig_vcam^2, cfg.fus.sig_acam^2]));
            if nf_fused
              % --- near-field: phases of THIS packet across the array ---
              gtrue = x(p,kd) - x(i,kd); dtrue = max(gtrue, 0.3);
              snr = snr_linkbudget(dtrue, nf.lam, nf.margin_dB);
              s2  = nf.eta/(2*nf.Mp*nf.Np*snr);    % one element's phase noise variance
              if crn, e = sqrt(s2)*EN(i,:,cs); else, e = sqrt(s2)*randn(1, nf.Ka); end
              phs = nf_phase(nf.theta, dtrue, nf.x, kw);
              obs = angle(exp(1j*(phs(keepK) + cal(i,keepK) - cal(i,kc) + e(keepK) - e(kc)))).';
              if use_twin
                [tw{i}, th, dh, qd, ok] = twin_step(tw{i}, t(ks), obs, s2, xr, kw, kc, nf.lam/2, cfg.Tg);
                hq_log(i,ks) = qd;
              else
                if isempty(pprev{i}), pprev{i} = nf_coarse(obs, xr, kw, kc, nf.lam/2); end
                [th, dh] = nf_fit(obs, xr, kw, true(nf.Ka-1,1), pprev{i});
                pprev{i} = [th; dh]; ok = true;
              end
              if ok && t(ks) >= cfg.fus.t_nf
                bnd = nearfieldBounds(th, max(dh, 0.3), nf.x, nf.Mp, nf.Np, snr, nf.eta, nf.fc, 'nuisance');
                Rg  = bnd.longitudinal^2 + cfg.fus.R_floor^2;
                [S(:,i), PS(:,:,i)] = kf_upd(S(:,i), PS(:,:,i), dh*cos(th) + S(2,i)*lat, [1 0 0], Rg);
                nf_used = nf_used + 1; last_nf(i) = t(ks); nfu_log(i,ks) = 1;
                nme = nme + 1; merr(nme,:) = [gtrue, dh*cos(th) - gtrue];
              elseif ~ok
                nf_rej = nf_rej + 1; nfu_log(i,ks) = 0;
              end
              % --- radar-aided calibration of the array ---
              if use_ref && ok && radar_ok && Prf(i) < cfg.twin.ref_Pmax
                % gain weighted by (gap/ref_dref)^2: a radar bias learned at a short gap would
                % grow as (d/d_learned)^2 at longer gaps, so the long-gap reference counts most
                Kref = (cfg.twin.ref_k + cfg.twin.ref_k0*exp(-t(ks)/cfg.twin.ref_tau)) ...
                       * min(1, (grf(i)/cfg.twin.ref_dref)^2);
                rref = angle(exp(1j*(obs - tw{i}.bd - nf_phase(th, grf(i) - S(2,i)*lat, xr, kw))));
                m = tw{i}.mask;
                tw{i}.bd(m) = tw{i}.bd(m) + Kref*rref(m);
                cal_log(i,ks) = true;
              end
            end
          end
        end

        % ---------- radar ----------
        if radar_ok && mod(ks, nr) == 0
          kd = max(1, ks - lr); lat = (ks - kd)*dt;
          gtrue = x(p,kd) - x(i,kd);
          if crn, w = squeeze(RR(i, ks/nr, :)); else, w = [randn; randn]; end
          zg = gtrue + rb(i) + cfg.radar.sig_r*w(1) + S(2,i)*lat;
          zv = v(p,kd) - v(i,kd) + cfg.radar.sig_v*w(2) + S(3,i)*lat;
          [S(:,i), PS(:,:,i)] = kf_upd(S(:,i), PS(:,:,i), [zg; zv], [1 0 0; 0 1 0], ...
                                       diag([cfg.radar.sig_r^2 + cfg.radar.bias^2, cfg.radar.sig_v^2]));
          Kr = Prf(i)/(Prf(i) + cfg.radar.sig_r^2);
          grf(i) = grf(i) + Kr*(zg - grf(i)); Prf(i) = Prf(i)*(1 - Kr);
          if ~nf_fused, nme = nme + 1; merr(nme,:) = [gtrue, zg - S(2,i)*lat - gtrue]; end
        end

        % ---------- CACC law with graceful degradation ----------
        g_hat = S(1,i);
        % uncertainty-aware spacing: extra margin = kappa * filter gap std, slew-limited
        sg = sqrt(PS(1,1,i)); sig_log(i,ks) = sg;
        acc_mode = (ks - kff(i))*dt > cfg.ff_timeout && ~radar_ok;   % no feedforward and no radar
        mt = min(ad.mmax, ad.kappa*sg + ad.h_fb*vo*acc_mode);
        marg(i) = marg(i) + max(-ad.rate*dt, min(ad.rate_up*dt, mt - marg(i)));
        marg_log(i,ks) = marg(i);
        e    = g_hat - r - h*vo - marg(i);
        edot = S(2,i) - h*a(i,ks);
        if (ks - kff(i))*dt <= cfg.ff_timeout
          ff = uff(i); kp = cfg.kp; kdg = cfg.kd;                  % CACC
        elseif radar_ok
          ff = a(i,ks) + S(3,i); kp = cfg.kp; kdg = cfg.kd;       % dCACC: estimated accel
          mode_log(i,ks) = 1;
        else
          ff = 0; kp = cfg.kp_acc; kdg = cfg.kd_acc;               % ACC fallback
          mode_log(i,ks) = 2;
        end
        if t(ks) - last_nf(i) <= 2*cfg.Tg, src_log(i,ks) = 2;
        elseif radar_ok, src_log(i,ks) = 1; end

      else
        %% ================= v1-v3 schemes (unchanged when the v4 options are off) =================
        vo = v(i,ks)*(1 + ob(i));                % own speed as the car measures it
        % ---------- V2X CAM reception ----------
        if strcmp(sensor, 'ideal')
          gm(i) = x(p,ks) - x(i,ks); vpm(i) = v(p,ks); apm(i) = a(p,ks); km(i) = ks;
          uff(i) = u(p,ks); kff(i) = ks;
        elseif mod(ks - ph(i), spp) == 0
          npk = npk + 1;
          cs = (ks - ph(i))/spp + 1;
          if strcmp(sensor, 'nf') && nf.drift_deg > 0
            if crn, w = DR(i,:,cs); else, w = randn(1, nf.Ka); end
            cal(i,:) = cal(i,:) + nf.drift_deg*pi/180*w;
          end
          if crn, u1 = UL(i,cs); u2 = UG(i,cs); else, u1 = []; u2 = []; end
          lost = packet_lost(cfg.loss, t(ks), ge_bad(i), u1);
          rx_log(i,ks) = ~lost;
          if strcmp(cfg.loss.type, 'ge'), ge_bad(i) = ge_next(cfg.loss, ge_bad(i), u2); end
          if lost
            nlost = nlost + 1;
          else
            kd = max(1, ks - lc);
            uff(i) = u(p,kd); kff(i) = kd;
            if ~use_radar
              gtrue = x(p,kd) - x(i,kd);
              switch sensor
                case 'gnss'
                  gmeas = gnss(p,kd) - gnss(i,kd);
                case 'nf_crlb'
                  gq = min(max(gtrue, dg(1)), dg(end));
                  gmeas = gtrue + interp1(dg, sg, gq)*randn;
                case 'nf'
                  dtrue = max(gtrue, 0.3);
                  snr = snr_linkbudget(dtrue, nf.lam, nf.margin_dB);
                  ms = nf_phase_meas(nf.theta, dtrue, nf.x, snr, nf.eta, nf.Mp, nf.Np, nf.lam, cal(i,:));
                  [th_h, d_h] = nf_estimate(ms, nf.x, nf.lam, nf.n_gn, nf.Apinv);
                  gmeas = d_h*cos(th_h);
                otherwise
                  error('unknown sensor %s', sensor);
              end
              gm(i) = gmeas; vpm(i) = v(p,kd)*(1 + ob(p)); apm(i) = a(p,kd); km(i) = kd;
              nme = nme + 1; merr(nme,:) = [gtrue, gmeas - gtrue];
            else
              apm(i) = a(p,kd);                     % radar: CAM refreshes accel only
            end
          end
        end

        % ---------- radar ----------
        if use_radar && radar_ok && mod(ks, nr) == 0
          kd = max(1, ks - lr);
          gtrue = x(p,kd) - x(i,kd);
          if crn, w = squeeze(RR(i, ks/nr, :)); else, w = [randn; randn]; end
          gm(i)  = gtrue + rb(i) + cfg.radar.sig_r*w(1);
          vpm(i) = v(i,kd)*(1 + ob(i)) + (v(p,kd) - v(i,kd)) + cfg.radar.sig_v*w(2);
          if ~cacc, apm(i) = 0; end
          km(i) = kd;
          nme = nme + 1; merr(nme,:) = [gtrue, gm(i) - gtrue];
        end

        % ---------- dead-reckoned gap / predecessor speed ----------
        dtm = (ks - km(i))*dt;
        dta = min(dtm, cfg.ff_timeout);            % don't extrapolate accel for long
        vp_hat = max(0, vpm(i) + apm(i)*dta);
        g_hat  = gm(i) + vpm(i)*dtm + apm(i)*dta*(dtm - dta/2) - (x(i,ks) - x(i,km(i)))*(1 + ob(i));

        % ---------- CACC law (Ploeg 2014) ----------
        e    = g_hat - r - h*vo;
        edot = vp_hat - vo - h*a(i,ks);
        if cacc && (ks - kff(i))*dt <= cfg.ff_timeout
          ff = uff(i); kp = cfg.kp; kdg = cfg.kd;          % CACC mode
        else
          ff = 0; kp = cfg.kp_acc; kdg = cfg.kd_acc;       % ACC / degraded mode
          mode_log(i,ks) = 2;
        end
        if use_radar
          if radar_ok, src_log(i,ks) = 1; end
        elseif ~strcmp(sensor, 'ideal')
          if dtm <= 2*cfg.Tg, src_log(i,ks) = 2 + strcmp(sensor, 'gnss'); end
        end
      end

      uc(i) = uc(i) + dt/h*(-uc(i) + kp*e + kdg*edot + ff);
      uc(i) = min(cfg.umax, max(cfg.umin, uc(i)));
      u(i,ks) = uc(i);
      ghat_log(i,ks) = g_hat;
    end
    % ---------- vehicle dynamics ----------
    a(:,k) = a(:,ks) + dt*(u(:,ks) - a(:,ks))/cfg.tau;
    v(:,k) = max(0, v(:,ks) + dt*a(:,k));
    x(:,k) = x(:,ks) + dt*v(:,k);
  end
  u(:,N) = u(:,N-1); marg_log(:,N) = marg_log(:,N-1); sig_log(:,N) = sig_log(:,N-1);

  %% Metrics
  gap = x(1:end-1,:) - x(2:end,:);               % row j = gap in front of vehicle j+1
  err = gap - (r + h*v(2:end,:));
  out.t = t; out.x = x; out.v = v; out.a = a; out.gap = gap; out.err = err;
  out.collision = any(gap(:) <= 0);
  out.min_gap   = min(gap(:));
  out.rms_err   = sqrt(mean(err.^2, 2));         % per follower
  out.max_err   = max(abs(err), [], 2);
  an = sqrt(sum(a.^2, 2));                       % L2 norm of acceleration per vehicle
  out.gamma_a   = max(an(2:end) ./ max(an(1:end-1), eps));   % worst pairwise amplification
  out.amp_e     = out.max_err(end) / max(out.max_err(1), eps);
  closing = v(2:end,:) - v(1:end-1,:);
  ttc = gap ./ closing; ttc(closing <= 0) = inf;
  out.min_ttc   = min(ttc(:));
  out.meas_err  = merr(1:nme,:);
  out.loss_rate = nlost / max(npk, 1);
  % v4 outputs
  out.gap_hat  = ghat_log(2:end,:);              % row j = what follower j+1 believes
  est = out.gap_hat - gap; est(:,1) = NaN;
  out.est_err  = est;                            % belief - truth [m]
  ev = est(:, t > 1); ev = ev(~isnan(ev));
  out.est_rms  = sqrt(mean(ev.^2));
  out.src      = src_log(2:end,:);
  out.health   = hq_log(2:end,:);
  out.mode     = mode_log(2:end,:);              % 0 CACC, 1 dCACC, 2 ACC
  out.rx       = rx_log(2:end,:);                % V2X message received (1) / lost (0), NaN between slots
  out.nf_fix   = nfu_log(2:end,:);               % NF fix used (1) / rejected by twin (0), NaN otherwise
  out.cal_step = cal_log(2:end,:);               % radar-aided calibration applied
  out.detect   = repmat({zeros(0,2)}, Nv-1, 1);  % twin: rows [time, masked index]
  out.nf_used  = 0; out.nf_rejected = 0;
  out.margin   = marg_log(2:end,:);              % uncertainty-aware spacing margin [m]
  out.sig_gap  = sig_log(2:end,:);               % fused filter's own gap std [m]
  if fused
    out.nf_used = nf_used; out.nf_rejected = nf_rej;
    if use_twin, for i = 2:Nv, out.detect{i-1} = tw{i}.detect; end, end
  end
end

function [s, P] = kf_upd(s, P, z, H, R)
  y  = z - H*s;
  Sx = H*P*H.' + R;
  K  = P*H.'/Sx;
  s  = s + K*y;
  P  = (eye(numel(s)) - K*H)*P;
  P  = (P + P.')/2;
end

function lost = packet_lost(L, tk, bad, uu)
  % uu: pre-drawn uniform (common random numbers) or [] to draw now
  switch L.type
    case 'none',  lost = false;
    case 'burst', lost = tk > L.burst(1) && tk < L.burst(2);
    case 'ge'
      if nargin < 4 || isempty(uu), uu = rand; end
      if bad, lost = uu < L.pl_bad; else, lost = uu < L.pl_good; end
    otherwise, error('unknown loss type');
  end
end

function bad = ge_next(L, bad, uu)
  if nargin < 3 || isempty(uu), uu = rand; end
  if bad, bad = ~(uu < L.p_bg); else, bad = uu < L.p_gb; end
end
