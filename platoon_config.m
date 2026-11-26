function cfg = platoon_config()
% PLATOON_CONFIG  Default parameters for platoon_sim.m (edit here, not in the sim).
% Values marked PLACEHOLDER must be replaced with a cited source before publishing.

  %% Simulation / vehicle
  cfg.dt  = 0.01;          % [s]
  cfg.T   = 40;            % [s]
  cfg.Nv  = 6;             % vehicles incl. leader
  cfg.tau = 0.4;           % actuator lag [s]
  cfg.umin = -8; cfg.umax = 3;   % accel limits [m/s^2]
  cfg.v0  = 25;            % initial speed [m/s]

  %% Spacing policy + controller (Ploeg et al., IEEE T-CST 2014 structure)
  %  e_i = gap_i - (r + h v_i);  h*du_i/dt = -u_i + kp e_i + kd de_i/dt + u_ff
  cfg.r  = 2.0;            % standstill distance [m]
  cfg.h  = 0.6;            % time headway [s]
  cfg.kp = 0.2;
  cfg.kd = 0.7;
  cfg.ff_timeout = 0.5;    % [s] drop feedforward when the CAM is older than this
  % Gains used when NO feedforward is available (ACC baseline and the CACC
  % fallback after ff_timeout). CACC gains are soft because they rely on the
  % feedforward; without it the follower needs much stiffer feedback.
  cfg.kp_acc = 1.5;
  cfg.kd_acc = 2.0;

  %% V2X packets (CAM/BSM)
  cfg.Tg    = 0.1;         % packet period [s] (10 Hz)
  cfg.lat_c = 0.02;        % packet latency [s]

  %% Packet loss: 'none' | 'burst' | 'ge' (Gilbert-Elliott, per link)
  cfg.loss.type  = 'none';
  cfg.loss.burst = [10 11];          % [s] window for 'burst' (all links)
  cfg.loss.p_gb  = 0.05;             % P(good->bad) per packet       PLACEHOLDER
  cfg.loss.p_bg  = 0.30;             % P(bad->good) per packet       PLACEHOLDER
  cfg.loss.pl_good = 0.01;           % loss prob in good state
  cfg.loss.pl_bad  = 0.90;           % loss prob in bad state

  %% GNSS (relative positioning via CAM)
  %  Error = common-mode part (shared by nearby receivers, cancels in the gap)
  %        + receiver-specific part (does NOT cancel).
  cfg.gnss.sig_common = 1.5;   % [m] standalone-level common error
  cfg.gnss.corr_common = 60;   % [s]
  cfg.gnss.sig_rel  = 0.5;     % [m] std of the GAP error (code DGNSS ~0.5 m; RTK ~0.02 m)
  cfg.gnss.corr_rel = 2;       % [s]

  %% Radar (Continental ARS408-21 class)  PLACEHOLDER: re-check against the PDF datasheet
  cfg.radar.Tr    = 0.072;     % cycle [s]
  cfg.radar.lat   = 0.072;     % latency [s] (one cycle)
  cfg.radar.sig_r = 0.10;      % range std, near range [m]
  cfg.radar.sig_v = 0.1/3.6;   % range-rate std [m/s]

  %% Near-field sidelink array (Decarli et al., JSAC 2024)
  cfg.nf.fc  = 5.9e9;
  cfg.nf.lam = 299792458/cfg.nf.fc;
  cfg.nf.Ka  = 41;
  x = (0:cfg.nf.Ka-1)*cfg.nf.lam/2;  cfg.nf.x = x - mean(x);
  cfg.nf.Mp  = 2; cfg.nf.Np = 120; cfg.nf.eta = 10^(6/10);
  cfg.nf.margin_dB = 10;       % PLACEHOLDER link margin
  cfg.nf.sig_cal = 0.0;        % per-element phase calibration error std [rad] PLACEHOLDER
  cfg.nf.theta = 0;            % straight-line platoon
  cfg.nf.n_gn  = 2;            % Gauss-Newton refinements after the quadratic fit
  cfg.nf.Apinv = pinv([cfg.nf.x(:) cfg.nf.x(:).^2]);

  %% ---------------------------------------------------------------------
  %% v4 additions. Every default below is "off", so v3 results reproduce.
  %% ---------------------------------------------------------------------

  %% Odometry: speed-sensor scale error of each car (affects own speed, the speed
  %  reported in the CAM and dead reckoning)
  cfg.odo_bias = 0;            % std of the per-vehicle scale error [-]   PLACEHOLDER (v4 uses 0.002)

  %% Radar impairments
  cfg.radar.bias   = 0;        % std of a fixed per-vehicle range bias [m]   PLACEHOLDER (v4 uses 0.03)
  cfg.radar.outage = [];       % [t0 t1]: all radars blind (fog, blinding); [] = never

  %% Array impairments on top of the fixed calibration error nf.sig_cal
  cfg.nf.drift_deg = 0;        % random-walk drift of each element's phase per packet [deg]
  cfg.nf.fault     = [];       % [t vehicle element jump_deg]: one element's phase jumps (hardware fault);
                               % vehicle counts the leader as 1, element is 1..Ka

  %% Fused gap filter: Kalman filter on [gap; relative speed; relative accel]
  %  Used by 'dcacc', 'nf_radar', 'nf_radar_twin', 'nf_radar_twin_cal'.
  cfg.fus.sig_jerk = 3;        % relative jerk std of the motion model [m/s^3]
  cfg.fus.sig_vcam = 0.05;     % std of the speed reported in the CAM [m/s]
  cfg.fus.sig_acam = 0.1;      % std of the acceleration reported in the CAM [m/s^2]
  cfg.fus.R_floor  = 0.02;     % floor added to the near-field gap std [m]
  cfg.fus.t_nf     = 3;        % [s] near-field gap not used before this (twin warm-up)
  cfg.fus.q_ref    = 0.0025;   % process noise of the radar-only reference filter [m^2/s]
  cfg.fus.q_odo    = 0;        % gap random-walk density per unit own speed [1/sqrt(s)]: makes the filter's
                               % gap variance grow with distance driven on odometry (speedometer scale
                               % error). 0 = off (v4 results). v5 uses 0.004.

  %% Random numbers
  cfg.crn = false;             % true: common random numbers. Packet losses, phase drift, phase noise and
                               % radar noise are drawn up front from the seed, so every sensing scheme sees
                               % exactly the same losses and noise in a given run (fair comparison).
                               % false: draw on the fly (reproduces v3/v4 results).

  %% Uncertainty-aware spacing (fused schemes only)
  %  desired gap = r + h*v + m(t)
  %  m -> min(mmax, kappa*sigma_gap + h_fb*v*[in ACC fallback]), rising at most rate_up, falling at most rate
  %  sigma_gap is the fused filter's own gap std: it grows when radar is lost, packets are lost
  %  or the twin rejects near-field fixes, and shrinks when good measurements arrive.
  %  The h_fb term adds headway while the car has neither feedforward nor radar (ACC fallback),
  %  because ACC needs a much larger headway than CACC to stay string-stable.
  cfg.adapt.kappa   = 0;       % margin in filter std's (0 = off; v5 uses 3)
  cfg.adapt.h_fb    = 0;       % [s] extra headway in ACC fallback (0 = off; v5 uses 0.8)
  cfg.adapt.rate_up = 1.0;     % [m/s] max rate at which the margin grows
  cfg.adapt.rate    = 0.5;     % [m/s] max rate at which the margin shrinks (keeps closing gentle)
  cfg.adapt.mmax    = 5;       % [m] cap on the margin

  %% Digital twin of each follower's antenna array (twin_init.m / twin_step.m)
  cfg.twin.drift_deg = 0.01;   % bias drift per packet the twin allows for [deg]
  cfg.twin.ref_k0    = 0.15;   % radar-aided calibration gain at start-up ...
  cfg.twin.ref_k     = 0.01;   % ... and in steady state
  cfg.twin.ref_tau   = 3;      % [s] decay time of the start-up gain
  cfg.twin.ref_Pmax  = 4e-3;   % [m^2] use the radar as reference only once its filter has settled
  cfg.twin.ref_dref  = 15;     % [m] reference gain scaled by min(1, (gap/ref_dref)^2): a radar bias
                               % learned at gap d0 becomes (d/d0)^2 larger at gap d, so short-gap
                               % references are down-weighted

  %% Leader manoeuvre: 'brake' | 'stopgo'
  cfg.scenario = 'stopgo';
end
