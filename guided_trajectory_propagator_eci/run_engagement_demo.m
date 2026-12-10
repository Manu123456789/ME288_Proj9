%% ECI Windowed Guided Engagement Demonstrator (Built on propagate_traj)
clear; clc; close all;

% --- 1. Configuration (drop in your Gravity / Atmos / Drag handles here) ---
opts = struct();
opts.m0              = 160;      % kg
opts.m_dry           = 105;      % kg
opts.S_ref           = 0.08;     % m^2
opts.T_max           = 16000;    % N
opts.Isp             = 260;      % s
opts.allowAeroSteer  = true;     % Shifts from aero (high q) to thruster (low q)
opts.powerOnDragFrac = 0.25;     % Base drag reduction under thrust
opts.N_pn            = 4.0;
opts.useAPN          = true;

dt     = 0.1;                    % Reporting spacing [s]
t_end  = 45;                     % Max propagation horizon [s]
R_E    = 6378137.0;
omegaE = [0; 0; 7.292115e-5];

% --- 2. Ground-Truth Target Track in ECI (uses propagate_traj with beta) ---
R_T0 = [R_E + 56e3; 80e3; 18e3];                                  % ECI [m]
V_T0 = [-620; -1550; -220] + cross(omegaE, R_T0);                 % ECI [m/s]
beta_T_true = 1800;                                               % kg/m^2

tgtOpts = opts; tgtOpts.beta = beta_T_true;
[R_T_truth, V_T_truth, t_truth] = propagate_traj(R_T0, V_T0, 0, t_end, dt, tgtOpts);

% Initial interceptor ECI state (deliberately aimed off-axis in Z so shift is clear)
R_I0 = [R_E + 18e3; 0; 0];
V_I0 = [780; 1450; 80] + cross(omegaE, R_I0);

% --- 3. Periodic Updates (pure ECI now; set .frame='ECEF' when needed) ---
t_upd    = [0,    6,    12,   18,   23];
pos_bias = [1100, 480,  180,  45,   0 ];   % Decaying target track error [m]
vel_bias = [55,   22,   8,    2,    0 ];   % Decaying target velocity error [m/s]
beta_est = [1250, 1480, 1650, 1760, 1800]; % Converging target beta estimate

updates = struct('t', {}, 'frame', {}, 'R_T', {}, 'V_T', {}, 'beta_T', {}, ...
                 'hasObjUpdate', {}, 'R_I', {}, 'V_I', {});
for k = 1:numel(t_upd)
    tk = t_upd(k);
    u.t      = tk;
    u.frame  = 'ECI'; % Switch to 'ECEF' later; outer loop calls ecef2eci()
    u.R_T    = interp1(t_truth, R_T_truth, tk).' + [0.3; -0.4; 0.86] * pos_bias(k);
    u.V_T    = interp1(t_truth, V_T_truth, tk).' + [0.2;  0.5; -0.84] * vel_bias(k);
    u.beta_T = beta_est(k);
    u.hasObjUpdate = (k == 1); % Set true on later k to simulate mid-course object nav re-seed
    u.R_I    = R_I0;
    u.V_I    = V_I0;
    updates(k) = u;
end

% --- 4. Outer Window Loop (Matches Reseeded Window Structure) ---
R_I_curr = R_I0;  V_I_curr = V_I0;  m_I_curr = opts.m0;
sim.t = []; sim.R_I = []; sim.V_I = []; sim.m_I = []; sim.R_T = []; sim.V_T = [];
sim.acc = struct();
sim.ballistic = struct('t_update', {}, 't', {}, 'R_I', {});
sim.updates   = struct('t', {}, 'R_I', {}, 'R_T', {}, 'reseeded', {});
sim.stopReason = 'TimeSpanComplete';

for k = 1:numel(updates)
    u = updates(k);
    tStart = u.t;
    if k < numel(updates)
        tStop = min(updates(k+1).t, t_end);
    else
        tStop = t_end;
    end
    if tStop <= tStart + 1e-9, continue; end

    % Frame conversion hook (no-op when u.frame == 'ECI')
    if strcmpi(u.frame, 'ECEF')
        [R_T_curr, V_T_curr] = ecef2eci(u.R_T, u.V_T, tStart, omegaE);
    else
        R_T_curr = u.R_T(:); V_T_curr = u.V_T(:);
    end

    reseeded = false;
    if u.hasObjUpdate
        if strcmpi(u.frame, 'ECEF')
            [R_I_curr, V_I_curr] = ecef2eci(u.R_I, u.V_I, tStart, omegaE);
        else
            R_I_curr = u.R_I(:); V_I_curr = u.V_I(:);
        end
        reseeded = true;
    end

    sim.updates(end+1) = struct('t', tStart, 'R_I', R_I_curr.', 'R_T', R_T_curr.', 'reseeded', reseeded); %#ok<SAGROW>

    % Ballistic shadow track from this update state using propagate_traj directly
    balOpts = opts; balOpts.m0 = m_I_curr;
    [Rb, ~, tb] = propagate_traj(R_I_curr, V_I_curr, tStart, t_end, dt, balOpts);
    sim.ballistic(end+1) = struct('t_update', tStart, 't', tb, 'R_I', Rb); %#ok<SAGROW>

    % Guided engagement window
    [Ri, Vi, mi, Rt, Vt, tw, acc_w, meta] = propagate_guided_window( ...
        R_I_curr, V_I_curr, m_I_curr, R_T_curr, V_T_curr, u.beta_T, tStart, tStop, dt, opts);

    % Stitch window history (drop duplicate boundary row unless object was re-seeded)
    idx = 1;
    if ~isempty(sim.t) && abs(tw(1) - sim.t(end)) < 1e-9 && ~reseeded
        idx = 2;
    end
    sim.t   = [sim.t;   tw(idx:end)];
    sim.R_I = [sim.R_I; Ri(idx:end, :)];
    sim.V_I = [sim.V_I; Vi(idx:end, :)];
    sim.m_I = [sim.m_I; mi(idx:end)];
    sim.R_T = [sim.R_T; Rt(idx:end, :)];
    sim.V_T = [sim.V_T; Vt(idx:end, :)];
    sim.acc = appendStructFields(sim.acc, acc_w, idx);

    % Carry state to next window
    R_I_curr = sim.R_I(end, :).';
    V_I_curr = sim.V_I(end, :).';
    m_I_curr = sim.m_I(end);

    if meta.terminated
        sim.stopReason = meta.stopReason;
        break;
    end
end

sim.R_T_truth    = R_T_truth;
sim.t_truth      = t_truth;
sim.t_final      = sim.t(end);
sim.missDistance = norm(sim.R_T(end,:) - sim.R_I(end,:));
sim.opts         = opts;

fprintf('=== ECI Engagement Summary ===\n');
fprintf('Stop Reason    : %s\n', sim.stopReason);
fprintf('Final Time     : %.2f s\n', sim.t_final);
fprintf('Miss Distance  : %.2f m\n', sim.missDistance);
fprintf('Propellant Used: %.2f kg / %.1f kg\n', opts.m0 - sim.m_I(end), opts.m0 - opts.m_dry);

% --- 5. Launch Standalone Plotting Script ---
plot_engagement_eci(sim);

function S = appendStructFields(S, W, startIdx)
    f = fieldnames(W);
    for i = 1:numel(f)
        chunk = W.(f{i})(startIdx:end, :);
        if isfield(S, f{i}), S.(f{i}) = [S.(f{i}); chunk];
        else, S.(f{i}) = chunk; end
    end
end
