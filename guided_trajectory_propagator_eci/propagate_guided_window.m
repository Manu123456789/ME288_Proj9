function [R_I, V_I, m_I, R_T, V_T, time, acc, meta] = propagate_guided_window( ...
    R_I0, V_I0, m_I0, R_T0, V_T0, beta_T, tStart, tStop, dt, opts)
%PROPAGATE_GUIDED_WINDOW 13-state ECI guided interceptor + beta-target window.

    if nargin < 10, opts = struct(); end
    opts = defaultGuidedOpts(opts);

    y_curr = [R_I0(:); V_I0(:); m_I0; R_T0(:); V_T0(:)];
    fullGrid = (tStart:dt:tStop).';
    if fullGrid(end) < tStop - 1e-9, fullGrid(end+1, 1) = tStop; end

    time = []; Y_all = [];
    fuelEmpty = (m_I0 <= opts.m_dry);
    meta.terminated = false;
    meta.stopReason = 'WindowComplete';

    t_curr = tStart;
    while t_curr < tStop - 1e-9 && ~meta.terminated
        remGrid = fullGrid(fullGrid > t_curr + 1e-9);
        if isempty(remGrid), break; end
        tspan = [t_curr; remGrid];
        if numel(tspan) == 2
            tspan = [t_curr; 0.5*(t_curr + tspan(2)); tspan(2)];
        end

        odeOpts = odeset('RelTol', opts.RelTol, 'AbsTol', opts.AbsTol, ...
                         'MaxStep', opts.MaxStep, ...
                         'Events', @(t, y) guidedEvents(t, y, fuelEmpty, opts));

        [t_s, Y_s, ~, ~, ie] = ode45(@(t, y) guidedODE(t, y, beta_T, fuelEmpty, opts), ...
                                     tspan, y_curr, odeOpts);

        if ~isempty(time) && abs(t_s(1) - time(end)) < 1e-9
            t_s = t_s(2:end); Y_s = Y_s(2:end, :);
        end
        time  = [time; t_s];    %#ok<AGROW>
        Y_all = [Y_all; Y_s];   %#ok<AGROW>
        t_curr = time(end);
        y_curr = Y_all(end, :).';

        if ~isempty(ie)
            switch ie(end)
                case 1
                    meta.terminated = true;
                    meta.stopReason = 'Intercept_CPA';
                case 2
                    fuelEmpty = true;
                    y_curr(7) = opts.m_dry;
                case 3
                    meta.terminated = true;
                    meta.stopReason = 'InterceptorGroundImpact';
                case 4
                    meta.terminated = true;
                    meta.stopReason = 'TargetGroundImpact';
            end
        end
    end

    R_I = Y_all(:, 1:3);   V_I = Y_all(:, 4:6);   m_I = Y_all(:, 7);
    R_T = Y_all(:, 8:10);  V_T = Y_all(:, 11:13);

    % Post-pass telemetry on accepted rows only (matches propagate_traj convention)
    n = numel(time);
    acc.grav_I     = zeros(n, 3);  acc.drag_I     = zeros(n, 3);
    acc.drag_I_off = zeros(n, 3);  acc.man_aero   = zeros(n, 3);
    acc.man_thr    = zeros(n, 3);  acc.cmd        = zeros(n, 3);
    acc.grav_T     = zeros(n, 3);  acc.drag_T     = zeros(n, 3);
    acc.q_I        = zeros(n, 1);  acc.range      = zeros(n, 1);
    acc.Vc         = zeros(n, 1);  acc.omega_los  = zeros(n, 1);
    acc.throttle   = zeros(n, 1);

    for i = 1:n
        isDry = (m_I(i) <= opts.m_dry + 1e-9);
        [~, s] = guidedODE(time(i), Y_all(i, :).', beta_T, isDry, opts);
        acc.grav_I(i,:)     = s.a_Ig.';     acc.drag_I(i,:)     = s.a_Id.';
        acc.drag_I_off(i,:) = s.a_Id_off.'; acc.man_aero(i,:)   = s.a_aero.';
        acc.man_thr(i,:)    = s.a_thr.';    acc.cmd(i,:)        = s.a_cmd.';
        acc.grav_T(i,:)     = s.a_Tg.';     acc.drag_T(i,:)     = s.a_Td.';
        acc.q_I(i)          = s.q_I;        acc.range(i)        = s.range;
        acc.Vc(i)           = s.Vc;         acc.omega_los(i)    = s.omega_los;
        acc.throttle(i)     = s.throttle;
    end
end

function [dydt, s] = guidedODE(t, y, beta_T, fuelEmpty, opts)
    R_I = y(1:3);  V_I = y(4:6);  m_I = max(y(7), opts.m_dry);
    R_T = y(8:10); V_T = y(11:13);

    a_Ig = opts.gravityFcn(R_I, opts);
    a_Tg = opts.gravityFcn(R_T, opts);

    [q_I, V_rel_I]      = airProps(R_I, V_I, opts);
    [q_T, V_rel_T, U_T] = airProps(R_T, V_T, opts);

    if U_T > 1e-6 && beta_T > 0
        a_Td = -(q_T / beta_T) * (V_rel_T / U_T);
    else
        a_Td = zeros(3, 1);
    end

    % Baseline power-off drag (for APN feedforward & comparison)
    a_Id_off = opts.dragFcn(R_I, V_I, m_I, t, 0, 0, opts);

    % 1. Guidance (3D True PN + optional APN relative-drag feedforward)
    [a_cmd, Vc, w_los, rng] = pnGuidance(R_I, V_I, R_T, V_T, a_Ig + a_Id_off, a_Tg + a_Td, opts);

    % 2. Steering / Actuator (q-dependent aero + thruster divert)
    [a_aero, a_thr, throttle, mdot, CL_used] = steerActuator(a_cmd, V_rel_I, q_I, m_I, fuelEmpty, opts);

    % 3. Actual drag (includes power-on base-drag reduction & induced drag)
    a_Id = opts.dragFcn(R_I, V_I, m_I, t, throttle, CL_used, opts);

    dydt = [V_I;
            a_Ig + a_Id + a_aero + a_thr;
            mdot;
            V_T;
            a_Tg + a_Td];

    if nargout > 1
        s = struct('a_Ig', a_Ig, 'a_Id', a_Id, 'a_Id_off', a_Id_off, ...
                   'a_aero', a_aero, 'a_thr', a_thr, 'a_cmd', a_cmd, ...
                   'a_Tg', a_Tg, 'a_Td', a_Td, 'q_I', q_I, ...
                   'range', rng, 'Vc', Vc, 'omega_los', norm(w_los), ...
                   'throttle', throttle);
    end
end

function [a_cmd, Vc, w_los, r_mag] = pnGuidance(R_I, V_I, R_T, V_T, a_I_bal, a_T_tot, opts)
    r = R_T - R_I;
    v = V_T - V_I;
    r2 = dot(r, r);
    r_mag = sqrt(r2);
    if r_mag < 1e-3
        a_cmd = zeros(3,1); Vc = 0; w_los = zeros(3,1); return;
    end
    r_hat = r / r_mag;
    Vc    = -dot(r, v) / r_mag;
    w_los = cross(r, v) / r2;

    if Vc <= 0
        a_cmd = zeros(3,1); return;
    end

    a_cmd = opts.N_pn * Vc * cross(w_los, r_hat);
    if opts.useAPN
        da = a_T_tot - a_I_bal;
        a_cmd = a_cmd + 0.5 * opts.N_pn * (da - dot(da, r_hat)*r_hat);
    end
end

function [a_aero, a_thr, throttle, mdot, CL_used] = steerActuator(a_cmd, V_rel, q, m_I, fuelEmpty, opts)
    a_aero = zeros(3,1); CL_used = 0;
    U = norm(V_rel);

    % High-q aerodynamic lateral steering (orthogonal to V_rel, zero propellant)
    if opts.allowAeroSteer && U > 1.0 && q > opts.q_aero_min
        v_hat = V_rel / U;
        a_perp = a_cmd - dot(a_cmd, v_hat) * v_hat;
        a_aero_max = min(q * (opts.S_ref / m_I) * opts.CL_max, opts.a_struct_max);
        mag = norm(a_perp);
        if mag > 1e-9
            a_aero = a_perp * min(1.0, a_aero_max / mag);
            CL_used = norm(a_aero) / max(q * (opts.S_ref / m_I), 1e-9);
        end
    end

    % Thruster covers residual command (full authority in thin air, burns mass)
    a_rem = a_cmd - a_aero;
    if ~fuelEmpty && opts.T_max > 0
        a_thr_max = min(opts.T_max / m_I, max(0, opts.a_struct_max - norm(a_aero)));
        mag = norm(a_rem);
        if mag > 1e-9
            a_thr = a_rem * min(1.0, a_thr_max / mag);
        else
            a_thr = zeros(3,1);
        end
        T_mag = norm(a_thr) * m_I;
        throttle = min(1.0, T_mag / opts.T_max);
        mdot = -T_mag / (opts.Isp * opts.g0);
    else
        a_thr = zeros(3,1); throttle = 0; mdot = 0;
    end
end

function [value, isterminal, direction] = guidedEvents(~, y, fuelEmpty, opts)
    r = y(8:10) - y(1:3);
    v = y(11:13) - y(4:6);
    v_cpa  = dot(r, v);
    v_fuel = fuelEmpty + (~fuelEmpty) * (y(7) - opts.m_dry);
    value      = [v_cpa; v_fuel; norm(y(1:3)) - opts.R_earth; norm(y(8:10)) - opts.R_earth];
    isterminal = [1;     1;      1;                           1];
    direction  = [1;    -1;     -1;                          -1];
end

function [q, V_rel, U, M, H] = airProps(R, V, opts)
    H = max(0, norm(R) - opts.R_earth);
    [rho, a_s] = opts.atmosFcn(H);
    V_rel = V - cross(opts.omegaE, R);
    U = norm(V_rel);
    M = U / a_s;
    q = 0.5 * rho * U^2;
end

function opts = defaultGuidedOpts(opts)
    d.mu              = 3.986004418e14;
    d.R_earth         = 6378137.0;
    d.J2              = 1.08262668e-3;
    d.omegaE          = [0; 0; 7.292115e-5];
    d.g0              = 9.80665;
    d.m0              = 160;
    d.m_dry           = 105;
    d.S_ref           = 0.08;
    d.T_max           = 16000;
    d.Isp             = 260;
    d.a_struct_max    = 20 * 9.80665;
    d.allowAeroSteer  = true;      % Set false for thruster-only steering
    d.q_aero_min      = 2e3;
    d.CL_max          = 1.2;
    d.k_induced       = 0.18;
    d.powerOnDragFrac = 0.25;      % Base drag reduction at full thrust
    d.N_pn            = 4.0;
    d.useAPN          = true;
    d.RelTol          = 1e-9;
    d.AbsTol          = [1e-3*ones(3,1); 1e-4*ones(3,1); 1e-4; 1e-3*ones(3,1); 1e-4*ones(3,1)];
    d.MaxStep         = 0.25;
    d.gravityFcn      = @defaultGravityJ2;
    d.atmosFcn        = @defaultAtmosUS76;
    d.dragFcn         = @defaultInterceptorDrag;

    f = fieldnames(d);
    for i = 1:numel(f)
        if ~isfield(opts, f{i}), opts.(f{i}) = d.(f{i}); end
    end
end

function a_g = defaultGravityJ2(R, opts)
    r = norm(R); z2 = (R(3)/r)^2; jf = 1.5*opts.J2*(opts.R_earth/r)^2;
    a_g = -(opts.mu/r^3)*[R(1)*(1+jf*(1-5*z2)); R(2)*(1+jf*(1-5*z2)); R(3)*(1+jf*(3-5*z2))];
end

function [rho, a_s] = defaultAtmosUS76(H)
    h_km = max(0, H/1000);
    h_b = [0,11,20,32,47,51,71,86];
    rho_b = [1.225,0.3639,0.08803,0.01322,1.427e-3,8.616e-4,6.42e-5,6.96e-6];
    H_s = [8.42,6.34,6.55,6.98,7.90,7.40,6.40,5.90];
    T_b = [288.15,216.65,216.65,228.65,270.65,270.65,214.65,186.95];
    idx = find(h_km >= h_b, 1, 'last');
    rho = rho_b(idx)*exp(-(h_km - h_b(idx))/H_s(idx));
    if idx < numel(h_b)
        T = T_b(idx) + (h_km - h_b(idx))/(h_b(idx+1)-h_b(idx))*(T_b(idx+1)-T_b(idx));
    else
        T = T_b(end);
    end
    a_s = sqrt(1.4*287.05*T);
end

function [a_drag, CD_eff] = defaultInterceptorDrag(R, V, m, ~, throttle, CL_used, opts)
    [q, V_rel, U, M] = airProps(R, V, opts);
    CD0 = 0.22 + 0.28*exp(-((M - 1.15)/0.45)^2) + 0.14/(1 + 0.35*M^2);
    CD_eff = max(0.05, CD0*(1 - throttle*opts.powerOnDragFrac) + opts.k_induced*CL_used^2);
    if U > 1e-6
        a_drag = -q * (opts.S_ref / m) * CD_eff * (V_rel / U);
    else
        a_drag = zeros(3, 1);
    end
end
