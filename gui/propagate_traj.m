function [R, V, time, acc_grav, acc_drag] = propagate_traj(R0, V0, tStart, tStop, dt, opts)
%PROPAGATE_TRAJ 6-state ECI ballistic propagator for one window [tStart, tStop].
%
%   [R, V, time, acc_grav, acc_drag] = propagate_traj(R0, V0, tStart, tStop, dt)
%   [R, V, time, acc_grav, acc_drag] = propagate_traj(..., opts)
%
%   Set opts.beta > 0 [kg/m^2] to propagate a ballistic-coefficient target;
%   otherwise uses opts.dragFcn (interceptor aero model).

    if nargin < 6, opts = struct(); end
    opts = defaultPropOpts(opts);

    y0 = [R0(:); V0(:)];
    tspan = buildTspan(tStart, tStop, dt);

    odeOpts = odeset('RelTol', opts.RelTol, ...
                     'AbsTol', opts.AbsTol(1:6), ...
                     'MaxStep', opts.MaxStep, ...
                     'Events', @(t, y) groundEvent(t, y, opts));

    [time, Y] = ode45(@(t, y) ballisticODE(t, y, opts), tspan, y0, odeOpts);

    R = Y(:, 1:3);
    V = Y(:, 4:6);

    % Compute clean ECI accelerations on accepted output rows
    n = numel(time);
    acc_grav = zeros(n, 3);
    acc_drag = zeros(n, 3);
    for i = 1:n
        [~, ag, ad] = ballisticODE(time(i), Y(i, :).', opts);
        acc_grav(i, :) = ag.';
        acc_drag(i, :) = ad.';
    end
end

function [dydt, a_grav, a_drag] = ballisticODE(t, y, opts)
    R = y(1:3);
    V = y(4:6);
    a_grav = opts.gravityFcn(R, opts);

    if isfield(opts, 'beta') && ~isempty(opts.beta) && opts.beta > 0
        % Target beta-based drag: beta = m / (CD * S_ref) [kg/m^2]
        [q, V_rel, U] = evalAir(R, V, opts);
        if U > 1e-6
            a_drag = -(q / opts.beta) * (V_rel / U);
        else
            a_drag = zeros(3, 1);
        end
    else
        % Interceptor power-off ballistic drag
        a_drag = opts.dragFcn(R, V, opts.m0, t, 0, 0, opts);
    end
    dydt = [V; a_grav + a_drag];
end

function [value, isterminal, direction] = groundEvent(~, y, opts)
    value = norm(y(1:3)) - opts.R_earth;
    isterminal = 1;
    direction = -1;
end

function tspan = buildTspan(tStart, tStop, dt)
    tspan = (tStart:dt:tStop).';
    if tspan(end) < tStop - 1e-9
        tspan(end+1, 1) = tStop;
    end
    if numel(tspan) == 2 && (tStop - tStart) > 1e-9
        tspan = [tStart; 0.5*(tStart + tStop); tStop];
    end
end

function [q, V_rel, U, M, H] = evalAir(R, V, opts)
    H = max(0, norm(R) - opts.R_earth);
    [rho, a_s] = opts.atmosFcn(H);
    V_rel = V - cross(opts.omegaE, R);
    U = norm(V_rel);
    M = U / a_s;
    q = 0.5 * rho * U^2;
end

function opts = defaultPropOpts(opts)
    d.mu              = 3.986004418e14;         % WGS-84 GM [m^3/s^2]
    d.R_earth         = 6378137.0;              % WGS-84 radius [m]
    d.J2              = 1.08262668e-3;          % Earth J2
    d.omegaE          = [0; 0; 7.292115e-5];    % WGS-84 Earth rate [rad/s]
    d.g0              = 9.80665;                % [m/s^2]
    d.m0              = 160;                    % [kg]
    d.S_ref           = 0.08;                   % [m^2]
    d.k_induced       = 0.18;
    d.powerOnDragFrac = 0.25;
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
    r = norm(R);
    z2 = (R(3) / r)^2;
    jf = 1.5 * opts.J2 * (opts.R_earth / r)^2;
    a_g = -(opts.mu / r^3) * [R(1)*(1 + jf*(1 - 5*z2));
                              R(2)*(1 + jf*(1 - 5*z2));
                              R(3)*(1 + jf*(3 - 5*z2))];
end

function [rho, a_s] = defaultAtmosUS76(H)
    h_km  = max(0, H / 1000);
    h_b   = [0, 11, 20, 32, 47, 51, 71, 86];
    rho_b = [1.225, 0.3639, 0.08803, 0.01322, 1.427e-3, 8.616e-4, 6.42e-5, 6.96e-6];
    H_s   = [8.42, 6.34, 6.55, 6.98, 7.90, 7.40, 6.40, 5.90];
    T_b   = [288.15, 216.65, 216.65, 228.65, 270.65, 270.65, 214.65, 186.95];
    idx = find(h_km >= h_b, 1, 'last');
    rho = rho_b(idx) * exp(-(h_km - h_b(idx)) / H_s(idx));
    if idx < numel(h_b)
        T = T_b(idx) + (h_km - h_b(idx))/(h_b(idx+1) - h_b(idx)) * (T_b(idx+1) - T_b(idx));
    else
        T = T_b(end);
    end
    a_s = sqrt(1.4 * 287.05 * T);
end

function [a_drag, CD_eff] = defaultInterceptorDrag(R, V, m, ~, throttle, CL_used, opts)
    [q, V_rel, U, M] = evalAir(R, V, opts);
    CD0 = 0.22 + 0.28*exp(-((M - 1.15)/0.45)^2) + 0.14/(1 + 0.35*M^2);
    CD_eff = max(0.05, CD0*(1 - throttle*opts.powerOnDragFrac) + opts.k_induced*CL_used^2);
    if U > 1e-6
        a_drag = -q * (opts.S_ref / m) * CD_eff * (V_rel / U);
    else
        a_drag = zeros(3, 1);
    end
end
