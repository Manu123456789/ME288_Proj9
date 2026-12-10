function plot_engagement_eci(sim)
%PLOT_ENGAGEMENT_ECI Pure-ECI 3D ballistic-vs-guided shift & GNC telemetry plots.

    t  = sim.t;
    ac = sim.acc;
    g0 = 9.80665;
    t_u = [sim.updates.t].';

    %% ==================== FIGURE 1: 3D ECI BALLISTIC VS GUIDED ====================
    figure('Name', '3D ECI Guided vs Ballistic Branches', 'Color', 'w', 'Position', [70 80 1060 680]);
    hold on; grid on; box on;

    % Ballistic shadow branches from each update (clipped at t_final)
    nB = numel(sim.ballistic);
    cmap = flipud(parula(max(nB + 1, 3)));
    for k = 1:nB
        b = sim.ballistic(k);
        mask = b.t <= sim.t_final + 1e-6;
        if nnz(mask) < 2, continue; end
        Rb = b.R_I(mask, :) / 1000; % ECI [km]

        plot3(Rb(:,1), Rb(:,2), Rb(:,3), '--', 'LineWidth', 1.4, 'Color', cmap(k,:), ...
              'DisplayName', sprintf('Ballistic from Update %d (t = %.0fs)', k, b.t_update));
        % Hollow marker at ballistic endpoint (t = t_final)
        plot3(Rb(end,1), Rb(end,2), Rb(end,3), 'o', 'MarkerSize', 6, ...
              'Color', cmap(k,:), 'LineWidth', 1.3, 'HandleVisibility', 'off');
    end

    % Guided interceptor & propagated target in ECI [km]
    RI_km = sim.R_I / 1000;
    RT_km = sim.R_T / 1000;
    plot3(RI_km(:,1), RI_km(:,2), RI_km(:,3), '-', 'Color', [0.05 0.35 0.42], ...
          'LineWidth', 2.8, 'DisplayName', 'Guided Interceptor (ECI)');
    plot3(RT_km(:,1), RT_km(:,2), RT_km(:,3), '-', 'Color', [0.80 0.20 0.15], ...
          'LineWidth', 2.4, 'DisplayName', 'Propagated Target (\beta-model)');

    % Optional truth target overlay if present
    if isfield(sim, 'R_T_truth')
        maskT = sim.t_truth <= sim.t_final + 1e-6;
        RTtr = sim.R_T_truth(maskT, :) / 1000;
        plot3(RTtr(:,1), RTtr(:,2), RTtr(:,3), ':', 'Color', [0.45 0.10 0.10], ...
              'LineWidth', 1.4, 'DisplayName', 'Target Truth Reference');
    end

    % Update markers
    R_Iu = vertcat(sim.updates.R_I) / 1000;
    R_Tu = vertcat(sim.updates.R_T) / 1000;
    scatter3(R_Iu(:,1), R_Iu(:,2), R_Iu(:,3), 55, [0.05 0.35 0.42], 'filled', ...
             'DisplayName', 'Update Epoch (Interceptor)');
    scatter3(R_Tu(:,1), R_Tu(:,2), R_Tu(:,3), 45, [0.80 0.20 0.15], 'd', 'filled', ...
             'DisplayName', 'Update Epoch (Target)');

    % Final CPA / Intercept marker
    plot3(RI_km(end,1), RI_km(end,2), RI_km(end,3), 'p', 'MarkerSize', 16, ...
          'MarkerFaceColor', [0.95 0.75 0.10], 'MarkerEdgeColor', 'k', ...
          'DisplayName', sprintf('CPA / Intercept (Miss = %.1f m)', sim.missDistance));

    xlabel('X_{ECI} [km]'); ylabel('Y_{ECI} [km]'); zlabel('Z_{ECI} [km]');
    ax = gca; ax.XAxis.Exponent = 0; ax.YAxis.Exponent = 0; ax.ZAxis.Exponent = 0;
    title(sprintf('3D ECI Trajectory: Guided Shift vs. Ballistic Branches (%s at t = %.2f s)', ...
                  strrep(sim.stopReason, '_', ' '), sim.t_final));
    legend('Location', 'best');
    view([125, 22]);
    axis vis3d;

    %% ==================== FIGURE 2: GNC & STEERING TELEMETRY ====================
    figure('Name', 'Guidance, q-Steering & Drag Telemetry', 'Color', 'w', 'Position', [120 60 1140 700]);
    tl = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, '13-State ECI Engagement Telemetry');

    % Tile 1: Range & Closing Speed
    nexttile; hold on; grid on;
    yyaxis left;  plot(t, ac.range / 1000, 'LineWidth', 2); ylabel('Range [km]');
    yyaxis right; plot(t, ac.Vc, '--', 'LineWidth', 1.6);  ylabel('Closing Speed V_c [m/s]');
    markUpdates(t_u); xlabel('Time [s]'); title('Intercept Kinematics');
    legend({'Range', 'Closing Speed'}, 'Location', 'best');

    % Tile 2: Steering Authority Split (Aero vs Thruster)
    nexttile; hold on; grid on;
    plot(t, vecnorm(ac.cmd,      2, 2)/g0, 'k:', 'LineWidth', 1.6, 'DisplayName', 'Commanded (PN/APN)');
    plot(t, vecnorm(ac.man_aero, 2, 2)/g0, 'Color', [0.15 0.55 0.45], 'LineWidth', 2, 'DisplayName', 'Aero Steering (q-dep)');
    plot(t, vecnorm(ac.man_thr,  2, 2)/g0, 'Color', [0.85 0.33 0.10], 'LineWidth', 2, 'DisplayName', 'Thruster Divert');
    markUpdates(t_u); xlabel('Time [s]'); ylabel('Maneuver Accel [g]');
    title('Decoupled Steering: Aero vs. Thruster'); legend('Location', 'best');

    % Tile 3: Dynamic Pressure & Mass Depletion
    nexttile; hold on; grid on;
    yyaxis left;  plot(t, ac.q_I / 1000, 'LineWidth', 2); ylabel('Dynamic Pressure q [kPa]');
    yyaxis right; plot(t, sim.m_I, 'LineWidth', 2);
    yline(sim.opts.m_dry, 'r:', 'Dry Mass', 'LabelHorizontalAlignment', 'left');
    ylabel('Interceptor Mass [kg]');
    markUpdates(t_u); xlabel('Time [s]'); title('Dynamic Pressure Regime & Propellant');
    legend({'Dynamic Pressure q', 'Mass m_I'}, 'Location', 'best');

    % Tile 4: Drag Reduction & LOS Rate
    nexttile; hold on; grid on;
    yyaxis left;
    plot(t, vecnorm(ac.drag_I_off, 2, 2)/g0, '--', 'LineWidth', 1.4, 'DisplayName', 'Power-Off Drag');
    plot(t, vecnorm(ac.drag_I,     2, 2)/g0, '-',  'LineWidth', 2.0, 'DisplayName', 'Actual Drag (Power-On/Induced)');
    ylabel('Drag Deceleration [g]');
    yyaxis right;
    plot(t, rad2deg(ac.omega_los), '-.', 'LineWidth', 1.6, 'DisplayName', '|\Omega_{LOS}|');
    ylabel('LOS Rotation Rate [deg/s]');
    markUpdates(t_u); xlabel('Time [s]'); title('Drag Effects & LOS Rate Nulling');
    legend('Location', 'best');
end

function markUpdates(t_u)
    for k = 2:numel(t_u)
        xline(t_u(k), ':', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off');
    end
end
