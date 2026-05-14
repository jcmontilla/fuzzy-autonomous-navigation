function plotResults(results, params)
% PLOTRESULTS  
% Genera el panel de análisis posterior a la simulación.
% El dashboard resume el comportamiento del controlador difuso:
%   - trayectoria recorrida
%   - distancia al obstáculo más cercano
%   - evolución del heading
%   - métricas globales de navegación
%
% Este análisis permite evaluar estabilidad, suavidad de trayectoria,
% eficiencia de ruta y desempeño del sistema de evasión.

    traj = results.trajectory;
    N    = results.iterations;
    t    = (1:N)';

    fig = figure('Name', 'Post-Simulation Analysis Dashboard', ...
                 'Color', [0.08 0.08 0.12], 'NumberTitle', 'off', ...
                 'Position', [100 80 1100 750]);

    panelBG  = [0.08 0.08 0.12];
    axColor  = [0.13 0.13 0.20];
    txtColor = [0.85 0.85 0.90];
    gridC    = [0.2 0.2 0.3];

    %% Panel 1 — Trajectory map
    ax1 = subplot(2,2,1);
    set(ax1, 'Color', axColor, 'XColor', txtColor, 'YColor', txtColor, ...
             'GridColor', gridC, 'GridAlpha', 0.4);
    hold(ax1, 'on'); grid(ax1, 'on');

    % Color trajectory by iteration (time-coded)
    for i = 2:size(traj,1)
        c = [0.2 + 0.6*(i/size(traj,1)), 0.5, 1 - 0.6*(i/size(traj,1))];
        plot(ax1, traj(i-1:i,1), traj(i-1:i,2), '-', 'Color', c, 'LineWidth', 1.5);
    end

    % Obstacles and destination
    obs  = params.obstacles;
    dest = params.destination;
    for i = 1:size(obs,1)
        plot(ax1, obs(i,1), obs(i,2), 'rx', 'MarkerSize', 12, 'LineWidth', 2.5);
    end
    plot(ax1, dest(1), dest(2), 'gp', 'MarkerSize', 14, 'MarkerFaceColor', 'g');
    plot(ax1, traj(1,1), traj(1,2), 'wo', 'MarkerSize', 8, 'MarkerFaceColor', 'w');

    title(ax1, 'Trayectoria (color = tiempo)', 'Color', txtColor, 'FontWeight', 'bold');
    xlabel(ax1, 'X (m)', 'Color', txtColor); ylabel(ax1, 'Y (m)', 'Color', txtColor);

    %% Panel 2 — Distance to obstacle
    ax2 = subplot(2,2,2);
    set(ax2, 'Color', axColor, 'XColor', txtColor, 'YColor', txtColor, ...
             'GridColor', gridC, 'GridAlpha', 0.4);
    hold(ax2, 'on'); grid(ax2, 'on');

    plot(ax2, t, results.distances, 'Color', [0.9 0.5 0.2], 'LineWidth', 1.5);
    yline(ax2, params.fis.detectionRadius, '--', 'Color', [1 0.3 0.3], 'LineWidth', 1.5, ...
          'Label', 'Zona FIS activa', 'LabelHorizontalAlignment', 'left', 'FontSize', 8);
    yline(ax2, params.obstacleRadius, ':', 'Color', [1 1 0.3], 'LineWidth', 1.5, ...
          'Label', 'Zona crítica', 'LabelHorizontalAlignment', 'left', 'FontSize', 8);

    title(ax2, 'Distancia al obstáculo más cercano', 'Color', txtColor, 'FontWeight', 'bold');
    xlabel(ax2, 'Iteración', 'Color', txtColor); ylabel(ax2, 'Distancia (m)', 'Color', txtColor);

    %% Panel 3 — Heading over time
    ax3 = subplot(2,2,3);
    set(ax3, 'Color', axColor, 'XColor', txtColor, 'YColor', txtColor, ...
             'GridColor', gridC, 'GridAlpha', 0.4);
    hold(ax3, 'on'); grid(ax3, 'on');

    plot(ax3, t, results.headings, 'Color', [0.4 0.8 1], 'LineWidth', 1.5);
    yline(ax3, 0, '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1);

    title(ax3, 'Heading del robot (°)', 'Color', txtColor, 'FontWeight', 'bold');
    xlabel(ax3, 'Iteración', 'Color', txtColor); ylabel(ax3, 'Ángulo (°)', 'Color', txtColor);

    %% Panel 4 — Summary metrics
    ax4 = subplot(2,2,4);
    set(ax4, 'Color', axColor, 'XColor', txtColor, 'YColor', txtColor, 'Visible', 'off');

    minDist     = min(results.distances);
    meanDist    = mean(results.distances);
    fisActive   = sum(results.distances < params.fis.detectionRadius);
    fisPercent  = 100 * fisActive / N;
    straightLen = norm(params.destination - params.startPos);
    efficiency  = 100 * straightLen / results.pathLength;

    summaryText = {
        '═══════════ RESUMEN DE DESEMPEÑO ═══════════'
        sprintf(' Iteraciones totales   : %d', N)
        sprintf(' Longitud trayectoria  : %.1f m', results.pathLength)
        sprintf(' Distancia directa     : %.1f m', straightLen)
        sprintf(' Eficiencia de ruta    : %.1f%%', efficiency)
        ' ─────────────────────────────────────────────'
        sprintf(' Distancia mín. a obs. : %.2f m', minDist)
        sprintf(' Distancia media a obs.: %.2f m', meanDist)
        sprintf(' Iteraciones FIS activo: %d (%.1f%%)', fisActive, fisPercent)
        ' ─────────────────────────────────────────────'
        sprintf(' Estado final          : %s', ternary(results.success, '✓ ÉXITO', '✗ TIMEOUT'))
    };

    text(ax4, 0.05, 0.95, summaryText, ...
         'Units', 'normalized', 'VerticalAlignment', 'top', ...
         'FontName', 'Consolas', 'FontSize', 10, 'Color', txtColor, ...
         'BackgroundColor', [0.06 0.06 0.10], 'EdgeColor', [0.3 0.3 0.5], ...
         'Margin', 8);

    sgtitle(fig, 'Fuzzy Adaptive Navigation — Post-Simulation Dashboard', ...
            'Color', 'w', 'FontSize', 14, 'FontWeight', 'bold');

    % Save figure
    if ~isfolder('../results')
        mkdir('../results');
    end
    saveas(fig, '../results/simulation_dashboard.png');
    fprintf('[PLOT] Dashboard guardado en results/simulation_dashboard.png\n');
end

%% Helper
function out = ternary(cond, a, b)
    if cond; out = a; else; out = b; end
end
