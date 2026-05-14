function results = runSimulation(fis, params)
% RUNSIMULATION  Lazo de control reactivo con evasión por mezcla de headings.
%
%  Arquitectura del controlador:
%    En cada iteración se calculan dos headings candidatos:
%
%      h_goal  = atan2(dest - pos)         → atracción hacia el destino
%      h_evade = tangente al obstáculo     → rodeo por el lado más favorable
%
%    El heading final mezcla ambos linealmente:
%      heading = h_goal + blendW × (h_evade − h_goal)
%
%    El factor blendW ∈ [0, 1] combina:
%      - Peso de proximidad: rampa lineal desde 0 (borde del radio de
%        detección) hasta 1 (en la zona de seguridad). Potencia 0.6 para
%        activar la evasión antes de que sea urgente.
%      - Peso del FIS: |salida FIS| / 90°, que indica qué tanto el
%        obstáculo bloquea la ruta al destino. Si el obstáculo está de
%        costado (ángulo relativo grande) el FIS reduce el blend y el
%        robot apenas corrige — no desperdicia maniobra en obstáculos
%        que no interfieren.
%
%  Por qué no se usa Campo Potencial Artificial (APF):
%       Comparado con APF (Artificial Potential Fields), la mezcla angular
%       evita mínimos locales porque siempre genera un heading válido incluso
%       en presencia de múltiples obstáculos.
%
%  Nota sobre leyenda limpia:
%    Los objetos gráficos del trail y el robot se crean UNA sola vez antes
%    del bucle con plot(). Dentro del bucle solo se actualizan sus datos con
%    set(handle, 'XData', ...). Si se llama plot() dentro del while, MATLAB
%    crea un nuevo objeto en cada iteración y la leyenda se llena con
%    "data1, data2, data3...". Este es un error común en scripts de
%    simulación que se evita con el patrón handle + set().
%
%  Entradas:
%    fis    (mamfis) — sistema de inferencia construido por buildFuzzySystem()
%    params (struct) — configuración de getParams()
%
%  Salida:
%    results (struct):
%      .trajectory   [N×2]  — trayectoria completa del robot
%      .distances    [N×1]  — distancia al obstáculo más cercano por paso
%      .headings     [N×1]  — heading del robot por paso (°)
%      .fisOutputs   [N×1]  — salida del FIS por paso (°)
%      .blendWeights [N×1]  — factor de mezcla aplicado por paso
%      .iterations   (int)  — iteraciones totales
%      .success      (bool) — true si se alcanzó el destino
%      .pathLength   (float)— longitud total de la trayectoria (m)

    %% Inicialización de estado
    pos      = params.startPos;
    dest     = params.destination;
    obs      = params.obstacles;
    nObs     = size(obs, 1);
    safeZone = params.obstacleRadius + params.safetyBuffer;
    d0       = params.fis.detectionRadius;

    trajectory = pos;
    distLog    = [];
    headLog    = [];
    fisLog     = [];
    blendLog   = [];
    success    = false;

    %% Figura de simulación
    fig = figure('Name', 'Fuzzy Autonomous Navigation', ...
                 'Color', [0.06 0.06 0.10], 'NumberTitle', 'off', ...
                 'Position', [60 40 960 820]);

    ax = axes('Parent', fig, ...
              'Color',     [0.06 0.06 0.10], ...
              'XColor',    [0.58 0.63 0.75], ...
              'YColor',    [0.58 0.63 0.75], ...
              'GridColor', [0.16 0.18 0.26], ...
              'GridAlpha', 0.60, 'FontSize', 10);
    hold(ax, 'on');
    grid(ax, 'on');
    axis(ax, params.axisLimits);
    axis(ax, 'equal');
    xlabel(ax, 'X Position (m)', 'Color', [0.62 0.67 0.80], 'FontSize', 11);
    ylabel(ax, 'Y Position (m)', 'Color', [0.62 0.67 0.80], 'FontSize', 11);
    title(ax, 'Fuzzy Adaptive Navigation  ·  Real-Time Simulation', ...
          'Color', [0.92 0.93 0.98], 'FontSize', 13, 'FontWeight', 'bold');

    th = linspace(0, 2*pi, 100);

    %% Dibujo de obstáculos
    % Tres anillos concéntricos por obstáculo:
    %   1. Radio de detección FIS (dashed rojo tenue) — donde se activa el FIS
    %   2. Zona de seguridad (dotted naranja)          — clearance mínimo
    %   3. Cuerpo físico sólido (rojo)                 — obstáculo real
    for i = 1:nObs
        plot(ax, obs(i,1) + d0*cos(th), obs(i,2) + d0*sin(th), ...
             '--', 'Color', [0.75 0.22 0.15 0.18], 'LineWidth', 0.8, ...
             'HandleVisibility', 'off');
        plot(ax, obs(i,1) + safeZone*cos(th), obs(i,2) + safeZone*sin(th), ...
             ':', 'Color', [1.0 0.62 0.15 0.55], 'LineWidth', 1.3, ...
             'HandleVisibility', 'off');

        if i == 1
            fill(ax, obs(i,1) + params.obstacleRadius*cos(th), ...
                     obs(i,2) + params.obstacleRadius*sin(th), ...
                 [0.68 0.10 0.06], 'FaceAlpha', 0.45, ...
                 'EdgeColor', [0.95 0.26 0.16], 'LineWidth', 1.8, ...
                 'DisplayName', 'Obstáculo');
        else
            fill(ax, obs(i,1) + params.obstacleRadius*cos(th), ...
                     obs(i,2) + params.obstacleRadius*sin(th), ...
                 [0.68 0.10 0.06], 'FaceAlpha', 0.45, ...
                 'EdgeColor', [0.95 0.26 0.16], 'LineWidth', 1.8, ...
                 'HandleVisibility', 'off');
        end
        plot(ax, obs(i,1), obs(i,2), '+', 'Color', [1 0.55 0.45], ...
             'MarkerSize', 11, 'LineWidth', 2.2, 'HandleVisibility', 'off');
        text(ax, obs(i,1), obs(i,2) - params.obstacleRadius - 3, ...
             sprintf('OBS %d', i), 'Color', [0.88 0.40 0.35], ...
             'FontSize', 8.5, 'HorizontalAlignment', 'center', ...
             'FontWeight', 'bold', 'HandleVisibility', 'off');
    end

    %% Destino
    fill(ax, dest(1) + params.destThreshold*cos(th), ...
             dest(2) + params.destThreshold*sin(th), ...
         [0.08 0.78 0.38], 'FaceAlpha', 0.18, ...
         'EdgeColor', [0.12 0.92 0.48], 'LineStyle', '--', 'LineWidth', 1.2, ...
         'HandleVisibility', 'off');
    plot(ax, dest(1), dest(2), 'p', ...
         'Color', [0.10 0.96 0.46], 'MarkerSize', 17, ...
         'LineWidth', 2, 'MarkerFaceColor', [0.10 0.96 0.46], ...
         'DisplayName', 'Destino');
    text(ax, dest(1)+5, dest(2)+1, 'DESTINO', 'Color', [0.10 0.96 0.46], ...
         'FontSize', 10, 'FontWeight', 'bold', 'HandleVisibility', 'off');

    %% Marcador de inicio
    plot(ax, pos(1), pos(2), 's', 'Color', [0.68 0.70 0.82], ...
         'MarkerSize', 10, 'LineWidth', 1.5, 'MarkerFaceColor', [0.42 0.44 0.60], ...
         'HandleVisibility', 'off');
    text(ax, pos(1)+2, pos(2)+4, 'INICIO', 'Color', [0.65 0.67 0.80], ...
         'FontSize', 9.5, 'HandleVisibility', 'off');

    %% Handles gráficos del robot y trail
    % IMPORTANTE: crear ANTES del bucle, actualizar con set() dentro del bucle.
    % Crear con plot() dentro del while genera un objeto nuevo por iteración
    % y la leyenda se contamina con "data1, data2, data3...".
    h_trail = plot(ax, NaN, NaN, '-', 'Color', params.trailColor, ...
                   'LineWidth', 2.5, 'DisplayName', 'Trayectoria');
    h_glow  = plot(ax, pos(1), pos(2), 'o', ...
                   'Color', [params.robotColor 0.22], 'MarkerSize', 22, ...
                   'LineWidth', 1.0, 'HandleVisibility', 'off');
    h_robot = plot(ax, pos(1), pos(2), 'o', ...
                   'Color', params.robotColor, 'MarkerSize', 12, ...
                   'LineWidth', 2.5, 'MarkerFaceColor', params.robotColor, ...
                   'DisplayName', 'Robot');
    h_arrow = quiver(ax, pos(1), pos(2), 5, 5, 0, ...
                     'Color', [1 1 0.55], 'LineWidth', 2.0, ...
                     'MaxHeadSize', 1.5, 'HandleVisibility', 'off');

    legend(ax, 'Location', 'northwest', ...
           'TextColor',  [0.88 0.90 0.96], ...
           'Color',      [0.08 0.08 0.16], ...
           'EdgeColor',  [0.20 0.22 0.34], ...
           'FontSize',   10.5);

    %% HUD — panel de telemetría en tiempo real
    xl = params.axisLimits;
    hx = xl(1) + 2;
    hy = xl(4) - 3.5;
    h1 = text(ax, hx, hy,     '', 'Color', [0.92 0.93 0.98], 'FontSize', 9.5, ...
              'FontName', 'Consolas', 'HandleVisibility', 'off');
    h2 = text(ax, hx, hy-7,   '', 'Color', [0.48 0.76 1.00], 'FontSize', 9.5, ...
              'FontName', 'Consolas', 'HandleVisibility', 'off');
    h3 = text(ax, hx, hy-14,  '', 'Color', [0.38 0.88 0.55], 'FontSize', 9.5, ...
              'FontName', 'Consolas', 'HandleVisibility', 'off');

    %% Lazo de control principal
    iter      = 0;
    fisOutput = 0;
    blendW    = 0;
    heading   = atan2d(dest(2)-pos(2), dest(1)-pos(1)); % heading inicial al destino

    while norm(pos - dest) > params.destThreshold && iter < params.maxIterations
        iter = iter + 1;

        % --- Sensado: obstáculo más cercano ---
        dists = arrayfun(@(i) norm(pos - obs(i,:)), 1:nObs);
        [nearDist, nearIdx] = min(dists);
        nearObs = obs(nearIdx, :);

        % --- Heading de atracción (navegación libre) ---
        h_goal = atan2d(dest(2)-pos(2), dest(1)-pos(1));

        if nearDist < d0
            % --- Heading de evasión: tangente al círculo del obstáculo ---
            % La tangente es perpendicular al radio obs→robot.
            % De las dos tangentes posibles, se elige la que apunta
            % más cerca del destino (rodeo por el lado más corto).
            obsToRobot = atan2d(pos(2)-nearObs(2), pos(1)-nearObs(1));
            tang_L = wrapTo180(obsToRobot + 90);
            tang_R = wrapTo180(obsToRobot - 90);

            if abs(wrapTo180(tang_L - h_goal)) <= abs(wrapTo180(tang_R - h_goal))
                h_evade = tang_L;
            else
                h_evade = tang_R;
            end

            % --- Evaluación del FIS ---
            % AnguloRelativo: qué tanto el obstáculo bloquea la ruta.
            % Si relAngle ≈ 0° el obstáculo está justo en la trayectoria
            % → el FIS ordena corrección fuerte (|salida| grande).
            % Si relAngle ≈ ±90° el obstáculo está de costado
            % → el FIS reduce la corrección (|salida| pequeña).
            h_obs2robot = atan2d(nearObs(2)-pos(2), nearObs(1)-pos(1));
            relAngle    = wrapTo180(h_obs2robot - h_goal);

            fisIn     = [min(nearDist, 99.9), max(-180, min(180, relAngle))];
            fisOutput = evalfis(fis, fisIn);

            % --- Factor de mezcla ---
            % proxW: 0 en el borde del radio de detección → 1 en la zona segura
            % Potencia 0.6: curva levemente cóncava para activar la evasión
            % antes de que sea urgente (evita reacciones tardías a velocidades altas)
            proxW  = max(0, min(1, (d0 - nearDist) / (d0 - safeZone)));
            proxW  = proxW ^ 0.6;
            fisW   = abs(fisOutput) / 90;
            blendW = min(proxW * (0.4 + 0.6 * fisW), 1.0);

            % --- Mezcla angular ---
            delta   = wrapTo180(h_evade - h_goal);
            heading = wrapTo180(h_goal + blendW * delta);

        else
            % Fuera del radio de detección: navegación directa al destino
            fisOutput = 0;
            blendW    = 0;
            heading   = h_goal;
        end

        % --- Actualización cinemática (modelo de punto masa) ---
        pos(1) = pos(1) + params.stepSize * cosd(heading);
        pos(2) = pos(2) + params.stepSize * sind(heading);

        % --- Registro de telemetría ---
        trajectory = [trajectory; pos];      %#ok<AGROW>
        distLog    = [distLog;   nearDist];  %#ok<AGROW>
        headLog    = [headLog;   heading];   %#ok<AGROW>
        fisLog     = [fisLog;    fisOutput]; %#ok<AGROW>
        blendLog   = [blendLog;  blendW];    %#ok<AGROW>

        % --- Actualización gráfica ---
        % Trail con gradiente temporal: azul al inicio → cian al final
        if size(trajectory, 1) > 1
            t_norm    = iter / params.maxIterations;
            seg_color = [0.20 + 0.60*t_norm, 0.55 + 0.35*t_norm, 1.0 - 0.30*t_norm];
            plot(ax, trajectory(end-1:end,1), trajectory(end-1:end,2), '-', ...
                 'Color', seg_color, 'LineWidth', 2.5, 'HandleVisibility', 'off');
        end
        set(h_robot, 'XData', pos(1),  'YData', pos(2));
        set(h_glow,  'XData', pos(1),  'YData', pos(2));
        set(h_arrow, 'XData', pos(1),  'YData', pos(2), ...
                     'UData', 7*cosd(heading), 'VData', 7*sind(heading));

        % --- HUD de telemetría ---
        set(h1, 'String', sprintf('► Dist. destino   : %6.1f m', norm(pos-dest)));
        set(h2, 'String', sprintf('► Iter: %4d  |  FIS: %+.1f°  |  Blend: %.2f', ...
                                   iter, fisOutput, blendW));
        set(h3, 'String', sprintf('► Dist. obstáculo : %6.1f m  (seguro > %.0f m)', ...
                                   nearDist, safeZone));
        drawnow limitrate;
        pause(params.pauseTime);
    end

    %% Estado final
    pathLen = sum(sqrt(sum(diff(trajectory).^2, 2)));
    if norm(pos - dest) <= params.destThreshold
        success = true;
        title(ax, sprintf('✓  Destino alcanzado  ·  %d iteraciones  ·  %.1f m', ...
              iter, pathLen), ...
              'Color', [0.10 0.95 0.45], 'FontSize', 12, 'FontWeight', 'bold');
        fprintf('[SIM] ✓ Destino alcanzado — %d iter | trayectoria: %.1f m\n', ...
                iter, pathLen);
    else
        title(ax, '✗  Watchdog — reposicione obstáculos o ajuste safetyBuffer', ...
              'Color', [1.0 0.38 0.18], 'FontSize', 11);
        fprintf('[SIM] ✗ Watchdog activado en iter %d\n', iter);
    end

    %% Empaquetado de resultados
    results.trajectory   = trajectory;
    results.distances    = distLog;
    results.headings     = headLog;
    results.fisOutputs   = fisLog;
    results.blendWeights = blendLog;
    results.iterations   = iter;
    results.success      = success;
    results.pathLength   = pathLen;
end
