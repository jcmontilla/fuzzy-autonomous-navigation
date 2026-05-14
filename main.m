%% Fuzzy Adaptive Navigation System
%  Control reactivo difuso para agente móvil autónomo en 2D
%  El sistema implementa una capa de control reactivo equivalente al
%  Nivel 1 (Field Control) de la jerarquía ISA-95: recibe señales de
%  sensores (distancia y ángulo al obstáculo) y genera un comando de
%  actuación (cambio de heading) en tiempo real, sin planificación global.
%
%  Decisión de diseño — por qué Mamdani y no Sugeno:
%    Se eligió Mamdani porque las funciones de membresía de salida tienen
%    significado físico directo (GiroIzqFuerte = maniobra de emergencia).
%    Esto facilita la validación con criterio de ingeniería y la explicación
%    ante un cliente o junta técnica. Sugeno es más eficiente pero opaco.
%  Toolboxes requeridos: Fuzzy Logic Toolbox
% Autor:
%   Juan Camilo Montilla Vargas
%   Ingeniería en Automática Industrial
%   Universidad del Cauca

close all; clear; clc;

fprintf('--------------------------------------------------------\n');
fprintf('  FUZZY ADAPTIVE NAVIGATION SYSTEM \n');
fprintf('  Ingeniería Automatica Industrial — Unicauca\n');
fprintf('---------------------------------------------------------\n');

addpath('src', 'config');

%% 1. Parámetros
fprintf('[CFG]  Cargando parámetros del sistema \n');
params = getParams();
fprintf('       Origen: (%.0f, %.0f) | Destino: (%.0f, %.0f) | Obstáculos: %d\n\n', ...
        params.startPos(1), params.startPos(2), ...
        params.destination(1), params.destination(2), ...
        size(params.obstacles, 1));

%% 2. Construcción del FIS
fprintf('[FIS]  Construyendo sistema de inferencia difusa Mamdani...\n');
fis = buildFuzzySystem(params);
fprintf('       %d entradas | %d reglas | defuzz: centroide\n\n', ...
        numel(fis.Inputs), numel(fis.Rules));

%% 3. Visualización del FIS (para documentación y validación)
figure('Name', 'Estructura del FIS', 'Color', [0.06 0.06 0.10], ...
       'NumberTitle', 'off', 'Position', [50 400 700 420]);
plotfis(fis);

figure('Name', 'Funciones de Membresía', 'Color', [0.06 0.06 0.10], ...
       'NumberTitle', 'off', 'Position', [760 400 900 380]);
subplot(1,3,1); plotmf(fis,'input', 1); title('MF: Distancia Obstáculo','Color','w');
                set(gca,'Color',[0.10 0.10 0.16]);
subplot(1,3,2); plotmf(fis,'input', 2); title('MF: Ángulo Relativo','Color','w');
                set(gca,'Color',[0.10 0.10 0.16]);
subplot(1,3,3); plotmf(fis,'output',1); title('MF: Cambio Dirección','Color','w');
                set(gca,'Color',[0.10 0.10 0.16]);

% Superficie de control — útil para validar que el FIS no tiene zonas muertas
figure('Name', 'Figure 2: FIS Surface', 'Color', [0.06 0.06 0.10], ...
       'NumberTitle', 'off', 'Position', [50 50 700 340]);
gensurf(fis);
xlabel('DistanciaObstaculo'); ylabel('AnguloRelativo'); zlabel('CambioDireccion');

%% 4. Simulación
fprintf('[SIM]  Iniciando simulación...\n');
tic;
results = runSimulation(fis, params);
t_sim = toc;
fprintf('[SIM]Tiempo de simulación:  %.2f s\n\n', t_sim);

%% 5. Dashboard de análisis post-simulación
fprintf('[PLOT] Generando dashboard de métricas...\n');
plotResults(results, params);

%% 6. Resumen en consola
distDirecta  = norm(params.destination - params.startPos);
eficiencia   = 100 * distDirecta / results.pathLength;

fprintf('\n------------------------------------------------------\n');
fprintf('  RESULTADO FINAL\n');
fprintf('  Estado        : %s\n',  ternary(results.success,'✓ ÉXITO','✗ TIMEOUT'));
fprintf('  Iteraciones   : %d\n',  results.iterations);
fprintf('  Trayectoria   : %.1f m\n', results.pathLength);
fprintf('  Dist. directa : %.1f m\n', distDirecta);
fprintf('  Eficiencia    : %.1f%%\n', eficiencia);
fprintf('  Dist. mín obs.: %.2f m\n', min(results.distances));
fprintf('-----------------------------------------------------------\n');

function out = ternary(cond, a, b)
    if cond; out = a; else; out = b; end
end
