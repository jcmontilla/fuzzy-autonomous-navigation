function params = getParams()
% GETPARAMS  Parámetros centralizados del sistema de navegación difusa.
%
% % GETPARAMS
% Archivo central de configuración del sistema de navegación difusa.
%
% Este módulo contiene:
%   - Configuración del entorno
%   - Distribución de obstáculos
%   - Parámetros de simulación
%   - Configuración del controlador difuso
%   - Ajustes de visualización


    %% Entorno de navegación
    params.startPos    = [0, 0];       % Posición inicial [x, y] en metros
    params.destination = [100, 100];   % Posición del destino [x, y] en metros

    % Layout de obstáculos — configuración "slalom"
    % Los tres obstáculos están desplazados lateralmente respecto a la
    % diagonal origen-destino, forzando maniobras de evasión claras y
    % visualmente legibles. Es el layout más adecuado para demostración.
    params.obstacles = [60, 25;    % OBS 1 
                        22, 52;    % OBS 2 
                        68, 75];   % OBS 3 
    % Otros layouts para pruebas (descomentar para activar):
    %   Pasillo estrecho (robot pasa entre dos obstáculos):
    %   params.obstacles = [35, 50; 65, 50];
    %
    %   Un solo obstáculo central (caso base para validación):
    %   params.obstacles = [50, 50];
    %
    %   Cuatro obstáculos en escuadra:
    %   params.obstacles = [35, 30; 65, 40; 30, 70; 65, 75];

    %% Parámetros de simulación
    params.stepSize       = 0.5;   % Desplazamiento por iteración (m)
                                   % Equivale a la resolución del lazo de control.
                                   % Reducir mejora la suavidad pero aumenta el tiempo.
    params.destThreshold  = 3;     % Radio de llegada al destino (m)
    params.obstacleRadius = 9;    % Radio físico de cada obstáculo (m)
    params.safetyBuffer   = 6;     % Margen de seguridad adicional (m)
                                   % Clearance total = 12 + 6 = 18 m desde el centro.
                                   % En campo se dimensiona según la incertidumbre
                                   % del sensor y la dinámica del móvil.
    params.maxIterations  = 5000;  % Límite de iteraciones (watchdog timer)
    params.pauseTime      = 0.0018; % Pausa entre frames (s) — ajustar según PC

    %% Parámetros del FIS
    params.fis.distRange       = [0, 100];    % Universo de DistanciaObstaculo (m)
    params.fis.angleRange      = [-180, 180]; % Universo de AnguloRelativo (°)
    params.fis.outputRange     = [-90, 90];   % Universo de CambioDireccion (°)
    params.fis.detectionRadius = 40;          % Radio de activación del FIS (m)
                                              % Fuera de este radio: navegación libre.
                                              % Dentro: el FIS pondera la evasión.

    %% Parámetros visuales
    params.axisLimits = [-10, 125, -10, 125]; % [xmin xmax ymin ymax]
    params.robotColor = [0.18 0.85 0.42];     % Verde — fácil de identificar en demo
    params.trailColor = [0.28 0.56 1.00];     % Azul base (se gradúa por tiempo)
    params.obsColor   = [0.90 0.22 0.14];     % Rojo — convención estándar de peligro

end
