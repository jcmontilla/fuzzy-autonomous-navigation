function fis = buildFuzzySystem(params)
% BUILDFUZZYSYSTEM  FIS Mamdani para evasión reactiva de obstáculos.
%
%  Entradas:
%    DistanciaObstaculo  [0, 100] m   — rango del sensor de proximidad
%    AnguloRelativo      [-180, 180]° — ángulo del obstáculo respecto al
%                                       heading actual hacia el destino
%  Salida:
%    CambioDireccion     [-90, 90]°   — corrección angular aplicada al heading
%
%  Criterios de diseño de las MF:
%
%    Distancia → trapmf (trapezoidal):
%      La zona plana superior modela el comportamiento constante en cada
%      región. En campo, los sensores ultrasónicos tienen resolución
%      limitada (~2 cm a distancias medias), por lo que una MF con
%      transición dura generaría chattering. MF trapezoidales para evitar cambios bruscos en la respuesta.
%
%    Ángulo → gaussmf (gaussiana):
%      El ángulo relativo cambia continuamente mientras el robot se mueve.
%      Las gaussianas garantizan derivada continua, lo que se traduce en
%      comandos de steering sin saltos bruscos — equivalente a limitar la
%      tasa de cambio (slew rate) en un accionamiento servo.
%
%    Salida → trimf (triangular):
%      Simétricas y de soporte mínimo: la defuzzificación por centroide
%      produce valores intermedios naturales entre MFs adyacentes.
%      En un sistema real se mapearían a grados/segundo en el motor de giro.
%
%  Base de reglas:
%    16 reglas IF-THEN con operador AND (mínimo). Organizadas por urgencia:
%    zona crítica (0-8m) activa giros fuertes independientemente del ángulo;
%    zona lejana (+75m) mantiene heading sin corrección.
%

    fis = mamfis('Name', 'FuzzyAdaptiveNavigation');

    %% Entrada 1 — Distancia al obstáculo más cercano
    fis = addInput(fis, params.fis.distRange, 'Name', 'DistanciaObstaculo');

    % Rangos ajustados empíricamente para obstáculos de ~1m de radio real
    % escalados al espacio de simulación (1 unidad = 1 metro)
    fis = addMF(fis, 'DistanciaObstaculo', 'trapmf', [0  0   8  18], 'Name', 'Critico');
    fis = addMF(fis, 'DistanciaObstaculo', 'trapmf', [10 22 38 50], 'Name', 'Cercano');
    fis = addMF(fis, 'DistanciaObstaculo', 'trapmf', [42 55 68 80], 'Name', 'Medio');
    fis = addMF(fis, 'DistanciaObstaculo', 'trapmf', [72 85 100 100],'Name', 'Lejano');

    %% Entrada 2 — Ángulo del obstáculo relativo al heading de destino
    fis = addInput(fis, params.fis.angleRange, 'Name', 'AnguloRelativo');

    % σ=28° da un solapamiento del ~30% entre MFs adyacentes.
    % Menos solapamiento → respuesta más brusca (no deseable en steering).
    % Más solapamiento → pérdida de resolución angular.
    fis = addMF(fis, 'AnguloRelativo', 'gaussmf', [28 -130], 'Name', 'IzqLejana');
    fis = addMF(fis, 'AnguloRelativo', 'gaussmf', [25  -55], 'Name', 'IzqCercana');
    fis = addMF(fis, 'AnguloRelativo', 'gaussmf', [22    0], 'Name', 'Frontal');
    fis = addMF(fis, 'AnguloRelativo', 'gaussmf', [25   55], 'Name', 'DerCercana');
    fis = addMF(fis, 'AnguloRelativo', 'gaussmf', [28  130], 'Name', 'DerLejana');

    %% Salida — Corrección de dirección
    fis = addOutput(fis, params.fis.outputRange, 'Name', 'CambioDireccion');

    fis = addMF(fis, 'CambioDireccion', 'trimf', [-90 -58 -28], 'Name', 'GiroIzqFuerte');
    fis = addMF(fis, 'CambioDireccion', 'trimf', [-50 -25   0], 'Name', 'GiroIzqSuave');
    fis = addMF(fis, 'CambioDireccion', 'trimf', [-18   0  18], 'Name', 'Mantener');
    fis = addMF(fis, 'CambioDireccion', 'trimf', [  0  25  50], 'Name', 'GiroDerSuave');
    fis = addMF(fis, 'CambioDireccion', 'trimf', [ 28  58  90], 'Name', 'GiroDerFuerte');

    %% Base de reglas
    % Formato: [Dist_MF  Angulo_MF  Salida_MF  Peso  Operador(1=AND)]
    %
    % Lógica de diseño:
    %   - Obstáculo frontal y cercano → giro fuerte (prioridad de seguridad)
    %   - Obstáculo lateral → giro suave o mantener (no perturbar la ruta)
    %   - Obstáculo lejano  → sin corrección (dejar que el planeador actúe)
    %   - Giro por defecto en frontal: hacia la derecha (convención elegida)
    ruleList = [
    % --- Zona crítica: respuesta máxima independiente del ángulo ---
    1  1  1  1  1;   % Critico + IzqLejana   → GiroIzqFuerte
    1  2  1  1  1;   % Critico + IzqCercana  → GiroIzqFuerte
    1  3  5  1  1;   % Critico + Frontal     → GiroDerFuerte (giro a derecha por defecto)
    1  4  5  1  1;   % Critico + DerCercana  → GiroDerFuerte
    1  5  5  1  1;   % Critico + DerLejana   → GiroDerFuerte

    % --- Zona cercana: evasión moderada proporcional al ángulo ---
    2  1  2  1  1;   % Cercano + IzqLejana   → GiroIzqSuave
    2  2  2  1  1;   % Cercano + IzqCercana  → GiroIzqSuave
    2  3  4  1  1;   % Cercano + Frontal     → GiroDerSuave
    2  4  4  1  1;   % Cercano + DerCercana  → GiroDerSuave
    2  5  4  1  1;   % Cercano + DerLejana   → GiroDerSuave

    % --- Zona media: corrección preventiva ---
    3  1  3  1  1;   % Medio + IzqLejana     → Mantener (obstáculo no bloquea)
    3  2  2  1  1;   % Medio + IzqCercana    → GiroIzqSuave (preventivo)
    3  3  3  1  1;   % Medio + Frontal       → Mantener (distancia suficiente)
    3  4  4  1  1;   % Medio + DerCercana    → GiroDerSuave (preventivo)
    3  5  3  1  1;   % Medio + DerLejana     → Mantener

    % --- Zona lejana: navegación libre ---
    4  0  3  1  1;   % Lejano + cualquier    → Mantener (don't care en ángulo)
    ];

    fis = addRule(fis, ruleList);

    fprintf('[FIS]  Sistema construido: %d MF entrada1 | %d MF entrada2 | %d reglas\n', ...
            numel(fis.Inputs(1).MembershipFunctions), ...
            numel(fis.Inputs(2).MembershipFunctions), ...
            numel(fis.Rules));
end
