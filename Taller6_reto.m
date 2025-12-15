% ==============================================================
% reto_PID_RLC.m
% 
% Actividad Reto 6.1:
% Control PID de un circuito RLC (R=5, L=0.1, C=220e-6).
%
% 1) Definir planta G(s)
% 2) Definir controlador PID
% 3) Conectar en lazo abierto y lazo cerrado
% 4) Criterio de Routh–Hurwitz
% 5) Polos y ceros del sistema en lazo cerrado
% 6) Graficar respuesta al escalón y mapa de polos/ceros
% ==============================================================

clear, clc, close all

%% 1) Parámetros RLC
R  = 5;            % [ohm]
L  = 0.1;          % [H]
C  = 220e-6;       % [F]

% Definimos la función de transferencia de la planta:
s = tf('s');
G = (4.5455e4) / (s^2 + (50)*s + (4.5455e4));

% Mostrar G(s) por pantalla
disp('Planta G(s) = ');
G

%% 2) Parámetros PID (valores del Taller 5)
Kp = 10;    % Ganancia proporcional (ejemplo)
Ki = 1000;    % Ganancia integral   (ejemplo)
Kd = 0.01;     % Ganancia derivativa (ejemplo)

Cpid = pid(Kp, Ki, Kd);    % crea un objeto PID en MATLAB

disp('Controlador PID C(s) = ');
Cpid

%% 3) Conexionado en lazo abierto y lazo cerrado
% Lazo abierto (= C(s) * G(s))
LazoAbierto = series(Cpid, G);

% Lazo cerrado unidad (feedback unitaria)
LazoCerrado = feedback(LazoAbierto, 1);

%% 4) Criterio de Routh–Hurwitz
function routh_array = routh(p)
    % Routh-Hurwitz table computation
    n = length(p);
    m = ceil(n/2);
    routh_array = zeros(n, m);

    % Fill the first two rows
    routh_array(1, :) = [p(1:2:end), zeros(1, m - length(p(1:2:end)))];
    routh_array(2, :) = [p(2:2:end), zeros(1, m - length(p(2:2:end)))];

    % Compute the rest of the table
    for i = 3:n
        for j = 1:m-1
            a = routh_array(i-2, 1);
            b = routh_array(i-2, j+1);
            c = routh_array(i-1, 1);
            d = routh_array(i-1, j+1);
            if c == 0
                c = eps; % avoid division by zero
            end
            routh_array(i, j) = (c*b - a*d) / c;
        end
    end
end
% La ecuación característica en lazo cerrado es el denominador de LazoCerrado:
[numCL, denCL] = tfdata(LazoCerrado, 'v');
disp('Denominador ecuación característica (lazo cerrado):');
denCL

% Construimos la tabla de Routh usando la función 'routh'
disp('Tabla de Routh–Hurwitz:');
routhTbl = routh(denCL);
disp(routhTbl);

% Estabilidad: el lazo es estable si todos los elementos de la primera columna de la tabla de Routh > 0.
isStable = all(real(roots(denCL)) < 0);

%% 5) Polos y ceros del sistema en lazo cerrado
poles_cl = pole(LazoCerrado);
zeros_cl = zero(LazoCerrado);
disp('Polos del sistema en lazo cerrado:');
disp(poles_cl);
disp('Ceros del sistema en lazo cerrado:');
disp(zeros_cl);

%% 6) Gráficas: respuesta al escalón + mapa de polos/ceros
figure('Name','Respuesta al escalón y PZ Map','NumberTitle','off')

% 6.1) Subplot (1,2,1): Respuesta al escalón
subplot(1,2,1)
step(LazoCerrado)
title('Respuesta al escalón (Lazo Cerrado)')
grid on
xlabel('Tiempo [s]')
ylabel('Amplitud')

% 6.2) Subplot (1,2,2): Mapa de polos y ceros del lazo cerrado
subplot(1,2,2)
pzmap(LazoCerrado)
title('Mapa de Polos y Ceros (Lazo Cerrado)')
grid on

