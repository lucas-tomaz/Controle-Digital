clear;
clc;
close all;

% ============================================================
% Simulação MIMO 3x3 de correção de órbita
%
% Sistema com:
% - 3 BPMs
% - 3 corretores
%
% A referência dos BPMs é zero, pois as saídas representam
% desvios em relação à órbita nominal.
%
% O sistema começa com a órbita desviada e o controlador PI
% atua para levar os desvios dos BPMs para zero.
%
% Dinâmica discreta dos corretores:
% theta[k] = 0.9048*theta[k-1] + 0.0952*(u[k-1] + d)
%
% Saída dos BPMs:
% y[k] = R*theta[k]
%
% Controlador PI MIMO incremental:
% u[k] = u[k-1] + R_pinv*(Kp*(e[k]-e[k-1]) + Ki*Ts*e[k])
% ============================================================

% Tempo de amostragem
Ts = 100e-6;

% Tempo total
Tf = 0.01;

t = 0:Ts:Tf;
N = length(t);

% ============================================================
% Matriz de Resposta de Órbita
% ============================================================

% Matriz R representativa.
% Cada elemento Rij mostra a influência do corretor j no BPM i.
R = [ 1.00   0.35  -0.20;
      0.25   1.00   0.30;
     -0.15   0.40   1.00 ];

% Pseudo-inversa da matriz R
R_pinv = pinv(R);

% ============================================================
% Referência dos BPMs
% ============================================================

% Como y representa desvio em relação à órbita nominal,
% a referência desejada é zero para todos os BPMs.
r = zeros(3,N);

% ============================================================
% Desvio inicial da órbita
% ============================================================

% Desvios iniciais medidos pelos BPMs:
% BPM 1 começa com +0.30
% BPM 2 começa com -0.20
% BPM 3 começa com +0.15
y0 = [0.30;
     -0.20;
      0.15];

% Convertendo o desvio inicial dos BPMs para o espaço dos corretores
theta0 = R_pinv*y0;

% Perturbação constante equivalente.
% Sem controlador, essa perturbação mantém a órbita deslocada.
d = theta0;

% ============================================================
% Ganhos do PI
% ============================================================

Kp = 2.466;
Ki = 3000;

% ============================================================
% Simulação SEM controlador
% ============================================================

theta_sem = zeros(3,N);
y_sem = zeros(3,N);
u_sem = zeros(3,N);
e_sem = zeros(3,N);

% Condição inicial perturbada
theta_sem(:,1) = theta0;
y_sem(:,1) = R*theta_sem(:,1);

for k = 2:N

    % Erro em relação à órbita nominal
    e_sem(:,k) = r(:,k) - y_sem(:,k-1);

    % Sem controlador: sinal de controle nulo
    u_sem(:,k) = [0; 0; 0];

    % Dinâmica dos corretores com perturbação constante
    theta_sem(:,k) = 0.9048*theta_sem(:,k-1) ...
                   + 0.0952*(u_sem(:,k-1) + d);

    % Saída dos BPMs
    y_sem(:,k) = R*theta_sem(:,k);

end

% ============================================================
% Simulação COM controlador PI MIMO
% ============================================================

theta_pi = zeros(3,N);
y_pi = zeros(3,N);
u_pi = zeros(3,N);
e_pi = zeros(3,N);

% Condição inicial perturbada
theta_pi(:,1) = theta0;
y_pi(:,1) = R*theta_pi(:,1);

for k = 2:N

    % Erro vetorial
    e_pi(:,k) = r(:,k) - y_pi(:,k-1);

    % Controlador PI incremental MIMO
    u_pi(:,k) = u_pi(:,k-1) ...
              + R_pinv*(Kp*(e_pi(:,k)-e_pi(:,k-1)) ...
              + Ki*Ts*e_pi(:,k));

    % Dinâmica dos corretores com perturbação constante
    theta_pi(:,k) = 0.9048*theta_pi(:,k-1) ...
                  + 0.0952*(u_pi(:,k-1) + d);

    % Saída dos BPMs
    y_pi(:,k) = R*theta_pi(:,k);

end

% ============================================================
% Indicadores de desempenho
% ============================================================

fprintf('\n============================================\n');
fprintf('RESULTADOS SEM CONTROLADOR\n');
fprintf('============================================\n');

for i = 1:3

    fprintf('BPM %d:\n', i);
    fprintf('  Desvio inicial = %.4f\n', y_sem(i,1));
    fprintf('  Desvio final = %.4f\n\n', y_sem(i,end));

end

fprintf('\n============================================\n');
fprintf('RESULTADOS COM CONTROLADOR PI MIMO\n');
fprintf('============================================\n');

for i = 1:3

    desvio_inicial = abs(y_pi(i,1));
    desvio_final = abs(y_pi(i,end));

    % Critério de acomodação: 2% do desvio inicial
    tol = 0.02*desvio_inicial;

    idx = find(abs(y_pi(i,:)) > tol);

    if isempty(idx)
        Ts_est = 0;
    else
        if idx(end) < N
            Ts_est = t(idx(end)+1);
        else
            Ts_est = t(end);
        end
    end

    fprintf('BPM %d:\n', i);
    fprintf('  Desvio inicial = %.4f\n', y_pi(i,1));
    fprintf('  Desvio final = %.6f\n', y_pi(i,end));
    fprintf('  Tempo de acomodacao 2%% = %.4f ms\n\n', Ts_est*1000);

end

% Norma do erro global da órbita
erro_norma_sem = zeros(1,N);
erro_norma_pi = zeros(1,N);

for k = 1:N
    erro_norma_sem(k) = norm(y_sem(:,k));
    erro_norma_pi(k) = norm(y_pi(:,k));
end

fprintf('Norma inicial do desvio = %.4f\n', erro_norma_pi(1));
fprintf('Norma final com PI = %.6f\n', erro_norma_pi(end));

% ============================================================
% Gráfico 1: Desvios dos BPMs sem controlador
% ============================================================

figure;

set(gcf, 'Position', [100 100 900 550]);

plot(t*1000, y_sem(1,:), 'LineWidth', 2);
hold on;
plot(t*1000, y_sem(2,:), 'LineWidth', 2);
plot(t*1000, y_sem(3,:), 'LineWidth', 2);

plot(t*1000, zeros(1,N), '--', 'LineWidth', 2);

grid on;

set(gca, 'fontsize', 18, 'linewidth', 1.5);

xlabel('Tempo (ms)', 'fontsize', 20);
ylabel('Desvio da Órbita', 'fontsize', 20);
title('MIMO - Desvios dos BPMs sem Controlador', 'fontsize', 22);

legend('BPM 1', 'BPM 2', 'BPM 3', 'Referência', ...
       'fontsize', 16, 'Location', 'northeast');

xlim([0 Tf*1000]);

set(gcf, 'PaperUnits', 'inches');
set(gcf, 'PaperPosition', [0 0 9 5.5]);
set(gcf, 'PaperSize', [9 5.5]);

print('mimo_desvios_sem_controlador.png', '-dpng', '-r300');

% ============================================================
% Gráfico 2: Desvios dos BPMs com controlador PI
% ============================================================

figure;

set(gcf, 'Position', [100 100 900 550]);

plot(t*1000, y_pi(1,:), 'LineWidth', 2);
hold on;
plot(t*1000, y_pi(2,:), 'LineWidth', 2);
plot(t*1000, y_pi(3,:), 'LineWidth', 2);

plot(t*1000, zeros(1,N), '--', 'LineWidth', 2);

grid on;

set(gca, 'fontsize', 18, 'linewidth', 1.5);

xlabel('Tempo (ms)', 'fontsize', 20);
ylabel('Desvio da Órbita', 'fontsize', 20);
title('MIMO - Correção dos Desvios dos BPMs com PI', 'fontsize', 22);

legend('BPM 1', 'BPM 2', 'BPM 3', 'Referência', ...
       'fontsize', 16, 'Location', 'northeast');

xlim([0 Tf*1000]);

set(gcf, 'PaperUnits', 'inches');
set(gcf, 'PaperPosition', [0 0 9 5.5]);
set(gcf, 'PaperSize', [9 5.5]);

print('mimo_desvios_com_controlador.png', '-dpng', '-r300');

% ============================================================
% Gráfico 3: Sinais de controle dos corretores
% ============================================================

figure;

set(gcf, 'Position', [100 100 900 550]);

stairs(t*1000, u_pi(1,:), 'LineWidth', 2);
hold on;
stairs(t*1000, u_pi(2,:), 'LineWidth', 2);
stairs(t*1000, u_pi(3,:), 'LineWidth', 2);

grid on;

set(gca, 'fontsize', 18, 'linewidth', 1.5);

xlabel('Tempo (ms)', 'fontsize', 20);
ylabel('u[k]', 'fontsize', 20);
title('MIMO - Sinais de Controle Aplicados aos Corretores', 'fontsize', 22);

legend('Corretor 1', 'Corretor 2', 'Corretor 3', ...
       'fontsize', 16, 'Location', 'northeast');

xlim([0 Tf*1000]);

set(gcf, 'PaperUnits', 'inches');
set(gcf, 'PaperPosition', [0 0 9 5.5]);
set(gcf, 'PaperSize', [9 5.5]);

print('mimo_sinais_controle_pi.png', '-dpng', '-r300');

% ============================================================
% Gráfico 4: Norma do desvio da órbita
% ============================================================

figure;

set(gcf, 'Position', [100 100 900 550]);

plot(t*1000, erro_norma_sem, 'LineWidth', 2);
hold on;
plot(t*1000, erro_norma_pi, 'LineWidth', 2);

grid on;

set(gca, 'fontsize', 18, 'linewidth', 1.5);

xlabel('Tempo (ms)', 'fontsize', 20);
ylabel('||y[k]||', 'fontsize', 20);
title('Norma do Desvio Global da Órbita', 'fontsize', 22);

legend('Sem controlador', 'Com PI MIMO', ...
       'fontsize', 16, 'Location', 'northeast');

xlim([0 Tf*1000]);

set(gcf, 'PaperUnits', 'inches');
set(gcf, 'PaperPosition', [0 0 9 5.5]);
set(gcf, 'PaperSize', [9 5.5]);

print('mimo_norma_desvio_orbita.png', '-dpng', '-r300');
