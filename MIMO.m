clear;
clc;
close all;

% ============================================================
% Simulação MIMO 3x3 em malha fechada
%
% Sistema com:
% - 3 BPMs: y1[k], y2[k], y3[k]
% - 3 corretores: u1[k], u2[k], u3[k]
%
% Dinâmica discreta dos corretores:
% theta[k] = 0.9048*theta[k-1] + 0.0952*u[k-1]
%
% Saída medida pelos BPMs:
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
% Substitua esta matriz pela ORM real, caso possua os dados.
R = [ 1.00   0.35  -0.20;
      0.25   1.00   0.30;
     -0.15   0.40   1.00 ];

% Pseudo-inversa da matriz R
R_pinv = pinv(R);

% ============================================================
% Referência dos três BPMs
% ============================================================

% Referência vetorial:
% BPM 1 -> 1.0
% BPM 2 -> 0.7
% BPM 3 -> 0.4
r = zeros(3,N);

r(1,:) = 1.0;
r(2,:) = 0.7;
r(3,:) = 0.4;

% ============================================================
% Ganhos do PI
% ============================================================

Kp = 2.466;
Ki = 3000;

% ============================================================
% Vetores para simulação SEM controlador PI
% ============================================================

theta_sem = zeros(3,N);
y_sem = zeros(3,N);
u_sem = zeros(3,N);
e_sem = zeros(3,N);

% ============================================================
% Simulação MIMO em malha fechada SEM controlador PI
%
% Aqui é usada apenas uma realimentação proporcional simples:
% u[k] = R_pinv*e[k]
%
% Isso é o equivalente MIMO de usar u[k] = e[k] no caso SISO.
% ============================================================

for k = 2:N

    % Saída medida no instante anterior
    y_sem(:,k-1) = R*theta_sem(:,k-1);

    % Erro vetorial
    e_sem(:,k) = r(:,k) - y_sem(:,k-1);

    % Realimentação simples sem PI
    u_sem(:,k) = R_pinv*e_sem(:,k);

    % Dinâmica dos corretores
    theta_sem(:,k) = 0.9048*theta_sem(:,k-1) ...
                   + 0.0952*u_sem(:,k-1);

    % Saída dos BPMs
    y_sem(:,k) = R*theta_sem(:,k);

end

% ============================================================
% Vetores para simulação COM controlador PI
% ============================================================

theta_pi = zeros(3,N);
y_pi = zeros(3,N);
u_pi = zeros(3,N);
e_pi = zeros(3,N);

% ============================================================
% Simulação MIMO em malha fechada COM controlador PI
% ============================================================

for k = 2:N

    % Saída medida no instante anterior
    y_pi(:,k-1) = R*theta_pi(:,k-1);

    % Erro vetorial
    e_pi(:,k) = r(:,k) - y_pi(:,k-1);

    % Controlador PI incremental MIMO
    u_pi(:,k) = u_pi(:,k-1) ...
              + R_pinv*(Kp*(e_pi(:,k)-e_pi(:,k-1)) ...
              + Ki*Ts*e_pi(:,k));

    % Dinâmica dos corretores
    theta_pi(:,k) = 0.9048*theta_pi(:,k-1) ...
                  + 0.0952*u_pi(:,k-1);

    % Saída dos BPMs
    y_pi(:,k) = R*theta_pi(:,k);

end

% ============================================================
% Indicadores de desempenho - SEM controlador PI
% ============================================================

fprintf('\n============================================\n');
fprintf('RESULTADOS MIMO SEM CONTROLADOR PI\n');
fprintf('============================================\n');

for i = 1:3

    erro_final = r(i,end) - y_sem(i,end);

    fprintf('BPM %d:\n', i);
    fprintf('  Referencia = %.4f\n', r(i,end));
    fprintf('  Valor final = %.4f\n', y_sem(i,end));
    fprintf('  Erro final = %.4f\n\n', erro_final);

end

% ============================================================
% Indicadores de desempenho - COM controlador PI
% ============================================================

fprintf('\n============================================\n');
fprintf('RESULTADOS MIMO COM CONTROLADOR PI\n');
fprintf('============================================\n');

for i = 1:3

    ref_i = r(i,end);

    Mp = (max(y_pi(i,:)) - ref_i)/abs(ref_i)*100;

    tol = 0.02*abs(ref_i);

    idx = find(abs(y_pi(i,:) - ref_i) > tol);

    if isempty(idx)
        Ts_est = 0;
    else
        if idx(end) < N
            Ts_est = t(idx(end)+1);
        else
            Ts_est = t(end);
        end
    end

    erro_final = ref_i - y_pi(i,end);

    fprintf('BPM %d:\n', i);
    fprintf('  Referencia = %.4f\n', ref_i);
    fprintf('  Valor final = %.4f\n', y_pi(i,end));
    fprintf('  Erro final = %.6f\n', erro_final);
    fprintf('  Overshoot = %.2f %%\n', Mp);
    fprintf('  Tempo de acomodacao (2%%) = %.4f ms\n\n', Ts_est*1000);

end

% ============================================================
% Gráfico 1: Referência e saída - SEM controlador PI
% ============================================================

figure;

set(gcf, 'Position', [100 100 900 550]);

plot(t*1000, y_sem(1,:), 'LineWidth', 2);
hold on;
plot(t*1000, y_sem(2,:), 'LineWidth', 2);
plot(t*1000, y_sem(3,:), 'LineWidth', 2);

plot(t*1000, r(1,:), '--', 'LineWidth', 2);
plot(t*1000, r(2,:), '--', 'LineWidth', 2);
plot(t*1000, r(3,:), '--', 'LineWidth', 2);

grid on;

set(gca, 'fontsize', 18, 'linewidth', 1.5);

xlabel('Tempo (ms)', 'fontsize', 20);
ylabel('Posição do Feixe', 'fontsize', 20);
title('MIMO - Malha Fechada sem Controlador PI', 'fontsize', 22);

legend('BPM 1', 'BPM 2', 'BPM 3', ...
       'Ref. BPM 1', 'Ref. BPM 2', 'Ref. BPM 3', ...
       'fontsize', 14, 'Location', 'southeast');

ylim([0 1.5]);
xlim([0 Tf*1000]);

set(gcf, 'PaperUnits', 'inches');
set(gcf, 'PaperPosition', [0 0 9 5.5]);
set(gcf, 'PaperSize', [9 5.5]);

print('mimo_sem_controlador_referencia_saida.png', '-dpng', '-r300');

% ============================================================
% Gráfico 2: Sinal de controle - SEM controlador PI
% ============================================================

figure;

set(gcf, 'Position', [100 100 900 550]);

stairs(t*1000, u_sem(1,:), 'LineWidth', 2);
hold on;
stairs(t*1000, u_sem(2,:), 'LineWidth', 2);
stairs(t*1000, u_sem(3,:), 'LineWidth', 2);

grid on;

set(gca, 'fontsize', 18, 'linewidth', 1.5);

xlabel('Tempo (ms)', 'fontsize', 20);
ylabel('u[k]', 'fontsize', 20);
title('MIMO - Sinais de Controle sem Controlador PI', 'fontsize', 22);

legend('Corretor 1', 'Corretor 2', 'Corretor 3', ...
       'fontsize', 16, 'Location', 'northeast');

xlim([0 Tf*1000]);

set(gcf, 'PaperUnits', 'inches');
set(gcf, 'PaperPosition', [0 0 9 5.5]);
set(gcf, 'PaperSize', [9 5.5]);

print('mimo_sem_controlador_sinal_controle.png', '-dpng', '-r300');

% ============================================================
% Gráfico 3: Referência e saída - COM controlador PI
% ============================================================

figure;

set(gcf, 'Position', [100 100 900 550]);

plot(t*1000, y_pi(1,:), 'LineWidth', 2);
hold on;
plot(t*1000, y_pi(2,:), 'LineWidth', 2);
plot(t*1000, y_pi(3,:), 'LineWidth', 2);

plot(t*1000, r(1,:), '--', 'LineWidth', 2);
plot(t*1000, r(2,:), '--', 'LineWidth', 2);
plot(t*1000, r(3,:), '--', 'LineWidth', 2);

grid on;

set(gca, 'fontsize', 18, 'linewidth', 1.5);

xlabel('Tempo (ms)', 'fontsize', 20);
ylabel('Posição do Feixe', 'fontsize', 20);
title('MIMO - Malha Fechada com Controlador PI', 'fontsize', 22);

legend('BPM 1', 'BPM 2', 'BPM 3', ...
       'Ref. BPM 1', 'Ref. BPM 2', 'Ref. BPM 3', ...
       'fontsize', 14, 'Location', 'southeast');

ylim([0 1.5]);
xlim([0 Tf*1000]);

set(gcf, 'PaperUnits', 'inches');
set(gcf, 'PaperPosition', [0 0 9 5.5]);
set(gcf, 'PaperSize', [9 5.5]);

print('mimo_com_controlador_referencia_saida.png', '-dpng', '-r300');

% ============================================================
% Gráfico 4: Sinal de controle - COM controlador PI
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
title('MIMO - Sinais de Controle com Controlador PI', 'fontsize', 22);

legend('Corretor 1', 'Corretor 2', 'Corretor 3', ...
       'fontsize', 16, 'Location', 'northeast');

xlim([0 Tf*1000]);

set(gcf, 'PaperUnits', 'inches');
set(gcf, 'PaperPosition', [0 0 9 5.5]);
set(gcf, 'PaperSize', [9 5.5]);

print('mimo_com_controlador_sinal_controle.png', '-dpng', '-r300');
