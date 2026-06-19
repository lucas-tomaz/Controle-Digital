clear;
clc;
close all;

% ============================================================
% Simulação em malha fechada com controlador PI digital
% Planta discreta:
% y[k] = 0.9048*y[k-1] + 0.0952*u[k-1]
%
% Controlador PI incremental:
% u[k] = u[k-1] + Kp*(e[k]-e[k-1]) + Ki*Ts*e[k]
% ============================================================

% Tempo de amostragem
Ts = 100e-6;

% Tempo total
Tf = 0.01;

t = 0:Ts:Tf;
N = length(t);

% Referência
r = ones(1,N);

% Ganhos do PI
Kp = 2.466;
Ki = 3000;

% Vetores
y = zeros(1,N);
u = zeros(1,N);
e = zeros(1,N);

% ============================================================
% Simulação
% ============================================================

for k = 2:N

    % Erro
    e(k) = r(k) - y(k-1);

    % PI incremental
    u(k) = u(k-1) ...
         + Kp*(e(k)-e(k-1)) ...
         + Ki*Ts*e(k);

    % Planta
    y(k) = 0.9048*y(k-1) ...
         + 0.0952*u(k-1);

end

% ============================================================
% Indicadores de desempenho
% ============================================================

Mp = (max(y)-1)*100;

fprintf('Overshoot = %.2f %%\n', Mp);

tol = 0.02;      % 2%

idx = find(abs(y - 1) > tol);

if isempty(idx)
    Ts_est = 0;
else
    if idx(end) < N
        Ts_est = t(idx(end)+1);
    else
        Ts_est = t(end);
    end
end

fprintf('Tempo de acomodacao (2%%) = %.4f ms\n', Ts_est*1000);

% ============================================================
% Gráfico 1: Referência e saída
% ============================================================

figure;

% Tamanho da janela da figura
set(gcf, 'Position', [100 100 900 550]);

plot(t*1000, y, 'LineWidth', 2);
hold on;

plot(t*1000, r, '--', 'LineWidth', 2);

grid on;

set(gca, 'fontsize', 18, 'linewidth', 1.5);

xlabel('Tempo (ms)', 'fontsize', 20);
ylabel('Posição do Feixe', 'fontsize', 20);
title('Resposta ao Degrau em Malha Fechada com Controlador', 'fontsize', 22);

legend('Saída', 'Referência', 'fontsize', 16, 'Location', 'southeast');

ylim([0 1.5]);
xlim([0 Tf*1000]);

% Configuração para salvar com bom tamanho e resolução
set(gcf, 'PaperUnits', 'inches');
set(gcf, 'PaperPosition', [0 0 9 5.5]);
set(gcf, 'PaperSize', [9 5.5]);

% Salvar figura
print('mf_com_controlador_referencia_saida.png', '-dpng', '-r300');

% ============================================================
% Gráfico 2: Sinal de controle
% ============================================================

figure;

% Tamanho da janela da figura
set(gcf, 'Position', [100 100 900 550]);

stairs(t*1000, u, 'LineWidth', 2);
hold on;

plot(t*1000, u, 'o', 'MarkerSize', 4);

grid on;

set(gca, 'fontsize', 18, 'linewidth', 1.5);

xlabel('Tempo (ms)', 'fontsize', 20);
ylabel('u[k]', 'fontsize', 20);
title('Sinal de Controle Discreto Aplicado ao Corretor', 'fontsize', 22);

xlim([0 Tf*1000]);

% Configuração para salvar com bom tamanho e resolução
set(gcf, 'PaperUnits', 'inches');
set(gcf, 'PaperPosition', [0 0 9 5.5]);
set(gcf, 'PaperSize', [9 5.5]);

% Salvar figura
print('mf_com_controlador_sinal_controle.png', '-dpng', '-r300');
