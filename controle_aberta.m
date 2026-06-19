clear;
clc;
close all;

% ============================================================
% Simulação da planta em malha aberta
% Planta discreta:
% y[k] = 0.9048*y[k-1] + 0.0952*u[k-1]
% ============================================================

% Parâmetros
Ts = 100e-6;      % 100 us
Tf = 0.01;        % 10 ms

t = 0:Ts:Tf;
N = length(t);

% Entrada degrau unitário
u = ones(1,N);

% Saída
y = zeros(1,N);

% Simulação da equação de diferenças
for k = 2:N
    y(k) = 0.9048*y(k-1) + 0.0952*u(k-1);
end

% ============================================================
% Cálculo dos indicadores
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
% Gráfico: Referência e saída
% ============================================================

figure;

% Tamanho da janela da figura
set(gcf, 'Position', [100 100 900 550]);

plot(t*1000, y, 'LineWidth', 2);
hold on;

plot(t*1000, ones(size(t)), '--', 'LineWidth', 2);

grid on;

set(gca, 'fontsize', 18, 'linewidth', 1.5);

xlabel('Tempo (ms)', 'fontsize', 20);
ylabel('Posição do Feixe', 'fontsize', 20);
title('Resposta ao Degrau da Planta em Malha Aberta', 'fontsize', 22);

legend('Saída', 'Referência', 'fontsize', 16, 'Location', 'southeast');

ylim([0 1.1]);
xlim([0 Tf*1000]);

% Configuração para salvar com bom tamanho e resolução
set(gcf, 'PaperUnits', 'inches');
set(gcf, 'PaperPosition', [0 0 9 5.5]);
set(gcf, 'PaperSize', [9 5.5]);

% Salvar figura
print('malha_aberta_referencia_saida.png', '-dpng', '-r300');
