clear;
clc;
close all;

% ============================================================
% Simulação em malha fechada com controlador PI digital
% considerando perturbação aplicada ao sistema
%
% Planta discreta:
% y[k] = 0.9048*y[k-1] + 0.0952*(u[k-1] + d[k-1])
%
% Controlador PI incremental:
% u[k] = u[k-1] + Kp*(e[k]-e[k-1]) + Ki*Ts*e[k]
% ============================================================

% Tempo de amostragem
Ts = 100e-6;      % 100 us

% Tempo total de simulação
Tf = 0.01;        % 10 ms

% Vetor de tempo
t = 0:Ts:Tf;
N = length(t);

% Referência
r = ones(1,N);

% Ganhos do PI ajustado
Kp = 2.466;
Ki = 3000;

% Coeficientes da planta discreta
a = 0.9048;
b = 0.0952;

% Vetores
y = zeros(1,N);   % saída da planta
u = zeros(1,N);   % sinal de controle
e = zeros(1,N);   % erro
d = zeros(1,N);   % perturbação

% ============================================================
% Definição da perturbação
% ============================================================

t_pert = 4e-3;    % instante da perturbação: 4 ms
amp_pert = 0.2;   % amplitude da perturbação

for k = 1:N
    if t(k) >= t_pert
        d(k) = amp_pert;
    end
end

% ============================================================
% Simulação
% ============================================================

for k = 2:N

    % Erro calculado com a saída anterior
    e(k) = r(k) - y(k-1);

    % Controlador PI incremental
    u(k) = u(k-1) ...
         + Kp*(e(k)-e(k-1)) ...
         + Ki*Ts*e(k);

    % Planta com perturbação aditiva
    y(k) = a*y(k-1) ...
         + b*(u(k-1) + d(k-1));

end

% ============================================================
% Indicadores de desempenho
% ============================================================

% Overshoot em relação à referência unitária
Mp = (max(y)-1)*100;

% Tempo de acomodação global em relação à referência
tol = 0.02;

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

% Desvio máximo após a perturbação
idx_pert = find(t >= t_pert);
desvio_max = max(abs(y(idx_pert) - 1));

% Tempo de recuperação após a perturbação
Ts_rec = NaN;

for k = idx_pert(1):N
    if all(abs(y(k:end) - 1) <= tol)
        Ts_rec = t(k) - t_pert;
        break;
    end
end

fprintf('===== Simulação com perturbação =====\n');
fprintf('Overshoot = %.2f %%\n', Mp);
fprintf('Tempo de acomodacao global (2%%) = %.4f ms\n', Ts_est*1000);
fprintf('Desvio maximo apos a perturbacao = %.4f\n', desvio_max);

if isnan(Ts_rec)
    fprintf('Tempo de recuperacao apos a perturbacao: nao estabilizou dentro do tempo simulado\n');
else
    fprintf('Tempo de recuperacao apos a perturbacao = %.4f ms\n', Ts_rec*1000);
end

% ============================================================
% Gráfico 1: Resposta da saída com perturbação
% ============================================================

figure;

set(gcf, 'Position', [100 100 900 550]);

plot(t*1000, y, 'LineWidth', 2);
hold on;

plot(t*1000, r, '--', 'LineWidth', 2);

% Linha vertical indicando o instante da perturbação
yl = [0 1.5];
plot([t_pert*1000 t_pert*1000], yl, '--', 'LineWidth', 2);

grid on;

set(gca, 'fontsize', 18, 'linewidth', 1.5);

xlabel('Tempo (ms)', 'fontsize', 20);
ylabel('Posição do Feixe', 'fontsize', 20);
title('Resposta em Malha Fechada com Perturbação', 'fontsize', 22);

legend('Saída', 'Referência', 'Instante da perturbação', ...
       'fontsize', 16, 'Location', 'southeast');

ylim(yl);
xlim([0 Tf*1000]);

% Configuração para salvar
set(gcf, 'PaperUnits', 'inches');
set(gcf, 'PaperPosition', [0 0 9 5.5]);
set(gcf, 'PaperSize', [9 5.5]);

print('mf_com_perturbacao_referencia_saida.png', '-dpng', '-r300');

% ============================================================
% Gráfico 2: Sinal de controle
% ============================================================

figure;

set(gcf, 'Position', [100 100 900 550]);

stairs(t*1000, u, 'LineWidth', 2);
hold on;

plot(t*1000, u, 'o', 'MarkerSize', 4);

grid on;

set(gca, 'fontsize', 18, 'linewidth', 1.5);

xlabel('Tempo (ms)', 'fontsize', 20);
ylabel('u[k]', 'fontsize', 20);
title('Sinal de Controle com Perturbação', 'fontsize', 22);

xlim([0 Tf*1000]);

% Configuração para salvar
set(gcf, 'PaperUnits', 'inches');
set(gcf, 'PaperPosition', [0 0 9 5.5]);
set(gcf, 'PaperSize', [9 5.5]);

print('mf_com_perturbacao_sinal_controle.png', '-dpng', '-r300');

% ============================================================
% Gráfico 3: Perturbação aplicada
% ============================================================

figure;

set(gcf, 'Position', [100 100 900 550]);

stairs(t*1000, d, 'LineWidth', 2);

grid on;

set(gca, 'fontsize', 18, 'linewidth', 1.5);

xlabel('Tempo (ms)', 'fontsize', 20);
ylabel('d[k]', 'fontsize', 20);
title('Perturbação Aplicada ao Sistema', 'fontsize', 22);

ylim([0 amp_pert*1.5]);
xlim([0 Tf*1000]);

% Configuração para salvar
set(gcf, 'PaperUnits', 'inches');
set(gcf, 'PaperPosition', [0 0 9 5.5]);
set(gcf, 'PaperSize', [9 5.5]);

print('mf_com_perturbacao_aplicada.png', '-dpng', '-r300');
