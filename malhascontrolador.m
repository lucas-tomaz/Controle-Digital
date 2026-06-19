clear all;
close all;
clc;

% ============================================================
% Simulação em malha fechada sem controlador
% Planta discreta:
% y[k] = 0.9048*y[k-1] + 0.0952*u[k-1]
%
% Sem controlador:
% u[k] = e[k] = r[k] - y[k]
% ============================================================

% Parâmetros da planta discreta
Tam = 100e-6;        % período de amostragem = 100 us
Tf  = 10e-3;         % tempo total de simulação = 10 ms

t = 0:Tam:Tf;
N = length(t);

a = 0.9048;
b = 0.0952;

% Vetores
r = ones(1, N);      % referência degrau unitário
y = zeros(1, N);     % saída da planta
u = zeros(1, N);     % entrada da planta
e = zeros(1, N);     % erro

% ============================================================
% Simulação
% ============================================================

for k = 2:N

    % Erro no instante anterior
    e(k-1) = r(k-1) - y(k-1);

    % Sem controlador: entrada da planta é o próprio erro
    u(k-1) = e(k-1);

    % Atualização da planta discreta
    y(k) = a*y(k-1) + b*u(k-1);

end

% Últimos valores
e(N) = r(N) - y(N);
u(N) = e(N);

% ============================================================
% Indicadores de desempenho
% ============================================================

% Valor final teórico
yss = b / (1 - (a - b));

% Erro em regime permanente
ess = 1 - yss;

% Overshoot em relação ao valor final
PO = ((max(y) - yss)/yss)*100;

if PO < 0
    PO = 0;
end

% Tempo de acomodação 2% em relação ao valor final da saída
tol = 0.02*abs(yss);
ts_ac = NaN;

for k = 1:N
    if all(abs(y(k:end) - yss) <= tol)
        ts_ac = t(k);
        break;
    end
end

fprintf('\n===== Malha fechada sem controlador =====\n');
fprintf('Valor final da saída yss = %.4f\n', yss);
fprintf('Erro em regime permanente ess = %.4f\n', ess);
fprintf('Overshoot = %.2f %%\n', PO);
fprintf('Tempo de acomodação 2%% = %.4f ms\n', ts_ac*1000);

% ============================================================
% Gráfico 1: referência e saída
% ============================================================

figure(1);
plot(t*1000, r, '--', 'LineWidth', 1.5);
hold on;
plot(t*1000, y, 'LineWidth', 1.5);
grid on;
xlabel('Tempo (ms)');
ylabel('Amplitude');
ylim([0 1.5]);
title('Malha fechada sem controlador: referência e saída');
legend('Referência', 'Saída da planta', 'Location', 'southeast');

print('mf_sem_controlador_referencia_saida.png', '-dpng', '-r300');

% ============================================================
% Gráfico 2: entrada da planta
% ============================================================

figure(2);
stairs(t*1000, u, 'LineWidth', 1.5);
grid on;
xlabel('Tempo (ms)');
ylabel('Entrada da planta u[k]');
title('Malha fechada sem controlador: entrada da planta');
ylim([0 1.5]);

print('mf_sem_controlador_entrada_planta.png', '-dpng', '-r300');
