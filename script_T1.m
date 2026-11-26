%% Controle de um braço robótico de 3 juntas (Simscape Multibody)
% Modelo: T1.slx | Cada junta é controlada por um PID 2DOF (PD1, PD2, PD3)
% Etapas:
%   1) Sintonia simultânea dos três controladores com looptune
%   2) Simulação da resposta ao degrau e métricas de desempenho
%   3) Redução de cada malha fechada para um modelo de 2ª ordem
%   4) Projeto em frequência de um controlador para a junta 1
%
% Requer: Simulink, Simscape Multibody, Simulink Control Design e
%         Control System Toolbox (MATLAB R2025b ou mais novo).

clear; clc; close all;

%% 1) Sintonia dos controladores PID com looptune
TunedBlocks = {'PD1','PD2','PD3'};
ST0 = slTuner('T1',TunedBlocks);
addPoint(ST0,TunedBlocks);
addPoint(ST0,'Robot/qm');

RefSignals = {'T1/Step 1/q1','T1/Step 2/q2','T1/Step 3/q3'};
addPoint(ST0,RefSignals);

Controls     = TunedBlocks;
Measurements = 'T1/Robot/1';
Options = looptuneOptions('RandomStart',80,'UseParallel',false);
TR  = TuningGoal.StepTracking(RefSignals,Measurements,0.05,0);
ST1 = looptune(ST0,Controls,Measurements,TR,Options);

% Escreve os ganhos sintonizados de volta nos blocos do modelo
writeBlockValue(ST1)

%% 2) Resposta a degraus em instantes diferentes para cada junta
t = 0:0.01:10;
amp   = [0.2 0.4 0.3];   % amplitude do degrau de cada junta [rad]
t_deg = [0.5 1.5 2.0];   % instante do degrau de cada junta [s]

u = zeros(3,numel(t));
for k = 1:3
    u(k, t >= t_deg(k)) = amp(k);
end

CL_sys = getIOTransfer(ST1, RefSignals, 'Robot/1');   % malha fechada 3x3
[y, t_out] = lsim(CL_sys, u', t);

figure('Name','Resposta das juntas');
for k = 1:3
    info = stepinfo(y(:,k), t_out, amp(k), ...
        'RiseTimeLimits',[0.1 0.9], 'SettlingTimeThreshold',0.02);
    fprintf('\nDesempenho da junta q%d:\n', k); disp(info);
    fprintf('Erro em regime permanente q%d: %.4g\n', k, amp(k) - y(end,k));

    subplot(3,1,k);
    plot(t_out, y(:,k), 'b', t, u(k,:), 'r--'); grid on;
    title(sprintf('Resposta da junta q%d', k));
    xlabel('Tempo (s)'); ylabel('Posição (rad)'); legend('Saída','Referência');
end

%% 3) Funções de transferência de malha fechada (diagonal) e redução
G_tf  = cell(1,3);   % FT de malha fechada de cada junta
G_min = cell(1,3);   % após cancelamento de polos/zeros (minreal)
for k = 1:3
    G_tf{k}  = tf(CL_sys(k,k));
    G_min{k} = minreal(G_tf{k});
    fprintf('\nFunção de transferência da junta q%d:\n', k); G_tf{k}
    figure; bode(G_tf{k}, G_min{k}); grid on;
    legend('Original','minreal'); title(sprintf('Junta %d: original x minreal', k));
end

%% Ajuste de um modelo de 2ª ordem wn^2/(s^2 + 2*zeta*wn*s + wn^2) por junta
wn0 = 100; zeta0 = 0.7;                       % chute inicial
opts = optimset('Display','off');
wn   = zeros(1,3);
zeta = zeros(1,3);
G_red = cell(1,3);
for k = 1:3
    p = fminsearch(@(par) bode_error(par, G_min{k}), [wn0 zeta0], opts);
    wn(k) = p(1); zeta(k) = p(2);
    G_red{k} = tf(wn(k)^2, [1 2*zeta(k)*wn(k) wn(k)^2]);
    fprintf('Junta %d: wn = %.2f rad/s, zeta = %.3f\n', k, wn(k), zeta(k));

    figure; bode(G_min{k}, 'b', G_red{k}, 'r--'); grid on;
    legend('Original','Reduzido');
    title(sprintf('Comparação de Bode da junta %d', k));
end

%% 4) Projeto de controlador para a primeira junta
% Requisitos: sobressinal <= 5 %, tempo de acomodação (2 %) <= 0.3 s,
%             erro nulo em regime permanente.
s  = tf('s');
Up = 0.05;
ts = 0.3;

% Malha aberta equivalente ao modelo reduzido da junta 1:
%   T = wn^2/(s^2 + 2*zeta*wn*s + wn^2)  ->  G = wn^2/(s*(s + 2*zeta*wn))
% Valores obtidos no ajuste usado no projeto: wn^2 = 2403, 2*zeta*wn = 416.2
G1_FTMA = 2403/(s^2 + 416.2*s);
% (para usar o ajuste desta execução: G1_FTMA = wn(1)^2/(s*(s + 2*zeta(1)*wn(1)));)

% Especificações em frequência a partir dos requisitos no tempo
zeta_d = sqrt(log(Up)^2/(log(Up)^2 + pi^2));                        % ~0.69
PM_d   = atand(2*zeta_d/sqrt(-2*zeta_d^2 + sqrt(1 + 4*zeta_d^4)));  % ~65 graus
w_bw   = 4/(zeta_d*ts)*sqrt((1 - 2*zeta_d^2) + sqrt(4*zeta_d^4 - 4*zeta_d^2 + 2));
fprintf('\nzeta = %.3f | margem de fase desejada = %.1f graus | w_BW = %.1f rad/s\n', ...
        zeta_d, PM_d, w_bw);

figure; bode(G1_FTMA, logspace(-1,4,2000)); grid on; title('Malha aberta da junta 1');

% Controlador obtido no sisotool (polo na origem -> erro nulo ao degrau)
C1 = 23.343*(s + 7.6)*(s + 47.11)/(s*(s + 80.02));

T1_mf = feedback(C1*G1_FTMA, 1);
[GM, PM, ~, wc] = margin(C1*G1_FTMA);
info1 = stepinfo(T1_mf, 'SettlingTimeThreshold', 0.02);
fprintf('Malha projetada: sobressinal = %.2f %% | ts = %.3f s | MF = %.1f graus em %.1f rad/s\n', ...
        info1.Overshoot, info1.SettlingTime, PM, wc);

figure; step(T1_mf, 1); grid on; title('Junta 1 com o controlador projetado (modelo reduzido)');

%% Funções locais (em scripts, precisam ficar no fim do arquivo)
function err = bode_error(params, sys_ref)
% Erro quadrático entre a resposta em frequência de sys_ref e do modelo
% de 2ª ordem definido por params = [wn zeta]
    wn_p   = params(1);
    zeta_p = params(2);
    sys_r  = tf(wn_p^2, [1 2*zeta_p*wn_p wn_p^2]);
    [mag_o, ph_o, w] = bode(sys_ref);
    [mag_r, ph_r]    = bode(sys_r, w);
    err = sum((squeeze(mag_o) - squeeze(mag_r)).^2) + ...
          sum((squeeze(ph_o)  - squeeze(ph_r)).^2);
end
