% The same link and equalizer as the Simulink model, in a plain MATLAB loop.
% Runs without Simulink. Use it to check the Simulink result.
channel = 'moderate';
p = rl_lms_params(channel);
clear lms_filter q_learning_agent        % reset their stored weights and Q-table
rand('twister', 1); randn('twister', 1); %#ok<RAND>
N  = p.nSymbols;
tx = sign(rand(N,2) - 0.5) / sqrt(2);
rx = filter(p.h, 1, tx) + sqrt(p.noiseVar)*randn(N,2);
ref = [zeros(p.delay,2); tx(1:N-p.delay,:)];
u  = rand(N,2);
y = zeros(N,2); mu = zeros(N,1); mse = zeros(N,1); muPrev = 0;
for n = 1:N
    [yn, en] = lms_filter(rx(n,:).', ref(n,:).', double(n <= p.nTrain), muPrev);
    [mu(n), mse(n)] = q_learning_agent(en, u(n,:).', p.muFixed);
    muPrev = mu(n);
    y(n,:) = yn.';
end
report_results(tx, rx, y, mu, mse, p);
