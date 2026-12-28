function [mu, mseDb] = q_learning_agent(e, u, muFixed)
%Q_LEARNING_AGENT  Picks the LMS step size from the error level. %#codegen
%   e        equalizer error [I; Q]
%   u        two uniform random numbers in [0,1): explore?, which action
%   muFixed  0 = use Q-learning, otherwise return this fixed step size
%   6 states (smoothed error power) x 5 actions (step sizes) = 30 Q-values.
persistent Q mse epsilon state action
muTable = [0.001 0.003 0.008 0.020 0.050];
edges   = [0.003162 0.010 0.031623 0.100 0.316228];  % -25 -20 -15 -10 -5 dB
if isempty(Q)
    Q = zeros(6,5); mse = 1; epsilon = 0.20; state = 6; action = 5;
end

mse = 0.95*mse + 0.05*(e(1)^2 + e(2)^2);
next = 1;
for k = 1:5
    if mse >= edges(k), next = k + 1; end
end
mseDb = 10*log10(mse + 1e-6);

% learn from the last action
reward = -mseDb - 2*muTable(action);
Q(state,action) = Q(state,action) + ...
    0.15*(reward + 0.90*max(Q(next,:)) - Q(state,action));

% choose the next action
if u(1) < epsilon
    a = min(floor(u(2)*5) + 1, 5);
else
    a = 1;
    for k = 2:5
        if Q(next,k) > Q(next,a), a = k; end
    end
end
epsilon = max(0.01, epsilon*0.9995);
state = next; action = a;

mu = muTable(a);
if muFixed > 0, mu = muFixed; end
end
