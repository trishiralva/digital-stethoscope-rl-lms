function r = report_results(tx, rx, y, mu, mse, p)
%REPORT_RESULTS  Counts wrong bits after training and plots the run.
tx = rows(tx); rx = rows(rx); y = rows(y); mu = mu(:); mse = mse(:);
N = size(tx,1);
n = (p.nTrain + p.delay + 1 : N).';
r.bits        = 2*numel(n);
r.wrongBefore = sum(sum((rx(n,:) < 0) ~= (tx(n-p.rawDelay,:) < 0)));
r.wrongAfter  = sum(sum((y(n,:)  < 0) ~= (tx(n-p.delay,:)  < 0)));
fprintf('Channel %s, %d bits after training\n', p.channel, r.bits);
fprintf('  Wrong bits before equalizer: %d (BER %.2e)\n', r.wrongBefore, r.wrongBefore/r.bits);
if r.wrongAfter == 0
    fprintf('  Wrong bits after equalizer:  0 (BER below %.1e, 95%% confidence)\n', 3/r.bits);
else
    fprintf('  Wrong bits after equalizer:  %d (BER %.2e)\n', r.wrongAfter, r.wrongAfter/r.bits);
end

figure('Name','RL-LMS equalizer');
m = n(max(1,end-1999):end);
subplot(2,2,1); plot(rx(m,1), rx(m,2), '.'); axis([-2 2 -2 2]); axis square; grid on
title('Before equalizer'); xlabel('I'); ylabel('Q');
subplot(2,2,2); plot(y(m,1), y(m,2), '.'); axis([-2 2 -2 2]); axis square; grid on
title('After equalizer'); xlabel('I'); ylabel('Q');
subplot(2,2,3); plot(mse); grid on
title('Smoothed error (MSE)'); xlabel('Symbol'); ylabel('dB');
subplot(2,2,4); semilogy(mu, '.'); grid on
title('Step size chosen'); xlabel('Symbol'); ylabel('\mu');
end

function a = rows(a)
% To Workspace may store a 2-element signal as 2-by-1-by-N. Return N-by-2.
a = squeeze(a);
if size(a,1) == 2 && size(a,2) ~= 2, a = a.'; end
end
