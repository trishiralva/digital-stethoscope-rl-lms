% Builds the Simulink model, runs it and plots the result.
% Change the channel to 'severe' or 'phase1' to try the others.
channel = 'moderate';
mdl = build_rl_lms_model(channel);
out = sim(mdl);
report_results(out.tx_log, out.rx_log, out.y_log, out.mu_log, out.mse_log, rl_lms_params(channel));
