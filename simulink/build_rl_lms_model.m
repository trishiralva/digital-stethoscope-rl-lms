function mdl = build_rl_lms_model(channel)
%BUILD_RL_LMS_MODEL  Creates and saves rl_lms_equalizer.slx in this folder.
%   build_rl_lms_model            moderate channel
%   build_rl_lms_model('severe')  severe channel
%   Needs Simulink only. No other toolbox is used.
if nargin < 1, channel = 'moderate'; end
p = rl_lms_params(channel);
mdl = 'rl_lms_equalizer';
folder = fileparts(mfilename('fullpath'));
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl); open_system(mdl);
Ts = num2str(p.Ts, 17);
set_param(mdl, 'SolverType','Fixed-step', 'Solver','FixedStepDiscrete', ...
    'FixedStep',Ts, 'StopTime',num2str((p.nSymbols-1)*p.Ts,17), ...
    'ReturnWorkspaceOutputs','on', 'ReturnWorkspaceOutputsName','out');

    function add(lib, name, pos, varargin)
        add_block(['simulink/' lib], [mdl '/' name], 'Position',pos, varargin{:});
    end
    function wire(from, to)
        add_line(mdl, from, to, 'autorouting','on');
    end

% ---- transmitter ----
add('Sources/Uniform Random Number','Random I and Q bits',[30 100 90 140], ...
    'Minimum','-1','Maximum','1','Seed','[11 22]','SampleTime',Ts);
add('Math Operations/Sign','Bit to +1 or -1',[130 105 160 135]);
add('Math Operations/Gain','QPSK mapper',[200 100 250 140],'Gain','1/sqrt(2)');
% ---- channel ----
add('Discrete/Discrete FIR Filter','Multipath ISI channel',[310 95 400 145], ...
    'Coefficients',mat2str(p.h));
add('Sources/Random Number','Channel noise',[310 185 370 225], ...
    'Mean','0','Variance',num2str(p.noiseVar,17),'Seed','[33 44]','SampleTime',Ts);
add('Math Operations/Add','Add noise',[450 102 480 138],'Inputs','++');
% ---- training reference ----
add('Discrete/Delay','Delay 5 symbols',[310 270 370 310], ...
    'DelayLength',num2str(p.delay));
add('Sources/Step','Training on',[450 330 490 360], ...
    'Time',num2str((p.nTrain-0.5)*p.Ts,17),'Before','1','After','0','SampleTime',Ts);
% ---- equalizer and agent ----
add('User-Defined Functions/MATLAB Function','11-tap LMS filter',[570 95 720 235]);
setCode([mdl '/11-tap LMS filter'], sprintf([ ...
    'function [y, e] = fcn(rx, ref, training, muPrev)\n%%#codegen\n' ...
    '[y, e] = lms_filter(rx, ref, training, muPrev);\n']));
add('User-Defined Functions/MATLAB Function','Q-learning agent',[850 170 1000 290]);
setCode([mdl '/Q-learning agent'], sprintf([ ...
    'function [mu, mseDb] = fcn(e, u, muFixed)\n%%#codegen\n' ...
    '[mu, mseDb] = q_learning_agent(e, u, muFixed);\n']));
add('Sources/Uniform Random Number','Exploration',[740 300 800 340], ...
    'Minimum','0','Maximum','1','Seed','[55 66]','SampleTime',Ts);
add('Sources/Constant','Fixed step (0 = RL)',[740 370 800 400], ...
    'Value',num2str(p.muFixed,17),'SampleTime',Ts);
add('Discrete/Unit Delay','Step size for next symbol',[850 420 900 460], ...
    'InitialCondition','0');
% ---- outputs ----
add('Sinks/Scope','Step size mu',[1090 170 1130 210]);
add('Sinks/Scope','Error MSE dB',[1090 250 1130 290]);
logs = {'tx_log',[310 20 370 50]; 'rx_log',[570 20 630 50]; 'y_log',[850 95 910 125]; ...
        'mu_log',[1090 110 1150 140]; 'mse_log',[1090 320 1150 350]};
for k = 1:size(logs,1)
    add('Sinks/To Workspace',logs{k,1},logs{k,2}, ...
        'VariableName',logs{k,1},'SaveFormat','Array');
end

wire('Random I and Q bits/1','Bit to +1 or -1/1');
wire('Bit to +1 or -1/1','QPSK mapper/1');
wire('QPSK mapper/1','Multipath ISI channel/1');
wire('QPSK mapper/1','Delay 5 symbols/1');
wire('QPSK mapper/1','tx_log/1');
wire('Multipath ISI channel/1','Add noise/1');
wire('Channel noise/1','Add noise/2');
wire('Add noise/1','11-tap LMS filter/1');
wire('Add noise/1','rx_log/1');
wire('Delay 5 symbols/1','11-tap LMS filter/2');
wire('Training on/1','11-tap LMS filter/3');
wire('Step size for next symbol/1','11-tap LMS filter/4');
wire('11-tap LMS filter/1','y_log/1');
wire('11-tap LMS filter/2','Q-learning agent/1');
wire('Exploration/1','Q-learning agent/2');
wire('Fixed step (0 = RL)/1','Q-learning agent/3');
wire('Q-learning agent/1','Step size for next symbol/1');
wire('Q-learning agent/1','Step size mu/1');
wire('Q-learning agent/1','mu_log/1');
wire('Q-learning agent/2','Error MSE dB/1');
wire('Q-learning agent/2','mse_log/1');

save_system(mdl, fullfile(folder, [mdl '.slx']));
end

function setCode(blockPath, code)
try                                      % newer releases
    cfg = get_param(blockPath, 'MATLABFunctionConfiguration');
    cfg.FunctionScript = code;
catch                                    % older releases
    chart = find(sfroot, '-isa','Stateflow.EMChart', 'Path',blockPath);
    chart.Script = code;
end
end
