function p = rl_lms_params(channel)
%RL_LMS_PARAMS  Link settings for the RL-LMS equalizer model.
%   p = rl_lms_params('moderate')  channel 0 of the STM32 firmware (default)
%   p = rl_lms_params('severe')    channel 1 of the STM32 firmware
%   p = rl_lms_params('phase1')    three-tap channel from the Phase 1 slides
if nargin < 1, channel = 'moderate'; end
switch channel
    case 'moderate', p.h = [0.2797 0.8791 0.3396 -0.1798]; p.rawDelay = 1;
    case 'severe',   p.h = [0.4500 0.7000 -0.4500 0.3200]; p.rawDelay = 1;
    case 'phase1',   p.h = [0.90 0.45 0.25];               p.rawDelay = 0;
    otherwise, error('Channel must be moderate, severe or phase1.');
end
p.channel   = channel;
p.Ts        = 1e-4;     % symbol time in the model, s
p.nSymbols  = 21200;    % symbols simulated
p.nTrain    = 1200;     % known training symbols, then decision-directed
p.delay     = 5;        % equalizer delay = centre tap of 11
p.noiseVar  = 0.0016;   % Gaussian noise variance on I and on Q. Same variance as
                        % the firmware, which adds three uniform numbers instead.
p.muFixed   = 0;        % 0 = Q-learning picks mu; any other value = fixed LMS step
end
