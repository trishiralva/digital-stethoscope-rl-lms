function [y, e] = lms_filter(rx, ref, training, muPrev)
%LMS_FILTER  11-tap complex LMS equalizer, one symbol per call. %#codegen
%   rx, ref, y, e are [I; Q]. ref is the sent symbol delayed by 5.
%   muPrev is the step size chosen on the previous symbol. The weight update
%   for symbol n-1 is applied here before symbol n is filtered, which gives the
%   same weights as updating at the end of symbol n-1 (as the firmware does).
persistent w x ePrev
if isempty(w)
    w = complex(zeros(11,1)); w(6) = complex(1,0);   % start as a pure delay
    x = complex(zeros(11,1));
    ePrev = complex(0,0);
end
w = w + muPrev * x * conj(ePrev);                    % LMS update

x(2:11) = x(1:10);
x(1) = complex(rx(1), rx(2));
yc = complex(0,0);
for k = 1:11
    yc = yc + conj(w(k)) * x(k);
end

if training > 0.5
    d = complex(ref(1), ref(2));                     % known symbol
else
    a = 1/sqrt(2);                                   % decision-directed
    dr = a; di = a;
    if real(yc) < 0, dr = -a; end
    if imag(yc) < 0, di = -a; end
    d = complex(dr, di);
end
ePrev = d - yc;
y = [real(yc); imag(yc)];
e = [real(ePrev); imag(ePrev)];
end
