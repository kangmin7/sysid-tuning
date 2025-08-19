function [Kp, Ki, Kd] = pid_tuning(G, Wc, Zc, a)
    
    % DC Gain, Natural Frequency, and Damping Ratio of the Plant
    Kn = dcgain(G);
    [Wn, Zn] = damp(G);
    Wn = Wn(1);
    Zn = Zn(1);

    % Go = (Kd*s^2 + Kp*s + Ki)*KnWn^2 / s(s^2 + 2ZWn*s + Wn^2)
    % 
    % Gc (den) = s^3 + 2ZWn*s^2 + Wn^2*s + KdKnWn^2*s^2 + KpKnWn^2*s + KiKnWn^2
    %           = s^3 + (2ZWn + KdKnWn^2)s^2 + (Wn^2 + KpKnWn^2)s + KiKnWn^2
    % 
    %           = (s+a)(s^2 + 2WcZc*s + Wc^2)
    %           = s^3 + (2WcZc + a)*s^2 + (Wc^2 + 2aWcZc)*s + aWc^2
    % 
    % 2ZWn + KdKnWn^2 = 2WcZc + a
    % Wn^2 + KpKnWn^2 = Wc^2 + 2aWcZc
    % KiKnWn^2 = aWc^2

    Kp = (Wc^2 + 2*a*Wc*Zc - Wn^2) / (Kn*Wn^2);
    Ki = a*Wc^2 / (Kn*Wn^2);
    Kd = (2*Wc*Zc + a - 2*Zn*Wn) / (Kn*Wn^2);

end
