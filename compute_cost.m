function J = compute_cost(Kp, Ki, Kd, G, G_des)
    % Helper function to compute the cost function for given PID gains
    pid_gain = pid(Kp, Ki, Kd);
    Gc = feedback(pid_gain * G, 1);
    [y_Gc, t] = step(Gc);
    [y_Gdes, ~] = step(G_des, t); % Match time vectors
    J = trapz(t, (y_Gc - y_Gdes).^2);
end