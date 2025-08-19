function [Kp_opt, Ki_opt, Kd_opt] = optimize_pid(Kp, Ki, Kd, G, G_des, alpha, num_iter)
    % Inputs:
    % Kp, Ki, Kd: Initial PID gains
    % G: Transfer function of the real plant
    % G_des: Desired system transfer function
    % alpha: Learning rate
    % num_iter: Number of iterations for gradient descent
    
    % Initialize PID gains
    Kp_opt = Kp;
    Ki_opt = Ki;
    Kd_opt = Kd;
    
    % Define small epsilon for finite difference
    epsilon = 1e-5;

    for iter = 1:num_iter
        % Create PID controller
        pid_gain = pid(Kp_opt, Ki_opt, Kd_opt);
        % Compute closed-loop system
        Gc = feedback(pid_gain * G, 1);
        
        % Compute step responses
        [y_Gc, t] = step(Gc);
        [y_Gdes, ~] = step(G_des, t); % Match time vectors
        
        % Compute cost function
        J = trapz(t, (y_Gc - y_Gdes).^2);
        
        % Compute gradients using finite differences
        dJ_dKp = (compute_cost(Kp_opt + epsilon, Ki_opt, Kd_opt, G, G_des) - J) / epsilon;
        dJ_dKi = (compute_cost(Kp_opt, Ki_opt + epsilon, Kd_opt, G, G_des) - J) / epsilon;
        dJ_dKd = (compute_cost(Kp_opt, Ki_opt, Kd_opt + epsilon, G, G_des) - J) / epsilon;
        
        % Update PID gains
        Kp_opt = Kp_opt - alpha * dJ_dKp;
        Ki_opt = Ki_opt - alpha * dJ_dKi;
        Kd_opt = Kd_opt - alpha * dJ_dKd;
    end
end