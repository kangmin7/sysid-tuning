function [Kp_opt, Ki_opt, Kd_opt] = pso_pid(G, G_des, num_particles, num_iter)
    % Inputs:
    % G: Real plant transfer function
    % G_des: Desired system transfer function
    % num_particles: Number of particles in the swarm
    % num_iterations: Number of iterations

    % PSO parameters
    omega = 0.7;        % Inertia weight
    c1 = 1.5;           % Cognitive coefficient
    c2 = 1.5;           % Social coefficient

    % PID parameter bounds
    Kp_min = 0; Kp_max = 10;
    Ki_min = 0; Ki_max = 10;
    Kd_min = 0; Kd_max = 10;

    % Initialize particle positions and velocities
    particles = [rand(num_particles, 1) * (Kp_max - Kp_min) + Kp_min, ...
                 rand(num_particles, 1) * (Ki_max - Ki_min) + Ki_min, ...
                 rand(num_particles, 1) * (Kd_max - Kd_min) + Kd_min];
    velocities = zeros(num_particles, 3);

    % Initialize personal best and global best
    pBest = particles; % Personal best positions
    pBest_scores = inf(num_particles, 1); % Personal best fitness scores
    [gBest, gBest_score] = deal(particles(1, :), inf); % Global best

    % PSO loop
    for iter = 1:num_iter
        for i = 1:num_particles
            % Evaluate fitness
            pid_gain = pid(particles(i, 1), particles(i, 2), particles(i, 3));
            Gc = feedback(pid_gain * G, 1); % Closed-loop system
            [y_Gc, t] = step(Gc);
            [y_Gdes, ~] = step(G_des, t); % Match time vectors
            fitness = trapz(t, (y_Gc - y_Gdes).^2); % Integral of squared error
            
            % Update personal best
            if fitness < pBest_scores(i)
                pBest_scores(i) = fitness;
                pBest(i, :) = particles(i, :);
            end

            % Update global best
            if fitness < gBest_score
                gBest_score = fitness;
                gBest = particles(i, :);
            end
        end

        % Update particle velocities and positions
        for i = 1:num_particles
            r1 = rand();
            r2 = rand();
            velocities(i, :) = omega * velocities(i, :) + ...
                               c1 * r1 * (pBest(i, :) - particles(i, :)) + ...
                               c2 * r2 * (gBest - particles(i, :));
            particles(i, :) = particles(i, :) + velocities(i, :);
        end

        % Ensure particles stay within bounds
        particles(:, 1) = max(min(particles(:, 1), Kp_max), Kp_min); % Kp
        particles(:, 2) = max(min(particles(:, 2), Ki_max), Ki_min); % Ki
        particles(:, 3) = max(min(particles(:, 3), Kd_max), Kd_min); % Kd
    end

    % Return optimized PID gains
    Kp_opt = gBest(1);
    Ki_opt = gBest(2);
    Kd_opt = gBest(3);
end
