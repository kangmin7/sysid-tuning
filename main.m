%% Create Random Plant

close all; clear; clc;

% Second-order transfer function
MAX_Kn = 0.6; % DC gain
MIN_Kn = 0.3;

MAX_Wn = 5; % Natural Frequency
MIN_Wn = 1;

MAX_Zn = 0.9; % Damping Ratio
MIN_Zn = 0.3;

Kn = MIN_Kn + (MAX_Kn - MIN_Kn) * rand;
Wn = MIN_Wn + (MAX_Wn - MIN_Wn) * rand;
Zn = MIN_Zn + (MAX_Zn - MIN_Zn) * rand;

% Create transfer function
numerator = Kn*Wn^2;
denominator = [1 2*Zn*Wn Wn^2];

G = tf(numerator, denominator);
display(G);


%% Create Input and Output Data

Ts = 0.01; % Sampling Time
Tf = 30; % Final Time
magnitude = 1;
frequency_range = [1 3]*0.1;
num_frequencies = 10;
noise = 0.05;
frequencies = linspace(frequency_range(1), frequency_range(2), num_frequencies);

[input_data, output_data] = inout_data(G, magnitude, frequencies, Ts, Tf, noise);

%% System Identification

G_est = sysid(input_data, output_data, frequencies, Ts);

display(G);
display(G_est);

%% PID Gain Tuning via Pole Placement

Wc = 5; % Closed-loop Natural Frequency
Zc = 0.707; % Closed-loop Damping Ratio
a = Zc*Wc*3; % Location of Third Pole

[Kp, Ki, Kd] = pid_tuning(G_est, Wc, Zc, a); % PID Tuning based on Estimated Plant
pid_gain = pid(Kp, Ki, Kd);

G_des = tf(Wc^2, [1 2*Zc*Wc Wc^2]); % Desired System
Gc = feedback(pid_gain*G, 1); % Apply PID on Real Plant

%% Optimize PID Gain

alpha = 1;
num_iter = 100;
num_particles = 100;

% [Kp_opt, Ki_opt, Kd_opt] = optimize_pid(Kp, Ki, Kd, G, G_des, alpha, num_iter);
[Kp_opt, Ki_opt, Kd_opt] = pso_pid(G, G_des, num_particles, num_iter);

pid_gain_opt = pid(Kp_opt, Ki_opt, Kd_opt);

Gc_opt = feedback(pid_gain_opt*G, 1); % Apply PID on Real Plant

% Step Response
figure, hold on
step(G)
step(G_des)
step(Gc)
step(Gc_opt)
legend('Open-loop', 'Desired', 'Closed-loop (Pole Placement)', 'Closed-loop (Optimized)')

% Pole-zero Map
figure, hold on
pzmap(G)
pzmap(G_des)
pzmap(Gc)
pzmap(Gc_opt)
legend('Open loop', 'Desired', 'Closed-loop (Pole Placement)', 'Closed-loop (Optimized)')