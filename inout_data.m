function [input_data, output_data] = inout_data(transfer_function, magnitude, frequencies, Ts, Tf, noise)
    
    time = 0:Ts:Tf;  % Time vector for 10 seconds with a sample rate of 100 Hz
    num_samples = length(time);
    
    % Initialize input and output data arrays
    input_data = zeros(num_samples, length(frequencies));
    output_data = zeros(num_samples, length(frequencies));
    
    for i = 1:length(frequencies)
        % Generate the sine wave with current frequency
        sine_wave = magnitude * sin(2 * pi * frequencies(i) * time);
        input_data(:, i) = sine_wave;
        
        % Apply the transfer function to the sine wave (system response)
        output_signal = lsim(transfer_function, sine_wave, time);
        
        % Add Gaussian noise to the output
        noisy_output = output_signal + noise * randn(size(output_signal));
        output_data(:, i) = noisy_output;
    end
    
    % Save the input and output data to files
    % save('input_data');
    % save('output_data');
    
    % Optionally, display the input and output data for inspection
    figure;
    plot(time, output_data);
    title('Output Data with Noise');
    xlabel('Time (s)');
    ylabel('Magnitude');
end