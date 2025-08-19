function G_est = sysid(input_data, output_data, frequencies, Ts)
    
    for i=1:length(frequencies)
        f = frequencies(i);
    
        input = input_data(:,i);
        output = output_data(:,i);

        % Transient input and output
        N = length(input);
        input = input(ceil(N/2):end);
        output = output(ceil(N/2):end);
    
        time = 0:Ts:(length(input)-1)*Ts ; time = time';
    
        coef1 = lsqcurvefit(@(coef1, Time) coef1(1)*sin( 2*pi*f*Time + coef1(2) ) + coef1(3), [max(input) 0 (max(input)+min(input))/2], time, input) ;
        coef2 = lsqcurvefit(@(coef2, Time) coef2(1)*sin( 2*pi*f*Time + coef2(2) ) + coef2(3), [max(output) 0 (max(output)+min(output))/2], time, output) ;
    
        mag1  = coef1(1) ; % estimated magnitude
        phs1  = coef1(2) ; % estimated phase
        bias1  = coef1(3) ; % estimated bias
    
        mag2  = coef2(1) ; % estimated magnitude
        phs2  = coef2(2) ; % estimated phase
        bias2  = coef2(3) ; % estimated bias
    
        if mag1 < 0
            mag1 = -mag1;
            phs1 = phs1 + pi;
        end

        if mag2 < 0
            mag2 = -mag2;
            phs2 = phs2 + pi;
        end
    
        if phs1 < 0
            phs1 = phs1 + 2*pi;
        end
    
        if phs2 < 0
            phs2 = phs2 + 2*pi;
        end
    
        if phs2 > phs1
            phs1 = phs1 + 2*pi;
        end
    
        if phs1 > phs2+2*pi
            phs2 = phs2 + 2*pi;
        end
    
        estimated_input = mag1 * sin( 2*pi*f*time + phs1 ) + bias1 ;
        estimated_output = mag2 * sin( 2*pi*f*time + phs2 ) + bias2 ;
    
        figure, hold on, grid on
        plot(time, input,'b','linewidth',2)
        plot(time, output, 'r', time, estimated_output,'m:','linewidth',2)
    
        xlabel('Time [sec]'), ylabel('Magnitude'), legend('input', 'measured output', 'estimated output');
   
        str = sprintf('Phase Shift = %4.2f[deg], f_i_n = %4.2f [Hz]', rad2deg((phs1-phs2)), f) ;
        title(str, 'fontsize', 12)
    
        magdiff(i) =mag2/mag1;
        phsdiff(i) =phs2-phs1;
    
    end
    
    Nnum = 0 ; % the number of zeros
    Nden = 2 ; % the number of poles
    
    omega=frequencies*2*pi;
    
    freq_response=magdiff.*exp(1j*phsdiff);
    [num, den] = invfreqs(freq_response,omega,Nnum,Nden);
    G_est = tf(num,den);

    figure, hold on
    plot(omega, 20*log10(magdiff), 'ro')
    bode(G_est)
    plot(omega, rad2deg(phsdiff), 'ro')
    
    % eWn = den(2);
    % eKm = num(1)/den(2);
    % strFreqResp = sprintf('DC gain=%4.2f, Bandwidth=%4.2f[Hz]', eKm, eWn/2/pi);
    
    Wn = sqrt(den(3));
    Kn = num(1)/den(3);
    Z = den(2)/2/Wn;
    title_info = sprintf('DC gain=%4.2f, Bandwidth=%4.2f[Hz], Damping Ratio=%4.2f', Kn, Wn/2/pi, Z);
    
    title(title_info);
end
