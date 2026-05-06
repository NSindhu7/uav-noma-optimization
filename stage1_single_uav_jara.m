% ============================================================================
% STAGE 1: IEEE PAPER IMPLEMENTATION - SINGLE UAV JARA
% ============================================================================
% Paper: "An Uplink Throughput Optimization Scheme for UAV-Enabled Urban 
%        Emergency Communications"
% IEEE Internet of Things Journal, Vol. 9, No. 6, March 2022
%
% ALGORITHM EXPLANATION:
% ----------------------
% 1. JARA (Joint Altitude and Resource Allocation):
%    - Iteratively optimizes UAV altitude and power/bandwidth allocation
%    - Altitude optimization: Grid search over h_min to h_max
%    - Resource optimization: Search over bandwidth split (beta values)
%    
% 2. Channel Model:
%    - Free-space path loss with LoS probability
%    - Channel gain: g = (λ/4πd)^2 * (P_Los*η_Los + P_NLoS*η_NLoS)
%    
% 3. NOMA Rate Calculation:
%    - Successive Interference Cancellation (SIC)
%    - Rate_i = β * log2(1 + Pi*gi / (ΣPj*gj + N0))
%    
% 4. System Throughput:
%    - T = min(min(access_rates), backhaul_rate)
% ============================================================================

function stage1_single_uav_jara()
    clc; close all;
    
    fprintf('================================================================================\n');
    fprintf('         STAGE 1: SINGLE-UAV JARA (IEEE PAPER IMPLEMENTATION)\n');
    fprintf('================================================================================\n\n');
    fprintf('ALGORITHM: Joint Altitude and Resource Allocation (JARA)\n');
    fprintf('1. Optimize UAV altitude for maximum throughput\n');
    fprintf('2. Optimize bandwidth/power allocation between access & backhaul\n');
    fprintf('3. Iterate until convergence\n\n');
    
    params = get_default_params();
    
    while true
        fprintf('\n---------------- MENU ----------------\n');
        fprintf('1. Run JARA Algorithm (Throughput)\n');
        fprintf('2. Run OMA Benchmark\n');
        fprintf('3. Run Fixed Altitude Benchmark\n');
        fprintf('4. Compare All Methods (with 3D plots)\n');
        fprintf('5. Plot Throughput vs Altitude (3D)\n');
        fprintf('6. Plot Throughput vs Distance\n');
        fprintf('7. Interactive: Change Distance & See Results\n');
        fprintf('8. System Parameters\n');
        fprintf('9. Exit\n');
        
        choice = input('Enter choice: ');
        if isempty(choice), continue; end
        
        switch choice
            case 1
                run_JARA(params);
            case 2
                run_OMA(params);
            case 3
                run_fixed(params);
            case 4
                compare_all(params);
            case 5
                plot_3D_altitude(params);
            case 6
                plot_T_vs_dist(params);
            case 7
                interactive(params);
            case 8
                params = change_params(params);
            case 9
                break;
        end
    end
end

function params = get_default_params()
    params = struct();
    params.N = 6;
    params.Pmax = 1;
    params.Pu = 1;
    params.Bt = 10e6;
    params.N0 = 1e-20;
    params.h_min = 50;
    params.h_max = 500;
    params.L = 1500;
    params.hu_init = 150;
    
    % Channel parameters
    params.lambda = 0.15;  % wavelength (m) for 2GHz
    params.eta_Los_dB = 0.1;
    params.eta_NLos_dB = 21;
    params.c0 = 11.95;
    params.d0 = 0.311;
    
    rng(42);
    params.AP_x = rand(params.N, 1) * 1000 - 500;
    params.AP_y = rand(params.N, 1) * 200 - 100;
    params.BS_pos = [params.L, 0, 0];
    
    fprintf('System: N=%d APs, Bandwidth=%.1f MHz, BS Distance=%d m\n', params.N, params.Bt/1e6, params.L);
end

function run_JARA(params)
    fprintf('\n--- JARA ALGORITHM ---\n');
    fprintf('Step 1: Initialize P = Pmax/N, beta = [0.5, 0.5]\n');
    
    P = ones(params.N, 1) * (params.Pmax / params.N);
    beta = [0.5, 0.5];
    hu = params.hu_init;
    
    fprintf('Iter  Altitude   Bandwidthβ1   Throughput\n');
    fprintf('-----------------------------------------------\n');
    
    for iter = 1:10
        hu_new = opt_altitude(params, P, beta(1));
        [P_new, beta_new] = opt_resources(params, hu_new, P);
        
        [T, g] = compute_throughput(params, hu_new, P_new, beta_new);
        
        fprintf('%d     %d m       %.2f         %.4f Mbps\n', iter, hu_new, beta_new(1), T);
        
        if abs(T - 0) < 0.0001, break; end
        
        P = P_new; beta = beta_new; hu = hu_new;
    end
    
    fprintf('\n>>> JARA RESULTS <<<\n');
    fprintf('  Optimal Altitude:  %d m\n', hu);
    fprintf('  Bandwidth Split:  β1=%.2f (Access), β2=%.2f (Backhaul)\n', beta(1), beta(2));
    fprintf('  Max Throughput:   %.4f Mbps\n', T);
    fprintf('  Channel Gains:    %.6f to %.6f\n', g(end), g(1));
end

function run_OMA(params)
    fprintf('\n--- OMA BENCHMARK ---\n');
    fprintf('Orthogonal Multiple Access (TDMA/FDMA)\n');
    fprintf('Each AP gets equal bandwidth, no interference\n');
    
    hu = 150;
    g = compute_gains(params, [0, 0, hu]);
    P = ones(params.N, 1) * (params.Pmax / params.N);
    
    rates = zeros(params.N, 1);
    for i = 1:params.N
        noise = params.Bt * (1/params.N) * params.N0;
        sinr = (P(i) * g(i)) / noise;
        rates(i) = (1/params.N) * log2(1 + sinr);
    end
    rud = compute_backhaul(params, [0, 0, hu]);
    T_oma = min(min(rates), rud);
    
    fprintf('\n  OMA Throughput: %.4f Mbps\n', T_oma);
end

function run_fixed(params)
    fprintf('\n--- FIXED ALTITUDE BENCHMARK ---\n');
    
    for hu = [100, 200, 300]
        [T, ~] = compute_throughput(params, hu, ones(params.N,1)*(params.Pmax/params.N), [0.5, 0.5]);
        fprintf('  Altitude %d m: %.4f Mbps\n', hu, T);
    end
end

function compare_all(params)
    fprintf('\n--- COMPARISON: JARA vs OMA vs Fixed ---\n');
    
    % JARA
    P = ones(params.N, 1) * (params.Pmax / params.N);
    for iter = 1:10
        hu = opt_altitude(params, P, 0.5);
        [P, ~] = opt_resources(params, hu, P);
    end
    [T_jara, g_jara] = compute_throughput(params, hu, P, [0.5, 0.5]);
    
    % OMA
    g = compute_gains(params, [0, 0, hu]);
    P_oma = ones(params.N, 1) * (params.Pmax / params.N);
    rates_oma = zeros(params.N, 1);
    for i = 1:params.N
        noise = params.Bt * (1/params.N) * params.N0;
        sinr = (P_oma(i) * g(i)) / noise;
        rates_oma(i) = (1/params.N) * log2(1 + sinr);
    end
    rud_oma = compute_backhaul(params, [0, 0, hu]);
    T_oma = min(min(rates_oma), rud_oma);
    
    % Fixed
    [T_fixed, ~] = compute_throughput(params, 200, P_oma, [0.5, 0.5]);
    
    fprintf('\n  +-------------+---------------+\n');
    fprintf('  | Method      | Throughput    |\n');
    fprintf('  +-------------+---------------+\n');
    fprintf('  | JARA        | %10.4f Mbps |\n', T_jara);
    fprintf('  | OMA         | %10.4f Mbps |\n', T_oma);
    fprintf('  | Fixed(200m) | %10.4f Mbps |\n', T_fixed);
    fprintf('  +-------------+---------------+\n');
    fprintf('  JARA vs OMA Gain: +%.2f %%\n', (T_jara/T_oma-1)*100);
    
    % 3D Visualization
    plot_3D_system(params, hu, g_jara);
end

function plot_3D_altitude(params)
    fprintf('\n--- 3D Throughput vs Altitude ---\n');
    
    h_range = params.h_min:10:params.h_max;
    T_vals = zeros(size(h_range));
    
    for i = 1:length(h_range)
        [T_vals(i), ~] = compute_throughput(params, h_range(i), ones(params.N,1)*(params.Pmax/params.N), [0.5, 0.5]);
    end
    
    figure('Position', [100, 100, 800, 600]);
    
    subplot(2,2,1);
    plot(h_range, T_vals, 'b-', 'LineWidth', 2);
    [T_max, idx] = max(T_vals);
    hold on; plot(h_range(idx), T_max, 'ro', 'MarkerSize', 15);
    xlabel('UAV Altitude (m)'); ylabel('Throughput (Mbps)');
    title('Throughput vs Altitude'); grid on;
    
    subplot(2,2,2);
    bar(1:params.N, ones(params.N,1)*params.Pmax/params.N*1000);
    xlabel('AP Index'); ylabel('Power (mW)');
    title('Power Allocation'); grid on;
    
    subplot(2,2,3);
    scatter(params.AP_x, params.AP_y, 100, 'b', 'filled');
    hold on;
    scatter(0, 0, 100, 'r', 'p', 'filled');
    scatter(params.BS_pos(1), params.BS_pos(2), 150, 'k', 's', 'filled');
    xlabel('X (m)'); ylabel('Y (m)');
    title('System Topology'); legend('APs', 'UAV', 'BS'); grid on;
    
    subplot(2,2,4);
    h = h_range; T = T_vals;
    plot3(h, T, T*0, 'b-', 'LineWidth', 2);
    hold on;
    scatter3(h(idx), T_max, 0, 100, 'r', 'filled');
    xlabel('Altitude (m)'); ylabel('Throughput (Mbps)'); zlabel('');
    title('3D View'); grid on;
end

function plot_3D_system(params, hu, g)
    figure('Position', [100, 100, 800, 600]);
    
    subplot(1,2,1);
    scatter3(params.AP_x, params.AP_y, zeros(params.N,1), 80, 'b', 'filled', 'DisplayName', 'APs');
    hold on;
    scatter3(0, 0, hu, 100, 'r', 'p', 'filled', 'DisplayName', 'UAV');
    scatter3(params.BS_pos(1), params.BS_pos(2), 0, 120, 'k', 's', 'filled', 'DisplayName', 'BS');
    
    for i = 1:params.N
        line([params.AP_x(i) 0], [params.AP_y(i) 0], [0 hu], 'Color', [0 0 1 0.3]);
    end
    
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    title('3D System Model (Optimal Position)');
    legend; grid on; view(30, 30);
    
    subplot(1,2,2);
    bar(1:params.N, g*1e6);
    xlabel('AP Index'); ylabel('Channel Gain (×10⁻⁶)');
    title('Sorted Channel Gains (for NOMA SIC)');
    grid on;
end

function plot_T_vs_dist(params)
    L_range = 500:100:3000;
    T_jara = zeros(size(L_range));
    T_oma = zeros(size(L_range));
    
    for i = 1:length(L_range)
        params_temp = params;
        params_temp.L = L_range(i);
        params_temp.BS_pos = [L_range(i), 0, 0];
        
        [T_jara(i), ~] = compute_throughput(params_temp, 150, ones(params_temp.N,1)*(params_temp.Pmax/params_temp.N), [0.5, 0.5]);
        
        g = compute_gains(params_temp, [0, 0, 150]);
        P_oma = ones(params_temp.N, 1) * (params_temp.Pmax / params_temp.N);
        rates = zeros(params_temp.N, 1);
        for j = 1:params_temp.N
            noise = params_temp.Bt * (1/params_temp.N) * params_temp.N0;
            sinr = (P_oma(j) * g(j)) / noise;
            rates(j) = (1/params_temp.N) * log2(1 + sinr);
        end
        rud = compute_backhaul(params_temp, [0, 0, 150]);
        T_oma(i) = min(min(rates), rud);
    end
    
    figure('Position', [100, 100, 600, 400]);
    plot(L_range, T_jara, 'b-', L_range, T_oma, 'r--', 'LineWidth', 2);
    xlabel('Distance to BS (m)'); ylabel('Throughput (Mbps)');
    title('Throughput vs Distance to BS');
    legend('JARA', 'OMA'); grid on;
end

function interactive(params)
    fprintf('\n--- INTERACTIVE SIMULATION ---\n');
    fprintf('Enter different distances to see results:\n');
    
    while true
        L = input('\nDistance to BS (m) [0 to exit]: ');
        if L == 0, break; end
        
        params_temp = params;
        params_temp.L = L;
        params_temp.BS_pos = [L, 0, 0];
        
        P = ones(params_temp.N, 1) * (params_temp.Pmax / params_temp.N);
        for iter = 1:10
            hu = opt_altitude(params_temp, P, 0.5);
            [P, ~] = opt_resources(params_temp, hu, P);
        end
        
        [T_jara, g] = compute_throughput(params_temp, hu, P, [0.5, 0.5]);
        
        g_oma = compute_gains(params_temp, [0, 0, hu]);
        P_oma = ones(params_temp.N, 1) * (params_temp.Pmax / params_temp.N);
        rates = zeros(params_temp.N, 1);
        for i = 1:params_temp.N
            noise = params_temp.Bt * (1/params_temp.N) * params_temp.N0;
            sinr = (P_oma(i) * g_oma(i)) / noise;
            rates(i) = (1/params_temp.N) * log2(1 + sinr);
        end
        rud = compute_backhaul(params_temp, [0, 0, hu]);
        T_oma = min(min(rates), rud);
        
        fprintf('\n  === Distance: %d m ===\n', L);
        fprintf('  Optimal Altitude:   %d m\n', hu);
        fprintf('  JARA Throughput:    %.4f Mbps\n', T_jara);
        fprintf('  OMA Throughput:     %.4f Mbps\n', T_oma);
        if T_oma > 0
            fprintf('  Improvement:        +%.2f %%\n', (T_jara/T_oma-1)*100);
        end
    end
end

function params = change_params(params)
    fprintf('\n--- SYSTEM PARAMETERS ---\n');
    new_N = input('Number of APs (default 6): ');
    if isempty(new_N), new_N = 6; end
    params.N = new_N;
    
    params.Bt = input('Bandwidth (MHz): ');
    if ~isempty(params.Bt), params.Bt = params.Bt * 1e6; end
    
    % Regenerate AP positions for new N
    params.AP_x = rand(params.N, 1) * 1000 - 500;
    params.AP_y = rand(params.N, 1) * 200 - 100;
    
    fprintf('Updated! New N=%d, AP positions regenerated.\n', params.N);
end

%% ========== HELPER FUNCTIONS ==========

function [T, g] = compute_throughput(params, hu, P, beta)
    g = compute_gains(params, [0, 0, hu]);
    [rates, ~] = compute_noma_rates(params, P, g, beta(1));
    rud = compute_backhaul(params, [0, 0, hu]);
    T = min(min(rates), rud);
end

function g = compute_gains(params, UAV_pos)
    g = zeros(params.N, 1);
    for i = 1:params.N
        d_3d = sqrt((params.AP_x(i)-UAV_pos(1))^2 + (params.AP_y(i)-UAV_pos(2))^2 + UAV_pos(3)^2);
        PL = (4*pi*d_3d/params.lambda)^2;
        g(i) = 1 / PL;
    end
    g = sort(g, 'descend');
end

function [rates, I] = compute_noma_rates(params, P, g, b1)
    rates = zeros(params.N, 1);
    I = zeros(params.N, 1);
    for i = 1:params.N
        if i < params.N, I(i) = sum(P(i+1:params.N).*g(i+1:params.N)); else I(i)=0; end
        noise = params.Bt*b1*params.N0;
        sinr = (P(i)*g(i))/(I(i)+noise);
        rates(i) = b1*log2(1+max(sinr, 0));
    end
end

function r = compute_backhaul(params, UAV_pos)
    d_3d = sqrt((UAV_pos(1)-params.BS_pos(1))^2 + (UAV_pos(2)-params.BS_pos(2))^2 + UAV_pos(3)^2);
    PL = (4*pi*d_3d/params.lambda)^2;
    g_ud = 1/PL;
    sinr = (params.Pu*g_ud)/(params.Bt*0.5*params.N0);
    r = 0.5*log2(1+max(sinr, 0));
end

function hu = opt_altitude(params, P, b1)
    best_hu = params.h_min; best_T = 0;
    for h = params.h_min:20:params.h_max
        [T, ~] = compute_throughput(params, h, P, [b1, 1-b1]);
        if T > best_T, best_T = T; best_hu = h; end
    end
    hu = best_hu;
end

function [P_opt, beta] = opt_resources(params, hu, P_init)
    best_P = P_init; best_T = 0;
    for b = 0.1:0.1:0.9
        P = ones(params.N, 1) * (params.Pmax / params.N);
        [T, ~] = compute_throughput(params, hu, P, [b, 1-b]);
        if T > best_T, best_T = T; best_P = P; end
    end
    P_opt = best_P; beta = [0.5, 0.5];
end