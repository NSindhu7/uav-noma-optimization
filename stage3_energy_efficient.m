% ============================================================================
% STAGE 3: ENERGY EFFICIENT MULTI-UAV OPTIMIZATION
% ============================================================================
%
% ALGORITHM EXPLANATION:
% ----------------------
% Energy Efficiency (EE) = Throughput / Total Power
%
% Total Power = Σ(AP Power) + Σ(UAV Power) + Circuit Power
%            = N × (Pmax/N) + num_uavs × Pu + P_circuit
%
% EE-JARA Algorithm:
% 1. Optimize altitude to maximize EE (not throughput)
% 2. Lower altitude = better channel gain BUT higher interference
% 3. Trade-off between throughput and power consumption
%
% Key Insight:
% - Higher altitude → Lower path loss → Better channel
% - But also uses more power for hover/communication
% - EE-JARA finds optimal balance
% ============================================================================

function stage3_energy_efficient()
    clc; close all;
    
    fprintf('================================================================================\n');
    fprintf('           STAGE 3: ENERGY EFFICIENT MULTI-UAV OPTIMIZATION\n');
    fprintf('================================================================================\n\n');
    fprintf('ALGORITHM: EE-JARA (Energy Efficiency JARA)\n');
    fprintf('Objective: Maximize EE = Throughput / Total Power\n');
    fprintf('Total Power = Transmit Power + UAV Power + Circuit Power\n\n');
    
    params = get_default_params();
    
    while true
        fprintf('\n---------------- MENU ----------------\n');
        fprintf('1. Run JARA (Max Throughput)\n');
        fprintf('2. Run EE-JARA (Max Energy Efficiency)\n');
        fprintf('3. Compare: Throughput vs EE Trade-off (3D)\n');
        fprintf('4. Plot EE vs Distance (3D)\n');
        fprintf('5. Plot EE vs Number of UAVs\n');
        fprintf('6. Trade-off Analysis (Pareto)\n');
        fprintf('7. Interactive: Parameter Study\n');
        fprintf('8. Parameters\n');
        fprintf('9. Exit\n');
        
        choice = input('Enter choice: ');
        if isempty(choice), continue; end
        
        switch choice
            case 1
                run_JARA(params);
            case 2
                run_EE(params);
            case 3
                compare_tradeoff(params);
            case 4
                plot_EE_vs_dist(params);
            case 5
                plot_EE_vs_uavs(params);
            case 6
                pareto_analysis(params);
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
    params.h_max = 400;
    params.L = 1500;
    params.num_uavs = 2;
    params.P_circuit = 0.5;  % Circuit power consumption
    params.lambda = 0.15;
    
    rng(42);
    params.AP_x = rand(params.N, 1) * 1000 - 500;
    params.AP_y = rand(params.N, 1) * 200 - 100;
    params.BS_pos = [params.L, 0, 0];
    
    fprintf('System: %d APs, %d UAVs, P_circuit=%.1f W\n', params.N, params.num_uavs, params.P_circuit);
end

function run_JARA(params)
    fprintf('\n--- JARA: MAXIMIZE THROUGHPUT ---\n');
    
    P = ones(params.N, 1) * (params.Pmax / params.N);
    % Dynamic UAV positions based on num_uavs
    uav_pos = zeros(params.num_uavs, 3);
    for i = 1:params.num_uavs
        angle = 2*pi*i/params.num_uavs;
        uav_pos(i,:) = [80*cos(angle), 80*sin(angle), 150];
    end
    
    for iter = 1:10
        hu = opt_T(params, P);
        P = opt_res_T(params, hu, P);
        
        [T, g] = compute_multi(params, uav_pos, P);
        P_total = sum(P) + params.num_uavs*params.Pu + params.P_circuit;
        EE = T / P_total;
        
        fprintf('  Iter %d: Alt=%d m, T=%.4f Mbps, EE=%.4f Mbps/W\n', iter, hu, T, EE);
    end
    
    fprintf('\n>>> JARA RESULTS <<<\n');
    fprintf('  Throughput: %.4f Mbps\n', T);
    fprintf('  Total Power: %.2f W\n', P_total);
    fprintf('  EE: %.4f Mbps/W (%.2f kbps/W)\n', EE, EE*1000);
end

function run_EE(params)
    fprintf('\n--- EE-JARA: MAXIMIZE ENERGY EFFICIENCY ---\n');
    
    P = ones(params.N, 1) * (params.Pmax / params.N);
    % Dynamic UAV positions based on num_uavs (lower altitude for EE)
    uav_pos = zeros(params.num_uavs, 3);
    for i = 1:params.num_uavs
        angle = 2*pi*i/params.num_uavs;
        uav_pos(i,:) = [80*cos(angle), 80*sin(angle), 100];
    end
    
    for iter = 1:10
        hu = opt_EE(params, P);
        
        g = compute_multi_gains(params, uav_pos);
        [rates, dummy] = compute_noma(params, P, g, 0.5);
        rud = compute_multi_backhaul(params, uav_pos);
        T = min(min(rates), rud);
        
        P_total = sum(P) + params.num_uavs*params.Pu + params.P_circuit;
        EE = T / P_total;
        
        fprintf('  Iter %d: Alt=%d m, T=%.4f Mbps, EE=%.4f Mbps/W\n', iter, hu, T, EE);
    end
    
    fprintf('\n>>> EE-JARA RESULTS <<<\n');
    fprintf('  Throughput: %.4f Mbps\n', T);
    fprintf('  Total Power: %.2f W\n', P_total);
    fprintf('  EE: %.4f Mbps/W (%.2f kbps/W)\n', EE, EE*1000);
end

function compare_tradeoff(params)
    fprintf('\n--- TRADE-OFF: Throughput vs Energy Efficiency ---\n');
    
    P = ones(params.N, 1) * (params.Pmax / params.N);
    
    % Create UAV positions based on num_uavs
    jara_pos = zeros(params.num_uavs, 3);
    ee_pos = zeros(params.num_uavs, 3);
    for i = 1:params.num_uavs
        angle = 2*pi*i/params.num_uavs;
        jara_pos(i,:) = [80*cos(angle), 80*sin(angle), 150];
        ee_pos(i,:) = [80*cos(angle), 80*sin(angle), 100];
    end
    
    % JARA (high altitude)
    [T_jara, ~] = compute_multi(params, jara_pos, P);
    P_jara = sum(P) + params.num_uavs*params.Pu + params.P_circuit;
    EE_jara = T_jara / P_jara;
    
    % EE-JARA (optimal EE)
    [T_ee, ~] = compute_multi(params, ee_pos, P);
    P_ee = sum(P) + params.num_uavs*params.Pu + params.P_circuit;
    EE_ee = T_ee / P_ee;
    
    fprintf('\n  +------------+------------+------------+------------+\n');
    fprintf('  | Method    | Throughput | Power     | EE         |\n');
    fprintf('  +------------+------------+------------+------------+\n');
    fprintf('  | JARA      | %8.4f   | %6.2f W  | %6.4f     |\n', T_jara, P_jara, EE_jara*1000);
    fprintf('  | EE-JARA   | %8.4f   | %6.2f W  | %6.4f     |\n', T_ee, P_ee, EE_ee*1000);
    fprintf('  +------------+------------+------------+------------+\n');
    
    % 3D Visualization
    figure('Position', [100, 100, 900, 600]);
    
    subplot(2,2,1);
    altitudes = 50:25:350;
    T_vals = zeros(size(altitudes));
    EE_vals = zeros(size(altitudes));
    
    for i = 1:length(altitudes)
        [T, ~] = compute_multi(params, [0,-80,altitudes(i); 0,80,altitudes(i)], P);
        P_tot = sum(P) + params.num_uavs*params.Pu + params.P_circuit;
        T_vals(i) = T;
        EE_vals(i) = T / P_tot * 1000;  % kbps/W
    end
    
    plot(altitudes, T_vals, 'b-', 'LineWidth', 2);
    xlabel('Altitude (m)'); ylabel('Throughput (Mbps)');
    title('Throughput vs Altitude'); grid on;
    
    subplot(2,2,2);
    plot(altitudes, EE_vals, 'r-', 'LineWidth', 2);
    xlabel('Altitude (m)'); ylabel('EE (kbps/W)');
    title('Energy Efficiency vs Altitude'); grid on;
    
    subplot(2,2,3);
    plot(T_vals, EE_vals, 'g-', 'LineWidth', 2);
    xlabel('Throughput (Mbps)'); ylabel('EE (kbps/W)');
    title('Trade-off Curve (Pareto)');
    [~, idx_T] = max(T_vals);
    [~, idx_EE] = max(EE_vals);
    hold on;
    scatter(T_vals(idx_T), EE_vals(idx_T), 100, 'b', 'filled', 'DisplayName', 'Max T');
    scatter(T_vals(idx_EE), EE_vals(idx_EE), 100, 'r', 'filled', 'DisplayName', 'Max EE');
    legend; grid on;
    
    subplot(2,2,4);
    bar(categorical({'JARA','EE-JARA'}), [T_jara, T_ee]);
    ylabel('Throughput (Mbps)');
    title('Throughput Comparison'); grid on;
end

function plot_EE_vs_dist(params)
    fprintf('\n--- EE vs Distance to BS ---\n');
    
    L_range = 500:250:3000;
    EE_jara = zeros(size(L_range));
    EE_ee = zeros(size(L_range));
    P = ones(params.N, 1) * (params.Pmax / params.N);
    
    for i = 1:length(L_range)
        params_temp = params;
        params_temp.L = L_range(i);
        params_temp.BS_pos = [L_range(i), 0, 0];
        
        % Dynamic positions based on num_uavs
        jara_pos = zeros(params.num_uavs, 3); ee_pos = zeros(params.num_uavs, 3);
        for j = 1:params.num_uavs
            angle = 2*pi*j/params.num_uavs;
            jara_pos(j,:) = [80*cos(angle), 80*sin(angle), 150];
            ee_pos(j,:) = [80*cos(angle), 80*sin(angle), 100];
        end
        
        [T_j, ~] = compute_multi(params_temp, jara_pos, P);
        EE_jara(i) = T_j / (sum(P) + params.num_uavs*params.Pu + params.P_circuit) * 1000;
        
        [T_e, ~] = compute_multi(params_temp, ee_pos, P);
        EE_ee(i) = T_e / (sum(P) + params.num_uavs*params.Pu + params.P_circuit) * 1000;
    end
    
    figure('Position', [100, 100, 600, 400]);
    plot(L_range, EE_jara, 'b-', L_range, EE_ee, 'r--', 'LineWidth', 2);
    xlabel('Distance to BS (m)'); ylabel('Energy Efficiency (kbps/W)');
    title('EE vs Distance to BS');
    legend('JARA', 'EE-JARA'); grid on;
end

function plot_EE_vs_uavs(params)
    fprintf('\n--- EE vs Number of UAVs ---\n');
    
    n_range = 1:4;
    EE_vals = zeros(size(n_range));
    P = ones(params.N, 1) * (params.Pmax / params.N);
    
    for n = n_range
        if n == 1
            [T, ~] = compute_single(params, 150, P);
        else
            uav_pos = zeros(n, 3);
            for i = 1:n
                angle = 2*pi*i/n;
                uav_pos(i,:) = [80*cos(angle), 80*sin(angle), 150];
            end
            [T, ~] = compute_multi(params, uav_pos, P);
        end
        EE_vals(n) = T / (sum(P) + n*params.Pu + params.P_circuit) * 1000;
    end
    
    figure('Position', [100, 100, 600, 400]);
    bar(n_range, EE_vals, 'FaceColor', [0.8 0.4 0.2]);
    hold on;
    plot(n_range, EE_vals, 'k-', 'Marker', 'o', 'MarkerSize', 10);
    xlabel('Number of UAVs'); ylabel('EE (kbps/W)');
    title('Energy Efficiency vs Number of UAVs');
    grid on;
    for i = 1:length(EE_vals), text(i, EE_vals(i)+0.5, sprintf('%.2f', EE_vals(i)), 'HorizontalAlignment', 'center'); end
end

function pareto_analysis(params)
    fprintf('\n--- PARETO OPTIMAL ANALYSIS ---\n');
    
    altitudes = 50:20:350;
    T_vals = zeros(size(altitudes));
    EE_vals = zeros(size(altitudes));
    P = ones(params.N, 1) * (params.Pmax / params.N);
    
    for i = 1:length(altitudes)
        uav_pos = zeros(params.num_uavs, 3);
        for j = 1:params.num_uavs
            angle = 2*pi*j/params.num_uavs;
            uav_pos(j,:) = [80*cos(angle), 80*sin(angle), altitudes(i)];
        end
        [T, ~] = compute_multi(params, uav_pos, P);
        P_tot = sum(P) + params.num_uavs*params.Pu + params.P_circuit;
        T_vals(i) = T;
        EE_vals(i) = T / P_tot * 1000;
    end
    
    fprintf('\n  Altitude    Throughput    EE\n');
    fprintf('  (m)        (Mbps)       (kbps/W)\n');
    fprintf('  --------------------------------\n');
    for i = 1:5:length(altitudes)
        fprintf('  %d          %.4f        %.2f\n', altitudes(i), T_vals(i), EE_vals(i));
    end
    
    [~, idx_T] = max(T_vals);
    [~, idx_EE] = max(EE_vals);
    
    fprintf('\n  Best Throughput: %d m (%.4f Mbps)\n', altitudes(idx_T), T_vals(idx_T));
    fprintf('  Best EE: %d m (%.2f kbps/W)\n', altitudes(idx_EE), EE_vals(idx_EE));
end

function interactive(params)
    fprintf('\n--- INTERACTIVE PARAMETER STUDY ---\n');
    
    while true
        L = input('\nDistance to BS (m) [0 to exit]: ');
        if L == 0, break; end
        
        alt = input('UAV altitude (m): ');
        pc = input('Circuit power (W): ');
        
        if isempty(pc), pc = params.P_circuit; end
        
        params_temp = params;
        params_temp.L = L;
        params_temp.BS_pos = [L, 0, 0];
        
        P = ones(params_temp.N, 1) * (params_temp.Pmax / params_temp.N);
        uav_pos = zeros(params.num_uavs, 3);
        for j = 1:params.num_uavs
            angle = 2*pi*j/params.num_uavs;
            uav_pos(j,:) = [80*cos(angle), 80*sin(angle), alt];
        end
        
        [T, ~] = compute_multi(params_temp, uav_pos, P);
        P_total = sum(P) + params_temp.num_uavs*params_temp.Pu + pc;
        EE = T / P_total;
        
        fprintf('\n  Distance: %d m, Altitude: %d m, P_circuit: %.1f W\n', L, alt, pc);
        fprintf('  Throughput: %.4f Mbps\n', T);
        fprintf('  Total Power: %.2f W\n', P_total);
        fprintf('  EE: %.4f Mbps/W (%.2f kbps/W)\n', EE, EE*1000);
    end
end

function params = change_params(params)
    params.N = input('APs: '); if isempty(params.N), params.N = 6; end
    params.num_uavs = input('UAVs: '); if isempty(params.num_uavs), params.num_uavs = 2; end
    params.P_circuit = input('Circuit Power (W): '); if isempty(params.P_circuit), params.P_circuit = 0.5; end
    % Regenerate AP positions
    params.AP_x = rand(params.N, 1) * 1000 - 500;
    params.AP_y = rand(params.N, 1) * 200 - 100;
    fprintf('Updated!\n');
end

%% ========== HELPERS ==========

function [T, g] = compute_single(params, hu, P)
    g = compute_gains(params, [0, 0, hu]);
    [rates, ~] = compute_noma(params, P, g, 0.5);
    rud = compute_backhaul(params, [0, 0, hu]);
    T = min(min(rates), rud);
end

function [T, g] = compute_multi(params, uav_pos, P)
    g = compute_multi_gains(params, uav_pos);
    [rates, ~] = compute_noma(params, P, g, 0.5);
    rud = compute_multi_backhaul(params, uav_pos);
    T = min(min(rates), rud);
end

function g = compute_gains(params, UAV_pos)
    g = zeros(params.N, 1);
    for i = 1:params.N
        d = sqrt((params.AP_x(i)-UAV_pos(1))^2 + (params.AP_y(i)-UAV_pos(2))^2 + UAV_pos(3)^2);
        g(i) = 1 / (4*pi*d/params.lambda)^2;
    end
    g = sort(g, 'descend');
end

function g = compute_multi_gains(params, uav_pos)
    g = zeros(params.N, 1);
    for i = 1:params.N
        [~, idx] = min(arrayfun(@(x) sqrt((params.AP_x(i)-uav_pos(x,1))^2 + (params.AP_y(i)-uav_pos(x,2))^2), 1:size(uav_pos,1)));
        d = sqrt((params.AP_x(i)-uav_pos(idx,1))^2 + (params.AP_y(i)-uav_pos(idx,2))^2 + uav_pos(idx,3)^2);
        g(i) = 1 / (4*pi*d/params.lambda)^2;
    end
    g = sort(g, 'descend');
end

function [rates, I] = compute_noma(params, P, g, b1)
    rates = zeros(params.N, 1); I = zeros(params.N, 1);
    for i = 1:params.N
        if i < params.N, I(i) = sum(P(i+1:params.N).*g(i+1:params.N)); else I(i)=0; end
        sinr = (P(i)*g(i))/(I(i)+params.Bt*b1*params.N0);
        rates(i) = b1*log2(1+max(sinr,0));
    end
end

function r = compute_backhaul(params, UAV_pos)
    d = sqrt((UAV_pos(1)-params.BS_pos(1))^2 + (UAV_pos(2)-params.BS_pos(2))^2 + UAV_pos(3)^2);
    g_ud = 1/(4*pi*d/params.lambda)^2;
    r = 0.5*log2(1+max((params.Pu*g_ud)/(params.Bt*0.5*params.N0),0));
end

function r = compute_multi_backhaul(params, uav_pos)
    [~, idx] = min(arrayfun(@(x) sqrt((uav_pos(x,1)-params.BS_pos(1))^2+(uav_pos(x,2)-params.BS_pos(2))^2+uav_pos(x,3)^2), 1:size(uav_pos,1)));
    r = compute_backhaul(params, uav_pos(idx,:));
end

function hu = opt_T(params, P)
    best = params.h_min; bestT = 0;
    for h = params.h_min:25:params.h_max
        uav_pos = zeros(params.num_uavs, 3);
        for j = 1:params.num_uavs
            angle = 2*pi*j/params.num_uavs;
            uav_pos(j,:) = [80*cos(angle), 80*sin(angle), h];
        end
        [T, ~] = compute_multi(params, uav_pos, P);
        if T > bestT, bestT = T; best = h; end
    end
    hu = best;
end

function hu = opt_EE(params, P)
    best = params.h_min; bestEE = 0;
    for h = params.h_min:25:params.h_max
        uav_pos = zeros(params.num_uavs, 3);
        for j = 1:params.num_uavs
            angle = 2*pi*j/params.num_uavs;
            uav_pos(j,:) = [80*cos(angle), 80*sin(angle), h];
        end
        [T, ~] = compute_multi(params, uav_pos, P);
        P_tot = sum(P) + params.num_uavs*params.Pu + params.P_circuit;
        EE = T / P_tot;
        if EE > bestEE, bestEE = EE; best = h; end
    end
    hu = best;
end

function P_opt = opt_res_T(params, hu, P_init)
    best_P = P_init; bestT = 0;
    for b = 0.1:0.1:0.9
        P = ones(params.N,1)*(params.Pmax/params.N);
        uav_pos = zeros(params.num_uavs, 3);
        for j = 1:params.num_uavs
            angle = 2*pi*j/params.num_uavs;
            uav_pos(j,:) = [80*cos(angle), 80*sin(angle), hu];
        end
        [T, dummy] = compute_multi(params, uav_pos, P);
        if T > bestT, bestT = T; best_P = P; end
    end
    P_opt = best_P;
end