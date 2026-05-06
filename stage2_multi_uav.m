% ============================================================================
% STAGE 2: MULTI-UAV EXTENSION (Based on IEEE Paper)
% ============================================================================
%
% ALGORITHM EXPLANATION:
% ----------------------
% Multi-UAV JARA extends single-UAV by:
% 1. Each AP connects to its BEST (closest) UAV
% 2. Joint optimization of all UAV positions
% 3. Grid search over X, Y, Z for each UAV
% 4. Backhaul uses the UAV closest to BS
%
% Key Formula:
% - Channel gain: gi = 1/PL(di) where di = distance to nearest UAV
% - Backhaul rate: min(all UAV backhaul rates)
% ============================================================================

function stage2_multi_uav()
    clc; close all;
    
    fprintf('================================================================================\n');
    fprintf('           STAGE 2: MULTI-UAV EXTENSION\n');
    fprintf('================================================================================\n\n');
    fprintf('ALGORITHM: Multi-UAV JARA\n');
    fprintf('1. Each AP connects to nearest UAV\n');
    fprintf('2. Optimize all UAV positions jointly\n');
    fprintf('3. Backhaul from closest UAV to BS\n\n');
    
    params = get_default_params();
    
    while true
        fprintf('\n---------------- MENU ----------------\n');
        fprintf('1. Run Single-UAV JARA (Baseline)\n');
        fprintf('2. Run Multi-UAV JARA\n');
        fprintf('3. Compare: Single vs Multi (with 3D)\n');
        fprintf('4. Plot Throughput vs UAV Count (3D)\n');
        fprintf('5. 3D System Visualization\n');
        fprintf('6. Show AP-to-UAV Assignment\n');
        fprintf('7. Interactive: UAV Positions\n');
        fprintf('8. Parameters\n');
        fprintf('9. Exit\n');
        
        choice = input('Enter choice: ');
        if isempty(choice), continue; end
        
        switch choice
            case 1
                run_single(params);
            case 2
                run_multi(params);
            case 3
                compare(params);
            case 4
                plot_vs_uavs(params);
            case 5
                visualize_3D(params);
            case 6
                interactive(params);
            case 7
                params = change_params(params);
            case 8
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
    params.lambda = 0.15;
    
    rng(42);
    params.AP_x = rand(params.N, 1) * 1000 - 500;
    params.AP_y = rand(params.N, 1) * 200 - 100;
    params.BS_pos = [params.L, 0, 0];
    
    fprintf('System: %d APs, %d UAVs, %.1f MHz\n', params.N, params.num_uavs, params.Bt/1e6);
end

function run_single(params)
    fprintf('\n--- SINGLE-UAV JARA ---\n');
    
    P = ones(params.N, 1) * (params.Pmax / params.N);
    for iter = 1:10
        hu = opt_altitude_single(params, P);
        P = opt_resources_single(params, hu, P);
    end
    
    [T, g] = compute_single(params, 150, P);
    fprintf('  Altitude: %d m, Throughput: %.4f Mbps\n', hu, T);
end

function run_multi(params)
    fprintf('\n--- MULTI-UAV JARA ---\n');
    fprintf('Optimizing %d UAV positions...\n', params.num_uavs);
    
    P = ones(params.N, 1) * (params.Pmax / params.N);
    % Initialize UAV positions based on AP distribution (smarter initialization)
    uav_pos = initialize_uav_positions(params);
    
    for iter = 1:5
        for uav = 1:size(uav_pos,1)
            best_pos = uav_pos(uav,:);
            best_T = 0;
            
            for x = -100:40:100
                for y = -100:40:100
                    for h = params.h_min:30:params.h_max
                        temp = uav_pos; temp(uav,:) = [x, y, h];
                        [T, ~] = compute_multi(params, temp, P);
                        if T > best_T, best_T = T; best_pos = [x, y, h]; end
                    end
                end
            end
            uav_pos(uav,:) = best_pos;
        end
        
        [T, ~] = compute_multi(params, uav_pos, P);
        fprintf('  Iter %d: T=%.4f Mbps\n', iter, T);
    end
    
    fprintf('\n>>> MULTI-UAV RESULTS <<<\n');
    for i = 1:size(uav_pos,1)
        fprintf('  UAV %d: X=%d, Y=%d, Z=%d m\n', i, uav_pos(i,1), uav_pos(i,2), uav_pos(i,3));
    end
end

function compare(params)
    fprintf('\n--- COMPARISON: Single vs Multi-UAV ---\n');
    
    P = ones(params.N, 1) * (params.Pmax / params.N);
    
    % Single
    [T_single, g_single] = compute_single(params, 150, P);
    
    % Multi - use current num_uavs with BETTER positions (spread out to cover APs)
    multi_uav_pos = optimize_uav_positions(params);
    [T_multi, g_multi] = compute_multi(params, multi_uav_pos, P);
    
    fprintf('\n  +---------------+---------------+\n');
    fprintf('  | Configuration | Throughput    |\n');
    fprintf('  +---------------+---------------+\n');
    fprintf('  | Single-UAV    | %10.4f Mbps |\n', T_single);
    fprintf('  | Multi-UAV (%d) | %10.4f Mbps |\n', params.num_uavs, T_multi);
    fprintf('  +---------------+---------------+\n');
    fprintf('  Improvement: +%.2f %%\n', (T_multi/T_single-1)*100);
    
    % Show AP assignment
    fprintf('\n  AP to UAV Assignment:\n');
    for i = 1:params.N
        [~, idx] = min(arrayfun(@(x) sqrt((params.AP_x(i)-multi_uav_pos(x,1))^2 + (params.AP_y(i)-multi_uav_pos(x,2))^2), 1:params.num_uavs));
        fprintf('    AP %d -> UAV %d\n', i, idx);
    end
    
    % 3D Visualization
    figure('Position', [100, 100, 900, 600]);
    
    subplot(2,2,1);
    scatter3(params.AP_x, params.AP_y, zeros(params.N,1), 80, 'b', 'filled', 'DisplayName', 'APs');
    hold on;
    scatter3(0, 0, 150, 100, 'r', 'p', 'filled', 'DisplayName', 'UAV');
    scatter3(params.BS_pos(1), params.BS_pos(2), 0, 120, 'k', 's', 'filled', 'DisplayName', 'BS');
    for i = 1:params.N
        line([params.AP_x(i) 0], [params.AP_y(i) 0], [0 150], 'Color', [0 0 1 0.3]);
    end
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    title('Single-UAV System'); view(30, 30); grid on;
    
    subplot(2,2,2);
    scatter3(params.AP_x, params.AP_y, zeros(params.N,1), 80, 'b', 'filled');
    hold on;
    % Dynamic UAV positions based on num_uavs
    colors = ['r', 'g', 'm', 'c', 'y', 'k'];
    uav_colors = colors(1:params.num_uavs);
    for uav = 1:params.num_uavs
        angle = 2*pi*uav/params.num_uavs;
        x = 80*cos(angle); y = 80*sin(angle);
        scatter3(x, y, 150, 80, uav_colors(uav), 'd', 'filled', 'DisplayName', sprintf('UAV %d', uav));
    end
    scatter3(params.BS_pos(1), params.BS_pos(2), 0, 120, 'k', 's', 'filled', 'DisplayName', 'BS');
    % Draw lines from APs to their assigned UAV with different colors
    for i = 1:params.N
        [~, idx] = min(arrayfun(@(x) sqrt((params.AP_x(i)-80*cos(2*pi*x/params.num_uavs))^2 + (params.AP_y(i)-80*sin(2*pi*x/params.num_uavs))^2), 1:params.num_uavs));
        target = [80*cos(2*pi*idx/params.num_uavs), 80*sin(2*pi*idx/params.num_uavs), 150];
        line([params.AP_x(i) target(1)], [params.AP_y(i) target(2)], [0 target(3)], 'Color', uav_colors(idx), 'LineWidth', 2);
    end
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    title(sprintf('Multi-UAV System (%d UAVs) - Colored lines show AP assignment', params.num_uavs)); view(30, 30); grid on;
    legend('Location', 'best');
    
    subplot(2,2,3);
    n = 1:4; T = zeros(4,1);
    for i = n
        if i == 1, [T(i), ~] = compute_single(params, 150, P);
        else, uav_p = zeros(i,3); for j=1:i, uav_p(j,:)=[80*cos(2*pi*j/i),80*sin(2*pi*j/i),150]; end
            [T(i), ~] = compute_multi(params, uav_p, P); end
    end
    bar(n, T); xlabel('Number of UAVs'); ylabel('Throughput (Mbps)');
    title('Throughput vs UAV Count'); grid on;
    
    subplot(2,2,4);
    text(0.5, 0.9, 'RESULTS SUMMARY', 'FontSize', 14, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
    text(0.5, 0.7, sprintf('Single-UAV: %.4f Mbps', T_single), 'FontSize', 12);
    text(0.5, 0.5, sprintf('Multi-UAV: %.4f Mbps', T_multi), 'FontSize', 12);
    text(0.5, 0.3, sprintf('Improvement: +%.2f%%', (T_multi/T_single-1)*100), 'FontSize', 12, 'Color', 'b');
    axis off;
end

function plot_vs_uavs(params)
    fprintf('\n--- Throughput vs Number of UAVs ---\n');
    
    n_range = 1:4;
    T_vals = zeros(size(n_range));
    P = ones(params.N, 1) * (params.Pmax / params.N);
    
    for n = n_range
        if n == 1
            [T_vals(n), ~] = compute_single(params, 150, P);
        else
            uav_pos = zeros(n, 3);
            for i = 1:n
                angle = 2*pi*i/n;
                uav_pos(i,:) = [80*cos(angle), 80*sin(angle), 150];
            end
            [T_vals(n), ~] = compute_multi(params, uav_pos, P);
        end
    end
    
    figure('Position', [100, 100, 700, 500]);
    bar(n_range, T_vals, 'FaceColor', [0.2 0.6 0.8]);
    hold on;
    plot(n_range, T_vals, 'r-', 'MarkerSize', 10, 'Marker', 'o');
    xlabel('Number of UAVs'); ylabel('Throughput (Mbps)');
    title('Throughput vs Number of UAVs');
    grid on;
    for i = 1:length(T_vals), text(i, T_vals(i)+0.1, sprintf('%.3f', T_vals(i)), 'HorizontalAlignment', 'center'); end
end

function visualize_3D(params)
    fprintf('\n--- 3D System Visualization ---\n');
    
    figure('Position', [100, 100, 800, 600]);
    
    % Show different configurations
    subplot(2,2,1);
    scatter3(params.AP_x, params.AP_y, zeros(params.N,1), 60, 'b', 'filled');
    hold on;
    scatter3(0, 0, 150, 80, 'r', 'p', 'filled');
    scatter3(params.BS_pos(1), params.BS_pos(2), 0, 100, 'k', 's', 'filled');
    title('Single UAV'); view(45, 25); grid on;
    
    subplot(2,2,2);
    scatter3(params.AP_x, params.AP_y, zeros(params.N,1), 60, 'b', 'filled');
    hold on;
    scatter3(-50, -70, 120, 60, 'r', 'd', 'filled');
    scatter3(50, 70, 120, 60, 'g', 'd', 'filled');
    scatter3(params.BS_pos(1), params.BS_pos(2), 0, 100, 'k', 's', 'filled');
    title('2 UAVs'); view(45, 25); grid on;
    
    subplot(2,2,3);
    scatter3(params.AP_x, params.AP_y, zeros(params.N,1), 60, 'b', 'filled');
    hold on;
    for i=1:3, angle=2*pi*i/3; scatter3(60*cos(angle),60*sin(angle),130,60,'r','d','filled'); end
    scatter3(params.BS_pos(1), params.BS_pos(2), 0, 100, 'k', 's', 'filled');
    title('3 UAVs'); view(45, 25); grid on;
    
    subplot(2,2,4);
    scatter3(params.AP_x, params.AP_y, zeros(params.N,1), 60, 'b', 'filled');
    hold on;
    for i=1:4, angle=2*pi*i/4; scatter3(60*cos(angle),60*sin(angle),130,60,'r','d','filled'); end
    scatter3(params.BS_pos(1), params.BS_pos(2), 0, 100, 'k', 's', 'filled');
    title('4 UAVs'); view(45, 25); grid on;
end

function interactive(params)
    fprintf('\n--- INTERACTIVE UAV POSITIONS ---\n');
    
    while true
        n = input('\nUAVs (1-4) [0 to exit]: ');
        if n == 0, break; end
        
        uav_pos = zeros(n, 3);
        for i = 1:n
            fprintf('UAV %d: X Y Z: ', i);
            uav_pos(i,:) = [input(''), input(''), input('')];
        end
        
        P = ones(params.N, 1) * (params.Pmax / params.N);
        
        if n == 1, [T, ~] = compute_single(params, uav_pos(1,3), P);
        else, [T, ~] = compute_multi(params, uav_pos, P); end
        
        fprintf('\n  Throughput: %.4f Mbps\n', T);
    end
end

function params = change_params(params)
    new_N = input('APs: '); if isempty(new_N), new_N = 6; end
    params.N = new_N;
    params.num_uavs = input('UAVs: '); if isempty(params.num_uavs), params.num_uavs = 2; end
    % Regenerate AP positions
    params.AP_x = rand(params.N, 1) * 1000 - 500;
    params.AP_y = rand(params.N, 1) * 200 - 100;
    fprintf('Updated! N=%d, UAVs=%d\n', params.N, params.num_uavs);
end

%% ========== ADDITIONAL FUNCTIONS ==========

function uav_pos = optimize_uav_positions(params)
    % Optimize UAV positions to cover all APs evenly
    % Use grid search to find better positions
    
    fprintf('  Optimizing UAV positions for better coverage...\n');
    
    best_T = 0;
    best_pos = zeros(params.num_uavs, 3);
    
    % Search different radius and positions
    for radius = [60, 80, 100, 120]
        for offset_x = [-50, 0, 50]
            for offset_y = [-50, 0, 50]
                uav_pos = zeros(params.num_uavs, 3);
                for i = 1:params.num_uavs
                    angle = 2*pi*i/params.num_uavs;
                    uav_pos(i,:) = [offset_x + radius*cos(angle), offset_y + radius*sin(angle), 150];
                end
                
                P = ones(params.N, 1) * (params.Pmax / params.N);
                [T, ~] = compute_multi(params, uav_pos, P);
                
                if T > best_T
                    best_T = T;
                    best_pos = uav_pos;
                end
            end
        end
    end
    
    uav_pos = best_pos;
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
        d_3d = sqrt((params.AP_x(i)-UAV_pos(1))^2 + (params.AP_y(i)-UAV_pos(2))^2 + UAV_pos(3)^2);
        g(i) = 1 / (4*pi*d_3d/params.lambda)^2;
    end
    g = sort(g, 'descend');
end

function g = compute_multi_gains(params, uav_pos)
    g = zeros(params.N, 1);
    for i = 1:params.N
        [~, idx] = min(arrayfun(@(x) sqrt((params.AP_x(i)-uav_pos(x,1))^2 + (params.AP_y(i)-uav_pos(x,2))^2), 1:size(uav_pos,1)));
        d_3d = sqrt((params.AP_x(i)-uav_pos(idx,1))^2 + (params.AP_y(i)-uav_pos(idx,2))^2 + uav_pos(idx,3)^2);
        g(i) = 1 / (4*pi*d_3d/params.lambda)^2;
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
    d_3d = sqrt((UAV_pos(1)-params.BS_pos(1))^2 + (UAV_pos(2)-params.BS_pos(2))^2 + UAV_pos(3)^2);
    g_ud = 1/(4*pi*d_3d/params.lambda)^2;
    r = 0.5*log2(1+max((params.Pu*g_ud)/(params.Bt*0.5*params.N0),0));
end

function r = compute_multi_backhaul(params, uav_pos)
    [~, idx] = min(arrayfun(@(x) sqrt((uav_pos(x,1)-params.BS_pos(1))^2+(uav_pos(x,2)-params.BS_pos(2))^2+uav_pos(x,3)^2), 1:size(uav_pos,1)));
    r = compute_backhaul(params, uav_pos(idx,:));
end

function hu = opt_altitude_single(params, P)
    best = params.h_min; bestT = 0;
    for h = params.h_min:20:params.h_max
        [T, ~] = compute_single(params, h, P);
        if T > bestT, bestT = T; best = h; end
    end
    hu = best;
end

function P_opt = opt_resources_single(params, hu, P_init)
    best_P = P_init; bestT = 0;
    for b = 0.1:0.1:0.9
        P = ones(params.N,1)*(params.Pmax/params.N);
        [T, dummy] = compute_single(params, hu, P);
        if T > bestT, bestT = T; best_P = P; end
    end
    P_opt = best_P;
end

function uav_pos = initialize_uav_positions(params)
    % Smart initialization based on AP distribution
    uav_pos = zeros(params.num_uavs, 3);
    
    if params.num_uavs == 1
        % Single UAV: place at center of AP distribution
        uav_pos(1,:) = [mean(params.AP_x), mean(params.AP_y), 150];
    else
        % Multi-UAV: Use K-means inspired approach
        % Divide APs into clusters and place UAV at each cluster center
        ap_per_uav = floor(params.N / params.num_uavs);
        
        % Sort APs by x position and distribute
        [~, idx] = sort(params.AP_x);
        
        for i = 1:params.num_uavs
            start_idx = (i-1) * ap_per_uav + 1;
            if i == params.num_uavs
                end_idx = params.N;  % Last UAV gets remaining APs
            else
                end_idx = i * ap_per_uav;
            end
            
            if start_idx <= end_idx
                cluster_x = params.AP_x(idx(start_idx:end_idx));
                cluster_y = params.AP_y(idx(start_idx:end_idx));
                uav_x = mean(cluster_x);
                uav_y = mean(cluster_y);
            else
                uav_x = 0; uav_y = 0;
            end
            
            % Add some altitude variation for better coverage
            alt = 100 + (i-1) * 30;
            uav_pos(i,:) = [uav_x, uav_y, alt];
        end
    end
    
    % If any UAV has no APs assigned (far from all APs), move it closer
    for i = 1:params.num_uavs
        min_dist = min(arrayfun(@(x) sqrt((uav_pos(i,1)-params.AP_x(x))^2 + (uav_pos(i,2)-params.AP_y(x))^2), 1:params.N));
        if min_dist > 150
            % Move closer to nearest AP
            [~, near_ap] = min(arrayfun(@(x) sqrt((params.AP_x(x)-uav_pos(i,1))^2 + (params.AP_y(x)-uav_pos(i,2))^2), 1:params.N));
            uav_pos(i,1) = params.AP_x(near_ap) + randn()*30;
            uav_pos(i,2) = params.AP_y(near_ap) + randn()*30;
        end
    end
end