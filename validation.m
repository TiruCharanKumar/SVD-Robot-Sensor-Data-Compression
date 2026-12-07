
clc;
clear;
close all;

%% SVD-BASED ROBOT SENSOR/DATA COMPRESSION
% STAGE 6: RECONSTRUCTION VALIDATION AND ERROR ANALYSIS

%% 1. LOAD DATA

load('dataset/lidar_dataset.mat');

load('results/svd_analysis.mat');

A = lidar_data;

[m,n] = size(A);

fprintf('\n====================================\n');
fprintf(' RECONSTRUCTION VALIDATION\n');
fprintf('====================================\n');

fprintf('Original matrix dimensions: %d x %d\n',m,n);

%% 2. SELECT RECONSTRUCTION RANKS

validation_ranks = [5 10 20 50];

number_of_ranks = length(validation_ranks);

% Select one scan for profile comparison

scan_index = 100;

original_profile = A(scan_index,:);

% Store reconstructed matrices and error metrics

reconstructed_matrices = cell(number_of_ranks,1);

rmse_values = zeros(number_of_ranks,1);

relative_error_values = zeros(number_of_ranks,1);

%% 3. RECONSTRUCT MATRICES AT SELECTED RANKS

for i = 1:number_of_ranks

    k = validation_ranks(i);

    Uk = U(:,1:k);
    Sk = S(1:k,1:k);
    Vk = V(:,1:k);

    Ak = Uk*Sk*Vk';

    reconstructed_matrices{i} = Ak;

    % Calculate RMSE

    rmse_values(i) = sqrt(mean((A(:)-Ak(:)).^2));

    % Calculate relative Frobenius error

    relative_error_values(i) = ...
        norm(A-Ak,'fro')/norm(A,'fro')*100;

end

%% 4. ORIGINAL VS RECONSTRUCTED DISTANCE PROFILES

figure('Name','LiDAR Profile Comparison','Color','w');

hold on;

plot(angles_deg,original_profile, ...
    'k','LineWidth',1.8);

for i = 1:number_of_ranks

    plot(angles_deg,reconstructed_matrices{i}(scan_index,:), ...
        'LineWidth',1.1);

end

grid on;

xlabel('LiDAR Angle (degrees)');
ylabel('Distance (m)');

title('Original and Reconstructed LiDAR Scan - Scan 100');

legend('Original','Rank 5','Rank 10', ...
       'Rank 20','Rank 50','Location','best');

hold off;

%% 5. RECONSTRUCTION ERROR HEATMAP AT RANK 20

selected_index = 3;

selected_rank = validation_ranks(selected_index);

A20 = reconstructed_matrices{selected_index};

error_matrix = A-A20;

absolute_error = abs(error_matrix);

figure('Name','Reconstruction Error Heatmap','Color','w');

imagesc(absolute_error);

set(gca,'YDir','normal');

colorbar;

xlabel('LiDAR Angle (degrees)');
ylabel('Scan Number');

title(sprintf('Absolute Reconstruction Error - Rank %d', ...
    selected_rank));

%% 6. ORIGINAL AND RECONSTRUCTED MATRIX COMPARISON

figure('Name','Matrix Reconstruction Validation','Color','w');

subplot(1,2,1);

imagesc(A);

clim([0 8]);

colorbar;

xlabel('LiDAR Angle (degrees)');
ylabel('Scan Number');

title('Original LiDAR Matrix');

subplot(1,2,2);

imagesc(A20);

clim([0 8]);

colorbar;

xlabel('LiDAR Angle (degrees)');
ylabel('Scan Number');

title('Reconstructed Matrix - Rank 20');

%% 7. COMPARE RECONSTRUCTION ERRORS

figure('Name','RMSE Comparison','Color','w');

plot(validation_ranks,rmse_values, ...
    'ro-','LineWidth',1.8,'MarkerFaceColor','r');

grid on;

xlabel('Retained Rank (k)');
ylabel('RMSE (m)');

title('Reconstruction RMSE at Different Ranks');

%% 8. COMPARE RELATIVE FROBENIUS ERRORS

figure('Name','Relative Error Comparison','Color','w');

bar(validation_ranks,relative_error_values);

grid on;

xlabel('Retained Rank (k)');
ylabel('Relative Frobenius Error (%)');

title('Relative Reconstruction Error Comparison');

%% 9. DISPLAY RESULTS TABLE

validation_table = table( ...
    validation_ranks', ...
    rmse_values, ...
    relative_error_values, ...
    'VariableNames', ...
    {'Rank','RMSE_m','RelativeFrobeniusError_Percent'});

fprintf('\nRECONSTRUCTION VALIDATION RESULTS\n');

disp(validation_table);

%% 10. SAVE FIGURES AND RESULTS

if ~exist('results','dir')
    mkdir('results');
end

% Save high-resolution figures

exportgraphics(figure(1), ...
    'results/profile_comparison.png','Resolution',300);

exportgraphics(figure(2), ...
    'results/error_heatmap.png','Resolution',300);

exportgraphics(figure(3), ...
    'results/matrix_comparison.png','Resolution',300);

exportgraphics(figure(4), ...
    'results/rmse_comparison.png','Resolution',300);

exportgraphics(figure(5), ...
    'results/relative_error.png','Resolution',300);

% Save numerical results

writetable(validation_table, ...
    'results/validation_results.csv');

save('results/validation_data.mat', ...
    'reconstructed_matrices', ...
    'error_matrix', ...
    'absolute_error', ...
    'rmse_values', ...
    'relative_error_values', ...
    'validation_table', ...
    'validation_ranks');

%% 11. FINAL SUMMARY

fprintf('\n====================================\n');
fprintf(' VALIDATION COMPLETED\n');
fprintf('====================================\n');

for i = 1:number_of_ranks

    fprintf('Rank %d | RMSE: %.6f m | Relative Error: %.4f %%\n', ...
        validation_ranks(i), ...
        rmse_values(i), ...
        relative_error_values(i));

end

fprintf('\nAll validation figures saved successfully.\n');

fprintf('====================================\n');
