
clc;
clear;
close all;

%% SVD-BASED ROBOT SENSOR/DATA COMPRESSION
% STAGE 5: SVD AND LOW-RANK RECONSTRUCTION

%% 1. LOAD ORIGINAL LIDAR DATASET

load('dataset/lidar_dataset.mat');

A = lidar_data;

[m,n] = size(A);

fprintf('\n====================================\n');
fprintf(' SVD DATA COMPRESSION ANALYSIS\n');
fprintf('====================================\n');

fprintf('Original matrix: %d x %d\n',m,n);

%% 2. PERFORM SINGULAR VALUE DECOMPOSITION

fprintf('\nPerforming Singular Value Decomposition...\n');

[U,S,V] = svd(A,'econ');

singular_values = diag(S);

fprintf('SVD decomposition completed.\n');

fprintf('Number of singular values: %d\n', ...
    length(singular_values));

%% 3. CALCULATE RETAINED ENERGY

total_energy = sum(singular_values.^2);

cumulative_energy = ...
    cumsum(singular_values.^2)/total_energy*100;

%% 4. SELECT RANKS FOR COMPARISON

ranks = [5 10 20 30 50 100];

number_of_ranks = length(ranks);

retained_energy = zeros(number_of_ranks,1);
reconstruction_error = zeros(number_of_ranks,1);
compression_ratio = zeros(number_of_ranks,1);

%% 5. RECONSTRUCT DATA USING DIFFERENT RANKS

reconstructed_data = cell(number_of_ranks,1);

for i = 1:number_of_ranks

    k = ranks(i);

    % Retain first k singular components

    Uk = U(:,1:k);
    Sk = S(1:k,1:k);
    Vk = V(:,1:k);

    % Low-rank reconstruction

    Ak = Uk*Sk*Vk';

    reconstructed_data{i} = Ak;

    % Retained energy

    retained_energy(i) = ...
        sum(singular_values(1:k).^2)/total_energy*100;

    % Reconstruction RMSE

    reconstruction_error(i) = ...
        sqrt(mean((A(:)-Ak(:)).^2));

    % Compression ratio
    % Original values / retained factor values

    original_storage = m*n;
    compressed_storage = k*(m+n+1);

    compression_ratio(i) = ...
        original_storage/compressed_storage;

end

%% 6. CREATE RESULTS TABLE

results_table = table( ...
    ranks', ...
    retained_energy, ...
    reconstruction_error, ...
    compression_ratio, ...
    'VariableNames', ...
    {'Rank','RetainedEnergy_Percent', ...
     'RMSE','CompressionRatio'});

fprintf('\nSVD COMPRESSION RESULTS\n');
disp(results_table);

%% 7. DISPLAY SINGULAR VALUES

figure('Name','Singular Values','Color','w');

semilogy(1:length(singular_values), ...
    singular_values,'b-o','LineWidth',1.3);

grid on;

xlabel('Component Number');
ylabel('Singular Value (log scale)');

title('Singular Value Distribution');

%% 8. DISPLAY CUMULATIVE ENERGY

figure('Name','Retained Energy','Color','w');

plot(1:length(cumulative_energy), ...
    cumulative_energy,'b','LineWidth',1.8);

grid on;
hold on;

yline(95,'r--','95% Energy');
yline(99,'g--','99% Energy');

xlabel('Number of Retained Components');
ylabel('Cumulative Energy (%)');

title('Cumulative Energy Retained by SVD');

ylim([0 101]);

hold off;

%% 9. COMPARE ORIGINAL AND RECONSTRUCTED MATRICES

selected_rank_index = 3;

selected_rank = ranks(selected_rank_index);

A_reconstructed = ...
    reconstructed_data{selected_rank_index};

figure('Name','Original vs Reconstructed','Color','w');

subplot(1,2,1);

imagesc(A);

colorbar;
xlabel('LiDAR Angle (degrees)');
ylabel('Scan Number');

title('Original Data Matrix');

subplot(1,2,2);

imagesc(A_reconstructed);

colorbar;
xlabel('LiDAR Angle (degrees)');
ylabel('Scan Number');

title(sprintf('Reconstructed Matrix (Rank %d)', ...
    selected_rank));

%% 10. DISPLAY RECONSTRUCTION ERROR

figure('Name','Reconstruction Error','Color','w');

plot(ranks,reconstruction_error, ...
    'r-o','LineWidth',1.8,'MarkerFaceColor','r');

grid on;

xlabel('Retained Rank (k)');
ylabel('RMSE (m)');

title('Effect of Retained Rank on Reconstruction Error');

%% 11. DISPLAY COMPRESSION RATIO

figure('Name','Compression Ratio','Color','w');

bar(ranks,compression_ratio);

grid on;

xlabel('Retained Rank (k)');
ylabel('Compression Ratio');

title('SVD Compression Ratio Comparison');

%% 12. DISPLAY FINAL SUMMARY

fprintf('\n====================================\n');
fprintf(' SVD ANALYSIS SUMMARY\n');
fprintf('====================================\n');

fprintf('Original matrix dimensions: %d x %d\n',m,n);

fprintf('Original matrix values: %d\n',m*n);

fprintf('Selected reconstruction rank: %d\n', ...
    selected_rank);

fprintf('Selected reconstruction RMSE: %.6f m\n', ...
    reconstruction_error(selected_rank_index));

fprintf('Selected retained energy: %.4f %%\n', ...
    retained_energy(selected_rank_index));

fprintf('Selected compression ratio: %.4f : 1\n', ...
    compression_ratio(selected_rank_index));

fprintf('====================================\n');

%% 13. SAVE RESULTS

if ~exist('results','dir')
    mkdir('results');
end

writetable(results_table,'results/svd_results.csv');

save('results/svd_analysis.mat', ...
    'U','S','V', ...
    'singular_values', ...
    'retained_energy', ...
    'reconstruction_error', ...
    'compression_ratio', ...
    'ranks', ...
    'results_table', ...
    'A_reconstructed');

fprintf('\nSVD analysis results saved successfully.\n');
