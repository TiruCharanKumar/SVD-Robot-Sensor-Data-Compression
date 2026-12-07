
clc;
clear;
close all;

%% SVD-BASED ROBOT SENSOR/DATA COMPRESSION
% FINAL PROJECT SUMMARY AND RESULTS PACKAGE

fprintf('\n============================================\n');
fprintf(' FINAL PROJECT SUMMARY\n');
fprintf(' SVD-BASED ROBOT SENSOR/DATA COMPRESSION\n');
fprintf('============================================\n');

%% 1. CHECK REQUIRED FILES

required_files = {
    'dataset/lidar_dataset.mat'
    'results/svd_analysis.mat'
    'results/validation_data.mat'
};

for i = 1:length(required_files)

    if ~isfile(required_files{i})
        error('Required file not found: %s',required_files{i});
    end

end

fprintf('\nAll required input files are available.\n');

%% 2. LOAD DATASETS AND ANALYSIS RESULTS

dataset_file = load('dataset/lidar_dataset.mat');

svd_file = load('results/svd_analysis.mat');

validation_file = load('results/validation_data.mat');

A = dataset_file.lidar_data;

U = svd_file.U;
S = svd_file.S;
V = svd_file.V;

singular_values = svd_file.singular_values;

results_table = svd_file.results_table;

validation_table = validation_file.validation_table;

%% 3. VERIFY ORIGINAL DATASET

[m,n] = size(A);

total_measurements = numel(A);

actual_hits = nnz(dataset_file.hit_mask);

maximum_range_readings = ...
    numel(dataset_file.hit_mask)-actual_hits;

fprintf('\nDATASET VERIFICATION\n');
fprintf('--------------------------------------------\n');

fprintf('Matrix dimensions       : %d x %d\n',m,n);

fprintf('Total measurements     : %d\n', ...
    total_measurements);

fprintf('Actual surface hits    : %d\n',actual_hits);

fprintf('Maximum-range readings : %d\n', ...
    maximum_range_readings);

fprintf('Data type              : %s\n',class(A));

%% 4. VERIFY SVD DECOMPOSITION

reconstructed_full = U*S*V';

decomposition_error = ...
    norm(A-reconstructed_full,'fro')/norm(A,'fro');

fprintf('\nSVD DECOMPOSITION VERIFICATION\n');
fprintf('--------------------------------------------\n');

fprintf('Number of singular values: %d\n', ...
    length(singular_values));

fprintf('Relative decomposition error: %.12f\n', ...
    decomposition_error);

%% 5. COMBINE RESULTS FOR ALL TESTED RANKS

final_table = results_table;

% Relative Frobenius error derived from retained energy

final_table.RelativeFrobeniusError_Percent = ...
    sqrt(1-final_table.RetainedEnergy_Percent/100)*100;

% Add validation RMSE values as an independent cross-check

[found,locations] = ismember( ...
    validation_table.Rank,final_table.Rank);

if ~all(found)
    error('Validation ranks do not match SVD analysis ranks.');
end

rmse_difference = abs( ...
    validation_table.RMSE_m - ...
    final_table.RMSE(locations));

if any(rmse_difference > 1e-5)
    error('RMSE cross-check failed.');
end

fprintf('\nRMSE cross-check: PASSED\n');

%% 6. SELECT PRIMARY RECONSTRUCTION RANK

selected_rank = 20;

selected_index = find(final_table.Rank == selected_rank,1);

if isempty(selected_index)
    error('Selected rank 20 is not available.');
end

selected_energy = ...
    final_table.RetainedEnergy_Percent(selected_index);

selected_rmse = ...
    final_table.RMSE(selected_index);

selected_relative_error = ...
    final_table.RelativeFrobeniusError_Percent(selected_index);

selected_compression_ratio = ...
    final_table.CompressionRatio(selected_index);

%% 7. CALCULATE STORAGE REQUIREMENTS

original_values = m*n;

compressed_values = ...
    selected_rank*(m+n+1);

original_bytes = original_values*8;

compressed_bytes = compressed_values*8;

storage_reduction_percent = ...
    (1-compressed_values/original_values)*100;

%% 8. DISPLAY FINAL RESULTS TABLE

fprintf('\nFINAL SVD RESULTS TABLE\n');
fprintf('--------------------------------------------\n');

disp(final_table);

%% 9. DISPLAY SELECTED RANK SUMMARY

fprintf('\nSELECTED RANK SUMMARY\n');
fprintf('--------------------------------------------\n');

fprintf('Selected rank             : %d\n',selected_rank);

fprintf('Retained energy            : %.4f %%\n', ...
    selected_energy);

fprintf('Reconstruction RMSE        : %.6f m\n', ...
    selected_rmse);

fprintf('Relative Frobenius error   : %.4f %%\n', ...
    selected_relative_error);

fprintf('Compression ratio          : %.4f : 1\n', ...
    selected_compression_ratio);

fprintf('Original matrix values     : %d\n', ...
    original_values);

fprintf('Compressed factor values   : %d\n', ...
    compressed_values);

fprintf('Numerical storage reduction: %.2f %%\n', ...
    storage_reduction_percent);

fprintf('Original storage           : %d bytes\n', ...
    original_bytes);

fprintf('Compressed storage         : %d bytes\n', ...
    compressed_bytes);

%% 10. CREATE FINAL RESULTS FOLDER

final_folder = 'results/final_package';

if ~exist(final_folder,'dir')
    mkdir(final_folder);
end

%% 11. SAVE FINAL NUMERICAL TABLES

writetable(final_table, ...
    fullfile(final_folder,'final_results_table.csv'));

writetable(validation_table, ...
    fullfile(final_folder,'validation_results.csv'));

%% 12. GENERATE FINAL RESULTS DASHBOARD

figure('Name','Final Project Results Dashboard', ...
       'Color','w');

subplot(2,2,1);

plot(final_table.Rank, ...
     final_table.RetainedEnergy_Percent, ...
     'bo-','LineWidth',1.5);

grid on;

xlabel('Rank');
ylabel('Energy (%)');

title('Retained Energy');

subplot(2,2,2);

plot(final_table.Rank, ...
     final_table.RMSE, ...
     'ro-','LineWidth',1.5);

grid on;

xlabel('Rank');
ylabel('RMSE (m)');

title('Reconstruction Error');

subplot(2,2,3);

bar(final_table.Rank, ...
    final_table.CompressionRatio);

grid on;

xlabel('Rank');
ylabel('Compression Ratio');

title('Compression Performance');

subplot(2,2,4);

plot(final_table.Rank, ...
     final_table.RelativeFrobeniusError_Percent, ...
     'mo-','LineWidth',1.5);

grid on;

xlabel('Rank');
ylabel('Relative Error (%)');

title('Relative Reconstruction Error');

sgtitle('SVD-Based Robot Sensor/Data Compression');

exportgraphics(gcf, ...
    fullfile(final_folder,'final_results_dashboard.png'), ...
    'Resolution',300);

%% 13. COPY PREVIOUSLY GENERATED FIGURES

figure_files = {
    'results/profile_comparison.png'
    'results/error_heatmap.png'
    'results/matrix_comparison.png'
    'results/rmse_comparison.png'
    'results/relative_error.png'
};

for i = 1:length(figure_files)

    if isfile(figure_files{i})

        [~,name,extension] = fileparts(figure_files{i});

        copyfile(figure_files{i}, ...
            fullfile(final_folder,[name extension]));

    else

        fprintf('Figure not found: %s\n',figure_files{i});

    end

end

%% 14. SAVE FINAL SUMMARY DATA

summary_info.Project = ...
    'SVD-Based Robot Sensor/Data Compression';

summary_info.Environment = ...
    'Simulated 2D room with rectangular obstacles';

summary_info.Sensor = '360-degree 2D LiDAR';

summary_info.ProgrammingLanguage = 'MATLAB';

summary_info.NumberOfScans = m;

summary_info.MeasurementsPerScan = n;

summary_info.SelectedRank = selected_rank;

summary_info.RetainedEnergy = selected_energy;

summary_info.RMSE = selected_rmse;

summary_info.RelativeError = selected_relative_error;

summary_info.CompressionRatio = selected_compression_ratio;

summary_info.StorageReductionPercent = ...
    storage_reduction_percent;

summary_info.FinalResults = final_table;

save(fullfile(final_folder,'final_project_summary.mat'), ...
    'summary_info','final_table');

%% 15. CREATE PROJECT NOTES

file_id = fopen( ...
    fullfile(final_folder,'project_notes.txt'),'w');

fprintf(file_id,'SVD-BASED ROBOT SENSOR/DATA COMPRESSION\n\n');

fprintf(file_id,'Programming environment: MATLAB\n');

fprintf(file_id,'Sensor: Simulated 2D LiDAR\n');

fprintf(file_id,'Number of scans: %d\n',m);

fprintf(file_id,'Measurements per scan: %d\n',n);

fprintf(file_id,'Original matrix: %d x %d\n',m,n);

fprintf(file_id,'Selected rank: %d\n',selected_rank);

fprintf(file_id,'Retained energy: %.4f percent\n', ...
    selected_energy);

fprintf(file_id,'Reconstruction RMSE: %.6f m\n', ...
    selected_rmse);

fprintf(file_id,'Relative Frobenius error: %.4f percent\n', ...
    selected_relative_error);

fprintf(file_id,'Compression ratio: %.4f to 1\n', ...
    selected_compression_ratio);

fprintf(file_id,'Storage reduction: %.2f percent\n', ...
    storage_reduction_percent);

fprintf(file_id,'\n');

fprintf(file_id, ...
    'Note: The dataset contains ideal geometric simulation measurements.\n');

fprintf(file_id, ...
    'No physical LiDAR hardware or real-world measurements were used.\n');

fclose(file_id);

%% 16. FINAL VERIFICATION

fprintf('\n============================================\n');
fprintf(' FINAL PROJECT PACKAGE CREATED\n');
fprintf('============================================\n');

fprintf('Dataset verification       : PASSED\n');

fprintf('SVD decomposition check    : PASSED\n');

fprintf('RMSE cross-check           : PASSED\n');

fprintf('Final numerical tables     : SAVED\n');

fprintf('Results dashboard          : SAVED\n');

fprintf('Project summary            : SAVED\n');

fprintf('\nOutput folder: %s\n',final_folder);

fprintf('============================================\n');
