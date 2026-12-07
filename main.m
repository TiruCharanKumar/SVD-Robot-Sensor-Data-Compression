
clc;
clear;
close all;

%% SVD-BASED ROBOT SENSOR/DATA COMPRESSION
% STAGE 4: COMPLETE LIDAR DATASET GENERATION

%% 1. ENVIRONMENT PARAMETERS

room_length = 10;
room_width = 6;

% Obstacles: [x, y, width, height]

obstacles = [
    2.0, 2.0, 1.5, 1.0;
    5.0, 3.0, 1.5, 1.5;
    7.5, 1.0, 1.0, 2.0
];

%% 2. ROBOT PARAMETERS

number_of_scans = 200;
robot_radius = 0.15;

waypoints = [
    0.8, 0.8;
    0.8, 5.2;
    4.5, 5.2;
    4.5, 0.6;
    6.8, 0.6;
    9.0, 0.6;
    9.0, 4.5
];

segment_distance = sqrt(sum(diff(waypoints).^2, 2));
cumulative_distance = [0; cumsum(segment_distance)];

travel_distance = linspace(0, ...
    cumulative_distance(end), number_of_scans);

robot_x = interp1(cumulative_distance, ...
    waypoints(:,1), travel_distance);

robot_y = interp1(cumulative_distance, ...
    waypoints(:,2), travel_distance);

%% 3. VALIDATE ROBOT PATH

for i = 1:number_of_scans

    if robot_x(i) < robot_radius || ...
       robot_x(i) > room_length-robot_radius || ...
       robot_y(i) < robot_radius || ...
       robot_y(i) > room_width-robot_radius

        error('Robot crossed the room boundary.');
    end

    for j = 1:size(obstacles,1)

        obs = obstacles(j,:);

        nearest_x = max(obs(1), ...
            min(robot_x(i), obs(1)+obs(3)));

        nearest_y = max(obs(2), ...
            min(robot_y(i), obs(2)+obs(4)));

        distance = hypot(robot_x(i)-nearest_x, ...
                         robot_y(i)-nearest_y);

        if distance <= robot_radius
            error('Robot collision at scan %d.',i);
        end
    end
end

%% 4. LIDAR PARAMETERS

number_of_rays = 360;
maximum_range = 8;

angles_deg = 0:359;
angles_rad = deg2rad(angles_deg);

ray_dx = cos(angles_rad);
ray_dy = sin(angles_rad);

%% 5. GENERATE COMPLETE SENSOR DATASET

% Each row = one LiDAR scan
% Each column = one angular measurement

lidar_data = zeros(number_of_scans, number_of_rays);

% True indicates that the ray hit a wall or obstacle
% False indicates that it reached maximum sensor range

hit_mask = false(number_of_scans, number_of_rays);

fprintf('\nGenerating LiDAR dataset...\n');

for i = 1:number_of_scans

    sensor_x = robot_x(i);
    sensor_y = robot_y(i);

    for ray = 1:number_of_rays

        lidar_distances = maximum_range;

        intersection_distances = [];

        dx = ray_dx(ray);
        dy = ray_dy(ray);

        %% Room boundary intersections

        if dx > 0

            t = (room_length-sensor_x)/dx;
            y_hit = sensor_y+t*dy;

            if y_hit >= 0 && y_hit <= room_width
                intersection_distances(end+1) = t;
            end

        elseif dx < 0

            t = (0-sensor_x)/dx;
            y_hit = sensor_y+t*dy;

            if y_hit >= 0 && y_hit <= room_width
                intersection_distances(end+1) = t;
            end
        end

        if dy > 0

            t = (room_width-sensor_y)/dy;
            x_hit = sensor_x+t*dx;

            if x_hit >= 0 && x_hit <= room_length
                intersection_distances(end+1) = t;
            end

        elseif dy < 0

            t = (0-sensor_y)/dy;
            x_hit = sensor_x+t*dx;

            if x_hit >= 0 && x_hit <= room_length
                intersection_distances(end+1) = t;
            end
        end

        %% Obstacle intersections

        for j = 1:size(obstacles,1)

            obs = obstacles(j,:);

            x_min = obs(1);
            x_max = obs(1)+obs(3);

            y_min = obs(2);
            y_max = obs(2)+obs(4);

            % Vertical edges

            if abs(dx) > 1e-12

                t1 = (x_min-sensor_x)/dx;
                y1 = sensor_y+t1*dy;

                if t1 > 0 && ...
                   y1 >= y_min && y1 <= y_max

                    intersection_distances(end+1) = t1;
                end

                t2 = (x_max-sensor_x)/dx;
                y2 = sensor_y+t2*dy;

                if t2 > 0 && ...
                   y2 >= y_min && y2 <= y_max

                    intersection_distances(end+1) = t2;
                end
            end

            % Horizontal edges

            if abs(dy) > 1e-12

                t3 = (y_min-sensor_y)/dy;
                x3 = sensor_x+t3*dx;

                if t3 > 0 && ...
                   x3 >= x_min && x3 <= x_max

                    intersection_distances(end+1) = t3;
                end

                t4 = (y_max-sensor_y)/dy;
                x4 = sensor_x+t4*dx;

                if t4 > 0 && ...
                   x4 >= x_min && x4 <= x_max

                    intersection_distances(end+1) = t4;
                end
            end
        end

        %% Select nearest valid intersection

        valid_distances = intersection_distances( ...
            intersection_distances > 0 & ...
            intersection_distances <= maximum_range);

        if ~isempty(valid_distances)

            lidar_distances = min(valid_distances);
            hit_mask(i,ray) = true;

        end

        lidar_data(i,ray) = lidar_distances;

    end

    if mod(i,25) == 0
        fprintf('Generated %d of %d scans\n', ...
            i,number_of_scans);
    end
end

%% 6. SELECT ONE SCAN FOR VISUALISATION

scan_index = 100;

sensor_x = robot_x(scan_index);
sensor_y = robot_y(scan_index);

selected_scan = lidar_data(scan_index,:);

scan_x = sensor_x + selected_scan .* ray_dx;
scan_y = sensor_y + selected_scan .* ray_dy;

actual_hits = hit_mask(scan_index,:);

%% 7. DISPLAY ENVIRONMENT AND LIDAR DATA

figure('Name','Complete LiDAR Simulation','Color','w');

hold on;
axis equal;
grid on;
box on;

rectangle('Position',[0,0,room_length,room_width], ...
    'EdgeColor','k','LineWidth',2);

for j = 1:size(obstacles,1)

    rectangle('Position',obstacles(j,:), ...
        'FaceColor',[0.7 0.7 0.7], ...
        'EdgeColor','k','LineWidth',1.5);
end

plot(robot_x,robot_y,'b--','LineWidth',1.2);

% Actual wall and obstacle returns

plot(scan_x(actual_hits),scan_y(actual_hits), ...
    'r.','MarkerSize',7);

% Maximum-range endpoints

plot(scan_x(~actual_hits),scan_y(~actual_hits), ...
    'm.','MarkerSize',5);

plot(sensor_x,sensor_y,'bo', ...
    'MarkerFaceColor','y','MarkerSize',9);

xlabel('X Position (m)');
ylabel('Y Position (m)');

title('LiDAR Scan at Robot Position 100');

legend('Robot Path','Actual LiDAR Returns', ...
    'Maximum-Range Endpoints','Robot', ...
    'Location','best');

xlim([0 room_length]);
ylim([0 room_width]);

hold off;

%% 8. DISPLAY ORIGINAL DATA MATRIX

figure('Name','Original LiDAR Data Matrix','Color','w');

imagesc(angles_deg,1:number_of_scans,lidar_data);

set(gca,'YDir','normal');
colorbar;

xlabel('LiDAR Angle (degrees)');
ylabel('Scan Number');

title('Original LiDAR Sensor Data Matrix (200 x 360)');

%% 9. DISPLAY ONE SCAN

figure('Name','LiDAR Distance Measurements','Color','w');

plot(angles_deg,selected_scan,'b','LineWidth',1.2);

grid on;

xlabel('Angle (degrees)');
ylabel('Measured Distance (m)');

title('LiDAR Distance Measurements - Scan 100');

%% 10. SAVE DATASET

if ~exist('dataset','dir')
    mkdir('dataset');
end

save('dataset/lidar_dataset.mat', ...
    'lidar_data','hit_mask', ...
    'robot_x','robot_y', ...
    'angles_deg','maximum_range', ...
    'obstacles','room_length','room_width');

writematrix(lidar_data,'dataset/lidar_data.csv');

%% 11. DISPLAY DATASET INFORMATION

fprintf('\n====================================\n');
fprintf(' LIDAR DATASET GENERATION COMPLETE\n');
fprintf('====================================\n');

fprintf('Room dimensions       : %.1f x %.1f m\n', ...
    room_length,room_width);

fprintf('Robot positions       : %d\n', ...
    number_of_scans);

fprintf('Measurements per scan : %d\n', ...
    number_of_rays);

fprintf('Dataset dimensions    : %d x %d\n', ...
    size(lidar_data,1),size(lidar_data,2));

fprintf('Total measurements    : %d\n', ...
    numel(lidar_data));

fprintf('Actual hit readings   : %d\n', ...
    nnz(hit_mask));

fprintf('Maximum-range readings: %d\n', ...
    numel(hit_mask)-nnz(hit_mask));

fprintf('Minimum distance      : %.4f m\n', ...
    min(lidar_data(:)));

fprintf('Maximum distance      : %.4f m\n', ...
    max(lidar_data(:)));

fprintf('Dataset saved in dataset folder.\n');

fprintf('====================================\n');
