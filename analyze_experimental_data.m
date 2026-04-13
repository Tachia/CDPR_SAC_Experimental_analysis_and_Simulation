% analyze_experimental_data.m
% Loads cleaned experimental circular trajectory data, computes tracking error,
% and generates figures for the paper (saves high-res PNG and PDF).
% Author: Joseph Tachia
% Date: 2025

clear; clc; close all;

%% Load data
data = readtable('complete_experimental_data.csv');
time = data.time_s;
x_exp = data.x_m;
y_exp = data.y_m;
z_exp = data.z_m;

%% Load commanded circular trajectory (30 waypoints from paper)
cmd = load('ee_circular_trajectory.txt'); % columns: x, y, z
% Interpolate commanded path to match experimental timestamps
t_cmd = linspace(0, time(end), size(cmd,1))';
x_cmd = interp1(t_cmd, cmd(:,1), time, 'spline');
y_cmd = interp1(t_cmd, cmd(:,2), time, 'spline');
z_cmd = interp1(t_cmd, cmd(:,3), time, 'spline');

%% Compute tracking error
pos_error = sqrt((x_exp - x_cmd).^2 + (y_exp - y_cmd).^2 + (z_exp - z_cmd).^2);
rmse = sqrt(mean(pos_error.^2));
max_err = max(pos_error);
fprintf('Experimental RMSE: %.2f mm\n', rmse*1000);
fprintf('Max error: %.2f mm\n', max_err*1000);

%% Ensure output folder exists
outdir = 'experimental_figures';
if ~exist(outdir,'dir'), mkdir(outdir); end

%% Utility: save figure high-res (PNG and PDF)
function save_figure_highres(h, filepath_base)
    % Tries exportgraphics first (R2020a+), otherwise uses print.
    try
        exportgraphics(h, [filepath_base, '.png'], 'Resolution', 300);
        exportgraphics(h, [filepath_base, '.pdf'], 'ContentType', 'vector');
    catch
        % fallback
        print(h, [filepath_base, '.png'], '-dpng', '-r300');
        print(h, [filepath_base, '.pdf'], '-dpdf');
    end
end

%% Figure 5: Tracking error over time (matches paper)
h1 = figure('Name','Fig5_TrackingError','Visible','off');
plot(time, pos_error*1000, 'b-', 'LineWidth', 1.5);
xlabel('Time (s)');
ylabel('Position error (mm)');
title('End-effector spatial error over time');
grid on;
save_figure_highres(h1, fullfile(outdir,'fig5_tracking_error'));
close(h1);

%% Supplementary Figure S1: 3D trajectory
h2 = figure('Name','FigS1_3DTrajectory','Visible','off');
plot3(x_cmd, y_cmd, z_cmd, 'k--', 'LineWidth', 1.5); hold on;
plot3(x_exp, y_exp, z_exp, 'b-', 'LineWidth', 1);
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
legend('Commanded', 'Experimental','Location','best');
title('3D trajectory comparison');
grid on; axis equal;
view(45,30);
save_figure_highres(h2, fullfile(outdir,'figS1_3D_trajectory'));
close(h2);

%% Supplementary Figure S2: Error histogram
h3 = figure('Name','FigS2_ErrorHistogram','Visible','off');
histogram(pos_error*1000, 20, 'FaceColor', [0.2 0.6 0.8]);
xlabel('Position error (mm)');
ylabel('Frequency');
title('Distribution of tracking errors');
grid on;
save_figure_highres(h3, fullfile(outdir,'figS2_error_histogram'));
close(h3);

%% Supplementary Figure S3: Position vs time
h4 = figure('Name','FigS3_PositionTime','Visible','off','Units','pixels','Position',[100 100 800 900]);
subplot(3,1,1);
plot(time, x_exp, 'b-', time, x_cmd, 'r--','LineWidth',1);
ylabel('X (m)'); legend('Exp','Cmd'); grid on;
subplot(3,1,2);
plot(time, y_exp, 'b-', time, y_cmd, 'r--','LineWidth',1);
ylabel('Y (m)'); legend('Exp','Cmd'); grid on;
subplot(3,1,3);
plot(time, z_exp, 'b-', time, z_cmd, 'r--','LineWidth',1);
ylabel('Z (m)'); xlabel('Time (s)'); legend('Exp','Cmd'); grid on;
save_figure_highres(h4, fullfile(outdir,'figS3_position_time'));
close(h4);

disp('Experimental analysis complete. High-resolution figures saved in experimental_figures/');