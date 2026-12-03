function plotResults(estPoses, gtPoses, metrics, titleStr)
% PLOTRESULTS Affiche la trajectoire estimee vs verite terrain (3D et plan X-Z)

if nargin < 3
    metrics = [];
end
if nargin < 4 || isempty(titleStr)
    titleStr = 'Resultats Odometrie Visuelle';
end

N = size(estPoses, 3);
estPos = reshape(estPoses(1:3, 4, :), 3, N)';
gtPos  = reshape(gtPoses(1:3, 4, :), 3, N)';

figure('Name', titleStr, 'NumberTitle', 'off', 'Color', 'w');

subplot(1, 2, 1);
plot3(gtPos(:,1), gtPos(:,2), gtPos(:,3), 'g-', 'LineWidth', 2); hold on;
plot3(estPos(:,1), estPos(:,2), estPos(:,3), 'r--', 'LineWidth', 1.5);
if all(isfinite(gtPos(1, :)))
    plot3(gtPos(1,1), gtPos(1,2), gtPos(1,3), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
end
grid on; axis equal;
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
legend('Verite terrain (GT)', 'Estimee (VO)', 'Depart', 'Location', 'best');
title(sprintf('%s (3D)', titleStr), 'Interpreter', 'none');

subplot(1, 2, 2);
plot(gtPos(:,1), gtPos(:,3), 'g-', 'LineWidth', 2); hold on;
plot(estPos(:,1), estPos(:,3), 'r--', 'LineWidth', 1.5);
if all(isfinite(gtPos(1, [1 3])))
    plot(gtPos(1,1), gtPos(1,3), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
end
grid on; axis equal;
xlabel('X (m)'); ylabel('Z (m)');
legend('Verite terrain (GT)', 'Estimee (VO)', 'Depart', 'Location', 'best');

if isstruct(metrics) && isfield(metrics, 'ATE_RMSE') && isfield(metrics, 'DriftPercent')
    subTitle = sprintf('ATE RMSE: %.3f m | Derive: %.2f%%', metrics.ATE_RMSE, metrics.DriftPercent);
else
    subTitle = 'Projection plan X-Z';
end
title(subTitle, 'Interpreter', 'none');
drawnow;
end