%function plotResults(estPoses, gtPoses, metrics, titleStr)
%% PLOTRESULTS Affiche la trajectoire estimée vs vérité terrain (3D et plan X-Z)
%
%if nargin < 4
%    titleStr = 'Résultats Odométrie Visuelle';
%end
%
%estPos = squeeze(estPoses(1:3, 4, :))';
%gtPos  = squeeze(gtPoses(1:3, 4, :))';
%if size(estPos, 2) ~= 3, estPos = estPos'; end
%if size(gtPos, 2)  ~= 3, gtPos  = gtPos';  end
%
%figure('Name', titleStr, 'NumberTitle', 'off', 'Color', 'w');
%
%subplot(1, 2, 1);
%plot3(gtPos(:,1), gtPos(:,2), gtPos(:,3), 'g-', 'LineWidth', 2); hold on;
%plot3(estPos(:,1), estPos(:,2), estPos(:,3), 'r--', 'LineWidth', 1.5);
%plot3(gtPos(1,1), gtPos(1,2), gtPos(1,3), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
%grid on; axis equal;
%xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
%legend('Vérité terrain (GT)', 'Estimée (VO)', 'Départ', 'Location', 'best');
%title(sprintf('%s (3D)', titleStr), 'Interpreter', 'none');
%
%subplot(1, 2, 2);
%plot(gtPos(:,1), gtPos(:,3), 'g-', 'LineWidth', 2); hold on;
%plot(estPos(:,1), estPos(:,3), 'r--', 'LineWidth', 1.5);
%plot(gtPos(1,1), gtPos(1,3), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
%grid on; axis equal;
%xlabel('X (m)'); ylabel('Z (m)');
%legend('Vérité terrain (GT)', 'Estimée (VO)', 'Départ', 'Location', 'best');
%title(sprintf('ATE RMSE: %.3f m | Dérive: %.2f%%', metrics.ATE_RMSE, metrics.DriftPercent), ...
%      'Interpreter', 'none');
%
%drawnow;
%end

function plotResults(estPoses, gtPoses, metrics, titleStr)
% PLOTRESULTS Affiche la trajectoire estimée vs vérité terrain (3D et plan X-Z)

if nargin < 3
    metrics = [];
end
if nargin < 4 || isempty(titleStr)
    titleStr = 'Résultats Odométrie Visuelle';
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
legend('Vérité terrain (GT)', 'Estimée (VO)', 'Départ', 'Location', 'best');
title(sprintf('%s (3D)', titleStr), 'Interpreter', 'none');

subplot(1, 2, 2);
plot(gtPos(:,1), gtPos(:,3), 'g-', 'LineWidth', 2); hold on;
plot(estPos(:,1), estPos(:,3), 'r--', 'LineWidth', 1.5);
if all(isfinite(gtPos(1, [1 3])))
    plot(gtPos(1,1), gtPos(1,3), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
end
grid on; axis equal;
xlabel('X (m)'); ylabel('Z (m)');
legend('Vérité terrain (GT)', 'Estimée (VO)', 'Départ', 'Location', 'best');

if isstruct(metrics) && isfield(metrics, 'ATE_RMSE') && isfield(metrics, 'DriftPercent')
    subTitle = sprintf('ATE RMSE: %.3f m | Dérive: %.2f%%', metrics.ATE_RMSE, metrics.DriftPercent);
else
    subTitle = 'Projection plan X-Z';
end
title(subTitle, 'Interpreter', 'none');
drawnow;
end