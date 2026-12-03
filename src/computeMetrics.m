function metrics = computeMetrics(estPoses, gtPoses)
% COMPUTEMETRICS Calcule ATE RMSE, RPE RMSE, erreur finale, distance et derive (%)
% Evite les NaN en filtrant les valeurs non finies.

N = size(estPoses, 3);
estPos = squeeze(estPoses(1:3, 4, :))'; % [N x 3]
gtPos  = squeeze(gtPoses(1:3, 4, :))';  % [N x 3]

if size(estPos, 2) ~= 3, estPos = estPos'; end
if size(gtPos, 2)  ~= 3, gtPos  = gtPos';  end

% Alignement rigide (sans mise a l'echelle) sur positions
[R_align, t_align] = rigidAlign3D(estPos, gtPos);
estAligned = (R_align * estPos')' + t_align';

% ATE (Absolute Trajectory Error)
posErr = sqrt(sum((estAligned - gtPos).^2, 2));
validErr = isfinite(posErr);
if any(validErr)
    ateRMSE = sqrt(mean(posErr(validErr).^2));
    finalErr = posErr(find(validErr, 1, 'last'));
else
    ateRMSE = 0;
    finalErr = 0;
end

% Distance totale parcourue (GT)
if N > 1
    stepDist = sqrt(sum(diff(gtPos, 1, 1).^2, 2));
    totalDist = sum(stepDist(isfinite(stepDist)));
else
    totalDist = 0;
end

% RPE (Relative Pose Error sur pas de 1 frame)
if N > 1
    dtEst = diff(estPos, 1, 1);
    dtGt  = diff(gtPos, 1, 1);
    rpeVec = sqrt(sum((dtEst - dtGt).^2, 2));
    validRpe = isfinite(rpeVec);
    if any(validRpe)
        rpeRMSE = sqrt(mean(rpeVec(validRpe).^2));
    else
        rpeRMSE = 0;
    end
else
    rpeRMSE = 0;
end

if totalDist > 1e-6
    driftPercent = 100 * (finalErr / totalDist);
else
    driftPercent = 0;
end

metrics = struct();
metrics.ATE_RMSE     = ateRMSE;
metrics.RPE_RMSE     = rpeRMSE;
metrics.FinalError   = finalErr;
metrics.TotalDist    = totalDist;
metrics.DriftPercent = driftPercent;

fprintf('\n========== METRIQUES ==========\n');
fprintf('ATE RMSE       : %.4f m\n', metrics.ATE_RMSE);
fprintf('RPE RMSE       : %.4f m\n', metrics.RPE_RMSE);
fprintf('Erreur finale  : %.4f m\n', metrics.FinalError);
fprintf('Distance totale: %.2f m\n', metrics.TotalDist);
fprintf('Derive         : %.2f %%\n', metrics.DriftPercent);
fprintf('================================\n');
end

function [R, t] = rigidAlign3D(A, B)
% Aligne les points A [N x 3] vers B [N x 3] au sens des moindres carres
valid = all(isfinite(A), 2) & all(isfinite(B), 2);
A = A(valid, :);
B = B(valid, :);

if size(A, 1) < 3
    R = eye(3);
    t = [0; 0; 0];
    return;
end

muA = mean(A, 1);
muB = mean(B, 1);
Ac = A - muA;
Bc = B - muB;

H = Ac' * Bc;
[U, ~, V] = svd(H);
R = V * U';
if det(R) < 0
    V(:, 3) = -V(:, 3);
    R = V * U';
end
t = muB' - R * muA';
end