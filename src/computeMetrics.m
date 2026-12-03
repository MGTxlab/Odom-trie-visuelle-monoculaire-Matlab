function metrics = computeMetrics(estPoses, gtPoses)
% COMPUTEMETRICS Calcule ATE RMSE, RPE RMSE, erreur finale, distance et derive (%)

N = size(estPoses, 3);
if N == 0 || size(gtPoses, 3) ~= N
    error('computeMetrics:InvalidDimensions', ...
          'estPoses et gtPoses doivent etre des tableaux 4x4xN non vides de meme taille.');
end

estPos = reshape(estPoses(1:3, 4, :), 3, N)';
gtPos  = reshape(gtPoses(1:3, 4, :), 3, N)';

[R_align, t_align] = rigidAlign3D(estPos, gtPos);
estAligned = (R_align * estPos')' + t_align';

posErr   = sqrt(sum((estAligned - gtPos).^2, 2));
validErr = isfinite(posErr);
if any(validErr)
    ateRMSE  = sqrt(mean(posErr(validErr).^2));
    finalErr = posErr(find(validErr, 1, 'last'));
else
    ateRMSE  = NaN;
    finalErr = NaN;
end

if N > 1
    stepDist  = sqrt(sum(diff(gtPos, 1, 1).^2, 2));
    totalDist = sum(stepDist(isfinite(stepDist)));

    rpeVec   = sqrt(sum((diff(estAligned, 1, 1) - diff(gtPos, 1, 1)).^2, 2));
    validRpe = isfinite(rpeVec);
    if any(validRpe)
        rpeRMSE = sqrt(mean(rpeVec(validRpe).^2));
    else
        rpeRMSE = NaN;
    end
else
    totalDist = 0;
    rpeRMSE   = 0;
end

if isfinite(finalErr) && totalDist > 1e-6
    driftPercent = 100 * (finalErr / totalDist);
else
    driftPercent = 0;
end

metrics = struct( ...
    'ATE_RMSE', ateRMSE, ...
    'RPE_RMSE', rpeRMSE, ...
    'FinalError', finalErr, ...
    'TotalDist', totalDist, ...
    'DriftPercent', driftPercent ...
);

fprintf('\n========== METRIQUES ==========\n');
fprintf('ATE RMSE       : %.4f m\n', metrics.ATE_RMSE);
fprintf('RPE RMSE       : %.4f m\n', metrics.RPE_RMSE);
fprintf('Erreur finale  : %.4f m\n', metrics.FinalError);
fprintf('Distance totale: %.2f m\n', metrics.TotalDist);
fprintf('Derive         : %.2f %%\n', metrics.DriftPercent);
fprintf('================================\n');
end

function [R, t] = rigidAlign3D(A, B)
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
H = (A - muA)' * (B - muB);
[U, ~, V] = svd(H);
S = eye(3);
if det(V * U') < 0
    S(3, 3) = -1;
end
R = V * S * U';
t = muB' - R * muA';
end