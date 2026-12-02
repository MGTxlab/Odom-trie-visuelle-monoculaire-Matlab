function [optPoses, infoLC] = run_loop_closure(estPoses)
% RUN_LOOP_CLOSURE Détection et correction de boucle filtrée (compatible R2018b)

N = size(estPoses, 3);
optPoses = estPoses;
infoLC = struct('NumLoops', 0, 'LoopPairs', []);

if N < 80
    return;
end

pos = squeeze(estPoses(1:3, 4, :))';
if size(pos, 2) ~= 3, pos = pos'; end

minGap     = 60;          % écart minimal en frames pour une vraie boucle
stepStride = 15;          % pas d'échantillonnage pour éviter les doublons voisins
distThresh = 0.12;        % distance spatiale max (m)
maxAngleDeg = 25;         % écart d'orientation max entre i et j (degrés)
cosThresh  = cosd(maxAngleDeg);

loopPairs = [];

for i = 1:stepStride:(N - minGap)
    Ri = estPoses(1:3, 1:3, i);
    fwdI = Ri(:, 3);
    fwdI = fwdI / max(norm(fwdI), eps);

    for j = (i + minGap):stepStride:N
        d = norm(pos(j, :) - pos(i, :));
        if d < distThresh
            Rj = estPoses(1:3, 1:3, j);
            fwdJ = Rj(:, 3);
            fwdJ = fwdJ / max(norm(fwdJ), eps);

            if dot(fwdI, fwdJ) >= cosThresh
                loopPairs = [loopPairs; i, j]; %#ok<AGROW>
            end
        end
    end
end

if isempty(loopPairs)
    return;
end

% Applique une correction douce uniquement sur la paire la plus éloignée temporellement
[~, bestIdx] = max(loopPairs(:, 2) - loopPairs(:, 1));
idxStart = loopPairs(bestIdx, 1);
idxEnd   = loopPairs(bestIdx, 2);

errVec = pos(idxEnd, :) - pos(idxStart, :);
span = idxEnd - idxStart;

for k = (idxStart + 1):idxEnd
    alpha = (k - idxStart) / span;
    optPoses(1:3, 4, k) = optPoses(1:3, 4, k) - (alpha * errVec)';
end

infoLC.NumLoops = size(loopPairs, 1);
infoLC.LoopPairs = loopPairs;
end