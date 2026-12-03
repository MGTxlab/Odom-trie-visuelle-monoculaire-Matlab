function [optPoses, infoLC] = run_loop_closure(estPoses, opts)
% RUN_LOOP_CLOSURE Détection et correction de boucle filtrée (compatible R2018b)
%
% Entrées :
%   estPoses : poses estimées (4 x 4 x N)
%   opts     : (optionnel) structure de paramètres (MinGap, StepStride,
%              DistThresh, MaxAngleDeg, ShiftTail)
%
% Sorties :
%   optPoses : poses optimisées (4 x 4 x N)
%   infoLC   : structure avec NumLoops, LoopPairs et SelectedPair

if nargin < 2 || isempty(opts)
    opts = struct();
end
if ~isfield(opts, 'MinGap'),      opts.MinGap = 60;      end
if ~isfield(opts, 'StepStride'),  opts.StepStride = 15;  end
if ~isfield(opts, 'DistThresh'),  opts.DistThresh = 0.25;  end
if ~isfield(opts, 'MaxAngleDeg'), opts.MaxAngleDeg = 30; end
if ~isfield(opts, 'ShiftTail'),   opts.ShiftTail = true;   end

N = size(estPoses, 3);
optPoses = estPoses;
infoLC = struct('NumLoops', 0, 'LoopPairs', [], 'SelectedPair', []);

if N < (opts.MinGap + 2)
    return;
end

pos = reshape(estPoses(1:3, 4, :), 3, N)'; % [N x 3]
cosThresh = cosd(opts.MaxAngleDeg);
loopPairs = [];

for i = 1:opts.StepStride:(N - opts.MinGap)
    if any(~isfinite(pos(i, :)))
        continue;
    end
    Ri = estPoses(1:3, 1:3, i);
    fwdI = Ri(:, 3);
    normI = norm(fwdI);
    if ~isfinite(normI) || normI < eps
        continue;
    end
    fwdI = fwdI / normI;

    for j = (i + opts.MinGap):opts.StepStride:N
        if any(~isfinite(pos(j, :)))
            continue;
        end
        d = norm(pos(j, :) - pos(i, :));
        if isfinite(d) && d < opts.DistThresh
            Rj = estPoses(1:3, 1:3, j);
            fwdJ = Rj(:, 3);
            normJ = norm(fwdJ);
            if ~isfinite(normJ) || normJ < eps
                continue;
            end
            fwdJ = fwdJ / normJ;

            if dot(fwdI, fwdJ) >= cosThresh
                loopPairs = [loopPairs; i, j]; %#ok<AGROW>
            end
        end
    end
end

if isempty(loopPairs)
    return;
end

% Sélectionne la paire la plus éloignée temporellement
[~, bestIdx] = max(loopPairs(:, 2) - loopPairs(:, 1));
idxStart = loopPairs(bestIdx, 1);
idxEnd   = loopPairs(bestIdx, 2);
span     = idxEnd - idxStart;

errVec = pos(idxEnd, :) - pos(idxStart, :);

% Répartition progressive de l'erreur sur [idxStart + 1 .. idxEnd]
for k = (idxStart + 1):idxEnd
    alpha = (k - idxStart) / span;
    optPoses(1:3, 4, k) = optPoses(1:3, 4, k) - (alpha * errVec)';
end

% Maintient la continuité de la trajectoire après idxEnd si demandé
if opts.ShiftTail && idxEnd < N
    for k = (idxEnd + 1):N
        optPoses(1:3, 4, k) = optPoses(1:3, 4, k) - errVec';
    end
end

infoLC.NumLoops     = size(loopPairs, 1);
infoLC.LoopPairs    = loopPairs;
infoLC.SelectedPair = [idxStart, idxEnd];
end