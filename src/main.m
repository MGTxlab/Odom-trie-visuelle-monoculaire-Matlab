%% ============================================================
%  MAIN - Odometrie Visuelle Monoculaire (Sujet 23)
%  Compatible MATLAB R2018b
%  ============================================================
clear; close all; clc;
addpath(fullfile(pwd, 'src'));

%% ---------- Parametres a modifier ----------
datasetPath = fullfile(pwd, 'data');

sequences = { ...
    'rgbd_dataset_freiburg2_large_with_loop', ...
    'rgbd_dataset_freiburg2_large_no_loop', ...
    'rgbd_dataset_freiburg1_desk' ...
};

maxFrames     = 400;    % mets inf pour toute la sequence
doLoopClosure = true;   % true = active l'extension fermeture de boucle

opts.MaxFrames        = maxFrames;
opts.MinParallax      = 0.002;
opts.NumFeatures      = 1500;
opts.MinContrast      = 0.06;
opts.MatchRatio       = 0.85;
opts.MatchThreshold   = 25;
opts.MinMatches       = 12;
opts.RANSACConfidence = 99.5;

% Dossier de sortie dedie (n'ecrase pas le dossier existant 'result' a la racine)
outMetricsDir = fullfile(pwd, 'outputs', 'metrics');
if exist(outMetricsDir, 'dir') ~= 7
    mkdir(outMetricsDir);
end

rootResultDir = fullfile(pwd, 'result');
if exist(rootResultDir, 'dir') == 7
    fprintf('NB : Le dossier "%s" existe deja a la racine. Les nouveaux resultats sont enregistres dans %s.\n', ...
            rootResultDir, outMetricsDir);
end

%% ---------- Boucle sur les sequences ----------
for s = 1:numel(sequences)
    seqName = sequences{s};
    fprintf('\n============================================================\n');
    fprintf('Sequence [%d/%d] : %s\n', s, numel(sequences), seqName);
    fprintf('============================================================\n');

    seqFolder = fullfile(datasetPath, seqName);
    if exist(seqFolder, 'dir') ~= 7
        warning('Dossier introuvable pour la sequence "%s" (%s). Passage a la suivante.', seqName, seqFolder);
        continue;
    end

    %% ---- 1. Chargement ----
    [images, K, distCoeffs, gtPoses, ~] = loadDataset(datasetPath, seqName, maxFrames);

    %% ---- 2. Odometrie monoculaire ----
    opts.MaxFrames = maxFrames;
    [estPoses, inlierRatio, scales] = runMonoVO(images, K, distCoeffs, gtPoses, opts);

    %% ---- 3. Metriques + Affichage (sans boucle) ----
    metrics = computeMetrics(estPoses, gtPoses);
    plotResults(estPoses, gtPoses, metrics, sprintf('%s - Sans fermeture de boucle', seqName));

    %% ---- 4. Extension : Fermeture de boucle ----
    optPoses   = [];
    metricsOpt = [];
    infoLC     = struct('NumLoops', 0, 'LoopPairs', []);
    hasLoopSeq = isempty(strfind(lower(seqName), 'no_loop'));

    if doLoopClosure && hasLoopSeq
        [optPoses, infoLC] = run_loop_closure(estPoses);

        if isfield(infoLC, 'NumLoops') && infoLC.NumLoops > 0
            metricsOpt = computeMetrics(optPoses, gtPoses);
            plotResults(optPoses, gtPoses, metricsOpt, sprintf('%s - Avec fermeture de boucle', seqName));

            fprintf('\n----- Comparaison (%s) -----\n', seqName);
            fprintf('Derive sans boucle : %.2f %%\n', metrics.DriftPercent);
            fprintf('Derive avec boucle : %.2f %%\n', metricsOpt.DriftPercent);
            fprintf('Nombre de boucles  : %d\n', infoLC.NumLoops);
        else
            fprintf('Aucune boucle detectee sur "%s" (fermeture de boucle non appliquee).\n', seqName);
        end
    elseif doLoopClosure && ~hasLoopSeq
        fprintf('Sequence marquee "no_loop" (%s) : fermeture de boucle ignoree.\n', seqName);
    end

    %% ---- 5. Sauvegarde ----
    savePath = fullfile(outMetricsDir, [seqName '_results.mat']);
    save(savePath, ...
         'seqName', 'metrics', 'metricsOpt', 'estPoses', 'optPoses', ...
         'gtPoses', 'inlierRatio', 'scales', 'infoLC');

    fprintf('Resultats sauvegardes dans : %s\n', savePath);
end

fprintf('\nTermine. Tous les resultats sont dans %s\n', outMetricsDir);