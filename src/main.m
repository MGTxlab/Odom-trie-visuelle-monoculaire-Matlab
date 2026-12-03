%%% ============================================================
%%  MAIN - Odométrie Visuelle Monoculaire (Sujet 23)
%%  Compatible MATLAB R2018b
%%  ============================================================
%clear; close all; clc;
%addpath(fullfile(pwd, 'src'));
%
%%% ---------- Paramètres à modifier ----------
%datasetPath = fullfile(pwd, 'data');
%
%sequences = { ...
%    'rgbd_dataset_freiburg2_large_with_loop', ...
%    'rgbd_dataset_freiburg2_large_no_loop', ...
%    'rgbd_dataset_freiburg1_desk' ...
%};
%
%maxFrames     = 400;    % mets inf pour toute la séquence
%doLoopClosure = true;   % true = active l'extension fermeture de boucle
%
%opts.MaxFrames        = maxFrames;
%opts.MinParallax      = 0.002;
%opts.NumFeatures      = 1500;
%opts.MinContrast      = 0.06;
%opts.MatchRatio       = 0.85;
%opts.MatchThreshold   = 25;
%opts.MinMatches       = 12;
%opts.RANSACConfidence = 99.5;
%
%% Dossier de sortie dédié (n'écrase pas le dossier existant 'result' à la racine)
%outMetricsDir = fullfile(pwd, 'outputs', 'metrics');
%if exist(outMetricsDir, 'dir') ~= 7
%    mkdir(outMetricsDir);
%end
%
%rootResultDir = fullfile(pwd, 'result');
%if exist(rootResultDir, 'dir') == 7
%    fprintf('NB : Le dossier "%s" existe déjà à la racine. Les nouveaux résultats sont enregistrés dans %s.\n', ...
%            rootResultDir, outMetricsDir);
%end
%
%%% ---------- Boucle sur les séquences ----------
%for s = 1:numel(sequences)
%    seqName = sequences{s};
%    fprintf('\n============================================================\n');
%    fprintf('Séquence [%d/%d] : %s\n', s, numel(sequences), seqName);
%    fprintf('============================================================\n');
%
%    seqFolder = fullfile(datasetPath, seqName);
%    if exist(seqFolder, 'dir') ~= 7
%        warning('Dossier introuvable pour la séquence "%s" (%s). Passage à la suivante.', seqName, seqFolder);
%        continue;
%    end
%
%    %% ---- 1. Chargement ----
%    [images, K, distCoeffs, gtPoses, ~] = loadDataset(datasetPath, seqName, maxFrames);
%
%    %% ---- 2. Odométrie monoculaire ----
%    opts.MaxFrames = maxFrames;
%    [estPoses, inlierRatio, scales] = runMonoVO(images, K, distCoeffs, gtPoses, opts);
%
%    %% ---- 3. Métriques + Affichage (sans boucle) ----
%    metrics = computeMetrics(estPoses, gtPoses);
%    plotResults(estPoses, gtPoses, metrics, sprintf('%s - Sans fermeture de boucle', seqName));
%
%    %% ---- 4. Extension : Fermeture de boucle ----
%    optPoses   = [];
%    metricsOpt = [];
%    infoLC     = struct('NumLoops', 0, 'LoopPairs', []);
%    hasLoopSeq = isempty(strfind(lower(seqName), 'no_loop'));
%
%    if doLoopClosure && hasLoopSeq
%        [optPoses, infoLC] = run_loop_closure(estPoses);
%
%        if isfield(infoLC, 'NumLoops') && infoLC.NumLoops > 0
%            metricsOpt = computeMetrics(optPoses, gtPoses);
%            plotResults(optPoses, gtPoses, metricsOpt, sprintf('%s - Avec fermeture de boucle', seqName));
%
%            fprintf('\n----- Comparaison (%s) -----\n', seqName);
%            fprintf('Dérive sans boucle : %.2f %%\n', metrics.DriftPercent);
%            fprintf('Dérive avec boucle : %.2f %%\n', metricsOpt.DriftPercent);
%            fprintf('Nombre de boucles  : %d\n', infoLC.NumLoops);
%        else
%            fprintf('Aucune boucle détectée sur "%s" (fermeture de boucle non appliquée).\n', seqName);
%        end
%    elseif doLoopClosure && ~hasLoopSeq
%        fprintf('Séquence marquée "no_loop" (%s) : fermeture de boucle ignorée.\n', seqName);
%    end
%
%    %% ---- 5. Sauvegarde ----
%    savePath = fullfile(outMetricsDir, [seqName '_results.mat']);
%    save(savePath, ...
%         'seqName', 'metrics', 'metricsOpt', 'estPoses', 'optPoses', ...
%         'gtPoses', 'inlierRatio', 'scales', 'infoLC');
%
%    fprintf('Résultats sauvegardés dans : %s\n', savePath);
%end
%
%fprintf('\nTerminé. Tous les résultats sont dans %s\n', outMetricsDir);


%% ============================================================
%  MAIN - Odométrie Visuelle Monoculaire (Sujet 23)
%  Compatible MATLAB R2018b
%  ============================================================
clear; close all; clc;
addpath(fullfile(pwd, 'src'));
addpath(fullfile(pwd, 'config'));

datasetPath = fullfile(pwd, 'data');
configDir   = fullfile(pwd, 'config');

sequences = { ...
    'rgbd_dataset_freiburg2_large_with_loop', ...
    'rgbd_dataset_freiburg2_large_no_loop', ...
    'rgbd_dataset_freiburg2_desk' ...
};

maxFrames     = 400;    % inf pour toute la séquence
doLoopClosure = true;

opts = struct( ...
    'MaxFrames',        maxFrames, ...
    'MinParallax',      0.002, ...
    'NumFeatures',      1500, ...
    'MinContrast',      0.06, ...
    'MatchRatio',       0.85, ...
    'MatchThreshold',   25, ...
    'MinMatches',       12, ...
    'RANSACConfidence', 99.5 ...
);

outMetricsDir = fullfile(pwd, 'outputs', 'metrics');
if exist(outMetricsDir, 'dir') ~= 7
    mkdir(outMetricsDir);
end

for s = 1:numel(sequences)
    seqName   = sequences{s};
    seqFolder = fullfile(datasetPath, seqName);
    fprintf('\n============================================================\n');
    fprintf('Séquence [%d/%d] : %s\n', s, numel(sequences), seqName);
    fprintf('============================================================\n');

    if exist(seqFolder, 'dir') ~= 7
        warning('Dossier introuvable : %s. Passage à la suivante.', seqFolder);
        continue;
    end

    [images, K, distCoeffs, gtPoses, ~] = loadDataset(datasetPath, seqName, maxFrames, configDir);
    [estPoses, inlierRatio, scales] = runMonoVO(images, K, distCoeffs, gtPoses, opts);

    metrics = computeMetrics(estPoses, gtPoses);
    plotResults(estPoses, gtPoses, metrics, sprintf('%s - Sans fermeture de boucle', seqName));

    optPoses   = [];
    metricsOpt = [];
    infoLC     = struct('NumLoops', 0, 'LoopPairs', []);
    hasLoopSeq = ~contains(lower(seqName), 'no_loop');

    if doLoopClosure && hasLoopSeq
        [optPosesCand, infoLC] = run_loop_closure(estPoses);
        if isstruct(infoLC) && isfield(infoLC, 'NumLoops') && infoLC.NumLoops > 0
            optPoses   = optPosesCand;
            metricsOpt = computeMetrics(optPoses, gtPoses);
            plotResults(optPoses, gtPoses, metricsOpt, sprintf('%s - Avec fermeture de boucle', seqName));
        else
            fprintf('Aucune boucle détectée sur "%s".\n', seqName);
        end
    elseif doLoopClosure && ~hasLoopSeq
        fprintf('Séquence marquée "no_loop" (%s) : fermeture de boucle ignorée.\n', seqName);
    end

    savePath = fullfile(outMetricsDir, [seqName '_results.mat']);
    save(savePath, 'seqName', 'metrics', 'metricsOpt', 'estPoses', 'optPoses', ...
         'gtPoses', 'inlierRatio', 'scales', 'infoLC');
    fprintf('Résultats sauvegardés dans : %s\n', savePath);
end