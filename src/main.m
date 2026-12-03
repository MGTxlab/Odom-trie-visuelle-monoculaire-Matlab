%% ============================================================
%  MAIN - Odometrie Visuelle Monoculaire (Sujet 23)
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
    'rgbd_dataset_freiburg1_desk' ...
};

maxFrames     = 400;    % inf pour toute la sequence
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
    fprintf('Sequence [%d/%d] : %s\n', s, numel(sequences), seqName);
    fprintf('============================================================\n');

    if exist(seqFolder, 'dir') ~= 7
        warning('Dossier introuvable : %s. Passage a la suivante.', seqFolder);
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
            fprintf('Aucune boucle detectee sur "%s".\n', seqName);
        end
    elseif doLoopClosure && ~hasLoopSeq
        fprintf('Sequence marquee "no_loop" (%s) : fermeture de boucle ignoree.\n', seqName);
    end

    savePath = fullfile(outMetricsDir, [seqName '_results.mat']);
    save(savePath, 'seqName', 'metrics', 'metricsOpt', 'estPoses', 'optPoses', ...
         'gtPoses', 'inlierRatio', 'scales', 'infoLC');
    fprintf('Resultats sauvegardes dans : %s\n', savePath);
end