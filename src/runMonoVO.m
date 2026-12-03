function [estPoses, inlierRatio, scales] = runMonoVO(images, K, distCoeffs, gtPoses, opts)
% RUNMONOVO
% Odometrie visuelle monoculaire (FAST + FREAK + Essential/relativeCameraPose + echelle GT)
% Compatible MATLAB R2018b.

if nargin < 5 || isempty(opts)
    opts = struct();
end
if ~isfield(opts, 'MaxFrames'),        opts.MaxFrames = numel(images); end
if ~isfield(opts, 'MinParallax'),      opts.MinParallax = 0.002; end
if ~isfield(opts, 'NumFeatures'),      opts.NumFeatures = 1500; end
if ~isfield(opts, 'MinContrast'),      opts.MinContrast = 0.06; end
if ~isfield(opts, 'MatchRatio'),       opts.MatchRatio = 0.85; end
if ~isfield(opts, 'MatchThreshold'),   opts.MatchThreshold = 25; end
if ~isfield(opts, 'MinMatches'),       opts.MinMatches = 12; end
if ~isfield(opts, 'RANSACConfidence'), opts.RANSACConfidence = 99.0; end
if ~isfield(opts, 'MaxNumTrials'),     opts.MaxNumTrials = 5000; end
if ~isfield(opts, 'MaxDistance'),      opts.MaxDistance = 2.5; end

if isempty(images)
    error('runMonoVO:EmptyImages', 'La liste d''images est vide.');
end

if isinf(opts.MaxFrames)
    N = numel(images);
else
    N = min(numel(images), opts.MaxFrames);
end

estPoses    = repmat(eye(4), [1, 1, N]);
inlierRatio = zeros(max(N - 1, 0), 1);
scales      = zeros(max(N - 1, 0), 1);

% Aligne la pose initiale estimee sur la premiere pose ground truth
estPoses(:, :, 1) = gtPoses(:, :, 1);

% Determine la resolution reelle depuis la premiere image
firstImg = imread(images{1});
imageSize = [size(firstImg, 1), size(firstImg, 2)];

radialCoeffs = distCoeffs(1:2);
tangCoeffs   = distCoeffs(3:4);
intrinsics   = cameraIntrinsics([K(1,1), K(2,2)], [K(1,3), K(2,3)], imageSize, ...
    'RadialDistortion', radialCoeffs, ...
    'TangentialDistortion', tangCoeffs);

prevValidPoints = [];
prevFeatures    = [];

wState = warning('off', 'vision:ransac:maxTrialsReached');
restoreWarn = onCleanup(@() warning(wState));

fprintf('Demarrage odometrie visuelle monoculaire (%d trames)...\n', N);

for k = 1:N
    I = imread(images{k});
    if size(I, 3) == 3
        I = rgb2gray(I);
    end
    I = undistortImage(I, intrinsics);

    points = detectFASTFeatures(I, 'MinContrast', opts.MinContrast);
    if points.Count > opts.NumFeatures
        points = points.selectStrongest(opts.NumFeatures);
    end
    [features, validPoints] = extractFeatures(I, points, 'Method', 'FREAK');

    if k == 1
        prevValidPoints = validPoints;
        prevFeatures    = features;
        continue;
    end

    % Echelle metrique depuis la verite terrain entre k-1 et k
    t_gt      = gtPoses(1:3, 4, k) - gtPoses(1:3, 4, k-1);
    scale     = norm(t_gt);
    scales(k-1) = scale;

    if validPoints.Count < opts.MinMatches || prevValidPoints.Count < opts.MinMatches
        estPoses(:, :, k) = estPoses(:, :, k-1);
        prevValidPoints   = validPoints;
        prevFeatures      = features;
        continue;
    end

    indexPairs = matchFeatures(prevFeatures, features, ...
        'MaxRatio', opts.MatchRatio, ...
        'MatchThreshold', opts.MatchThreshold, ...
        'Unique', true);

    if size(indexPairs, 1) < opts.MinMatches
        estPoses(:, :, k) = estPoses(:, :, k-1);
        prevValidPoints   = validPoints;
        prevFeatures      = features;
        continue;
    end

    matched1 = prevValidPoints(indexPairs(:, 1));
    matched2 = validPoints(indexPairs(:, 2));

    try
        [E, epipolarInliers] = estimateEssentialMatrix(matched1, matched2, intrinsics, ...
            'MaxNumTrials', opts.MaxNumTrials, ...
            'Confidence', opts.RANSACConfidence, ...
            'MaxDistance', opts.MaxDistance);

        numInliers = nnz(epipolarInliers);
        if numInliers < 6
            estPoses(:, :, k) = estPoses(:, :, k-1);
            prevValidPoints   = validPoints;
            prevFeatures      = features;
            continue;
        end

        inlierRatio(k-1) = numInliers / numel(epipolarInliers);

        [R, t] = relativeCameraPose(E, intrinsics, ...
            matched1(epipolarInliers), matched2(epipolarInliers));

        tNorm = norm(t);
        if scale < opts.MinParallax || tNorm < eps
            estPoses(:, :, k) = estPoses(:, :, k-1);
        else
            t_scaled = (t(:) / tNorm) * scale;
            % relativeCameraPose renvoie la pose de la camera 2 relative a la camera 1 : T_{c1,c2} = [R, t; 0 0 0 1]
            T_rel = [R, t_scaled; 0, 0, 0, 1];
            estPoses(:, :, k) = estPoses(:, :, k-1) * T_rel;
        end
    catch
        estPoses(:, :, k) = estPoses(:, :, k-1);
    end

    prevValidPoints = validPoints;
    prevFeatures    = features;

    if mod(k, 40) == 0 || k == N
        fprintf('Frame %4d/%d | Inliers %.1f %% | Scale %.4f m\n', ...
                k, N, 100 * inlierRatio(k-1), scale);
    end
end

if N > 1
    fprintf('Odometrie terminee. Inliers moyens : %.1f %%\n', 100 * mean(inlierRatio));
end
end