function [images, K, distCoeffs, gtPoses, timestamps] = loadDataset(datasetPath, seqName, maxFrames, configDir)
% LOADDATASET Charge une sequence TUM RGB-D - compatible R2018b

if nargin < 3 || isempty(maxFrames)
    maxFrames = inf;
end
if nargin < 4 || isempty(configDir)
    configDir = fullfile(fileparts(mfilename('fullpath')), '..', 'config');
end

seqPath = fullfile(datasetPath, seqName);
rgbTxt  = fullfile(seqPath, 'rgb.txt');
gtTxt   = fullfile(seqPath, 'groundtruth.txt');

if exist(rgbTxt, 'file') ~= 2
    error('loadDataset:MissingRgbTxt', 'Fichier rgb.txt introuvable : %s', rgbTxt);
end
if exist(gtTxt, 'file') ~= 2
    error('loadDataset:MissingGtTxt', 'Fichier groundtruth.txt introuvable : %s', gtTxt);
end

[K, distCoeffs] = loadCameraConfig(configDir, seqName);

fidRgb = fopen(rgbTxt, 'r');
if fidRgb == -1
    error('loadDataset:OpenRgbFailed', 'Impossible d''ouvrir rgb.txt : %s', rgbTxt);
end
cleanupRgb = onCleanup(@() fclose(fidRgb));
rawRgb = textscan(fidRgb, '%f %s', 'CommentStyle', '#', ...
                  'Delimiter', {' ', '\t'}, 'MultipleDelimsAsOne', true);
clear cleanupRgb;

fidGt = fopen(gtTxt, 'r');
if fidGt == -1
    error('loadDataset:OpenGtFailed', 'Impossible d''ouvrir groundtruth.txt : %s', gtTxt);
end
cleanupGt = onCleanup(@() fclose(fidGt));
rawGt = textscan(fidGt, '%f %f %f %f %f %f %f %f', 'CommentStyle', '#', ...
                 'Delimiter', {' ', '\t'}, 'MultipleDelimsAsOne', true);
clear cleanupGt;

rgbTimestamps = rawRgb{1};
rgbRelPaths   = rawRgb{2};
gtData        = cell2mat(rawGt);

if isempty(rgbTimestamps) || isempty(gtData)
    error('loadDataset:EmptyData', 'Donnees vides dans %s.', seqName);
end

gtData = gtData(~any(isnan(gtData), 2), :);
if isempty(gtData)
    error('loadDataset:InvalidGtData', 'Toutes les lignes de groundtruth.txt sont invalides.');
end

if isinf(maxFrames)
    N = numel(rgbTimestamps);
else
    N = min(numel(rgbTimestamps), maxFrames);
end

images = cell(N, 1);
for k = 1:N
    relFile = strrep(rgbRelPaths{k}, '/', filesep);
    images{k} = fullfile(seqPath, relFile);
end
timestamps = rgbTimestamps(1:N);

gtTimes = gtData(:, 1);
gtPoses = repmat(eye(4), [1, 1, N]);
for k = 1:N
    [~, idx] = min(abs(gtTimes - timestamps(k)));
    t = gtData(idx, 2:4)';
    q = gtData(idx, [8 5 6 7]); % [qw qx qy qz]
    qNorm = norm(q);
    if qNorm > 0
        q = q / qNorm;
    else
        q = [1 0 0 0];
    end
    R = quat2rotm(q);
    gtPoses(:, :, k) = [R t; 0 0 0 1];
end
end