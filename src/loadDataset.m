function [images, K, distCoeffs, gtPoses, timestamps] = loadDataset(datasetPath, seqName, maxFrames)
% LOADDATASET
% Charge une sequence TUM RGB-D (freiburg1 ou freiburg2) - compatible R2018b
%
% Exemple :
%   [imgs, K, dist, gt, ts] = loadDataset(fullfile(pwd,'data'), ...
%       'rgbd_dataset_freiburg2_large_with_loop', 400);

if nargin < 3 || isempty(maxFrames)
    maxFrames = inf;
end

seqPath = fullfile(datasetPath, seqName);
rgbTxt  = fullfile(seqPath, 'rgb.txt');
gtTxt   = fullfile(seqPath, 'groundtruth.txt');

if exist(rgbTxt, 'file') ~= 2
    error('Fichier rgb.txt introuvable : %s', rgbTxt);
end
if exist(gtTxt, 'file') ~= 2
    error('Fichier groundtruth.txt introuvable : %s', gtTxt);
end

% ---------- Parametres camera (TUM2.yaml + officiels) ----------
if ~isempty(strfind(seqName, 'freiburg2'))
    fx = 520.908620;
    fy = 521.007327;
    cx = 325.141442;
    cy = 249.701764;
    distCoeffs = [0.231222, -0.784899, -0.003257, -0.000105, 0.917205]; % k1 k2 p1 p2 k3
elseif ~isempty(strfind(seqName, 'freiburg1'))
    fx = 517.3; fy = 516.5; cx = 318.6; cy = 255.3;
    distCoeffs = [0.2624, -0.9531, -0.0054, 0.0026, 1.1633];
else
    error('Sequence non reconnue (freiburg1 ou freiburg2 attendu).');
end

K = [fx 0 cx; 0 fy cy; 0 0 1];

% ---------- Lecture des fichiers (compatible MATLAB R2018b) ----------
fidRgb = fopen(rgbTxt, 'r');
if fidRgb == -1
    error('Impossible d''ouvrir rgb.txt : %s', rgbTxt);
end
rawRgb = textscan(fidRgb, '%f %s', 'CommentStyle', '#', ...
                  'Delimiter', {' ', '\t'}, 'MultipleDelimsAsOne', true);
fclose(fidRgb);

rgbTimestamps = rawRgb{1};
rgbRelPaths   = rawRgb{2};

fidGt = fopen(gtTxt, 'r');
if fidGt == -1
    error('Impossible d''ouvrir groundtruth.txt : %s', gtTxt);
end
rawGt = textscan(fidGt, '%f %f %f %f %f %f %f %f', 'CommentStyle', '#', ...
                 'Delimiter', {' ', '\t'}, 'MultipleDelimsAsOne', true);
fclose(fidGt);

gtData = cell2mat(rawGt);

if isempty(rgbTimestamps) || isempty(gtData)
    error('Donnees vides dans rgb.txt ou groundtruth.txt pour la sequence %s.', seqName);
end

if isinf(maxFrames)
    N = length(rgbTimestamps);
else
    N = min(length(rgbTimestamps), maxFrames);
end

images = cell(N, 1);
for k = 1:N
    relFile = strrep(rgbRelPaths{k}, '/', filesep);
    images{k} = fullfile(seqPath, relFile);
end
timestamps = rgbTimestamps(1:N);

% Association temporelle (plus proche voisin)
gtPoses = zeros(4, 4, N);
for k = 1:N
    [~, idx] = min(abs(gtData(:, 1) - timestamps(k)));
    t = gtData(idx, 2:4)';
    q = gtData(idx, [8 5 6 7]); % qw qx qy qz
    R = quat2rotm(q);
    gtPoses(:, :, k) = [R t; 0 0 0 1];
end

fprintf('======================================================\n');
fprintf('Sequence : %s\n', seqName);
fprintf('Images   : %d\n', N);
fprintf('K =\n'); disp(K);
fprintf('Distorsion [k1 k2 p1 p2 k3] = [%.6f %.6f %.6f %.6f %.6f]\n', distCoeffs);
fprintf('======================================================\n');
end