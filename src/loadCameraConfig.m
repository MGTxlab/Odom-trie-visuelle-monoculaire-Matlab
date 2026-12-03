function [K, distCoeffs] = loadCameraConfig(configDir, seqName)
% LOADCAMERACONFIG Charge K et distCoeffs depuis tum2.yaml (ou valeurs de repli)

if contains(seqName, 'freiburg2')
    yamlFile = fullfile(configDir, 'tum2.yaml');
    % Valeurs de repli officielles TUM freiburg2
    fx = 520.908620; fy = 521.007327;
    cx = 325.141442; cy = 249.701764;
    distCoeffs = [0.231222, -0.784899, -0.003257, -0.000105, 0.917205];
elseif contains(seqName, 'freiburg1')
    yamlFile = fullfile(configDir, 'tum1.yaml');
    fx = 517.3; fy = 516.5; cx = 318.6; cy = 255.3;
    distCoeffs = [0.2624, -0.9531, -0.0054, 0.0026, 1.1633];
else
    error('loadCameraConfig:UnknownSequence', ...
          'Séquence non reconnue : %s', seqName);
end

if exist(yamlFile, 'file') == 2
    vals = parseFlatYaml(yamlFile);
    if isfield(vals, 'fx'), fx = vals.fx; end
    if isfield(vals, 'fy'), fy = vals.fy; end
    if isfield(vals, 'cx'), cx = vals.cx; end
    if isfield(vals, 'cy'), cy = vals.cy; end
    distCoeffs = [ ...
        getOrDefault(vals, 'k1', distCoeffs(1)), ...
        getOrDefault(vals, 'k2', distCoeffs(2)), ...
        getOrDefault(vals, 'p1', distCoeffs(3)), ...
        getOrDefault(vals, 'p2', distCoeffs(4)), ...
        getOrDefault(vals, 'k3', distCoeffs(5)) ...
    ];
end

K = [fx 0 cx; 0 fy cy; 0 0 1];
end

function s = parseFlatYaml(yamlFile)
s = struct();
fid = fopen(yamlFile, 'r');
if fid == -1
    return;
end
cleanupObj = onCleanup(@() fclose(fid));

while ~feof(fid)
    line = strtrim(fgetl(fid));
    if ~ischar(line) || isempty(line) || startsWith(line, '#') || startsWith(line, '%')
        continue;
    end
    idx = strfind(line, ':');
    if isempty(idx)
        continue;
    end
    key = strtrim(line(1:idx(1)-1));
    valStr = strtrim(line(idx(1)+1:end));
    valStr = regexprep(valStr, '^"|"$', '');
    numVal = str2double(valStr);
    if ~isnan(numVal) && isvarname(key)
        s.(key) = numVal;
    end
end
end

function v = getOrDefault(s, fieldName, defaultVal)
if isfield(s, fieldName)
    v = s.(fieldName);
else
    v = defaultVal;
end
end