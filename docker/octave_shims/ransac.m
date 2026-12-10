function [model, inlierIdx, status] = ransac(data, fitFcn, distFcn, sampleSize, maxDistance, varargin)
% Octave shim for MATLAB Computer Vision Toolbox ransac (MSAC variant, like
% MATLAB): defaults MaxNumTrials=1000, Confidence=99; best model is refit
% on all inliers (as MATLAB does) and inliers are recomputed.
maxTrials = 1000; confidence = 99;
for k = 1:2:numel(varargin)
  switch lower(varargin{k})
    case 'maxnumtrials', maxTrials = varargin{k+1};
    case 'confidence',   confidence = varargin{k+1};
  end
end
data = double(data);
N = size(data, 1);
status = 0;
bestCost = inf; model = []; inlierIdx = false(N, 1);
if N < sampleSize
  status = 1; return;
end
trial = 0; needed = maxTrials;
while trial < min(needed, maxTrials)
  trial = trial + 1;
  s = randperm(N, sampleSize);
  m = fitFcn(data(s, :));
  if isempty(m) || any(~isfinite(m(:))), continue; end
  d = distFcn(m, data);
  d(d > maxDistance) = maxDistance;
  cost = sum(d);
  if cost < bestCost
    bestCost = cost; model = m;
    inl = distFcn(m, data) < maxDistance;
    ratio = sum(inl) / N;
    if ratio > 0
      p = ratio ^ sampleSize;
      if p >= 1, needed = 0; else
        needed = ceil(log(1 - confidence/100) / log(1 - p));
      end
    end
  end
end
if isempty(model), status = 2; return; end
inlierIdx = distFcn(model, data) < maxDistance;
if sum(inlierIdx) >= sampleSize
  m2 = fitFcn(data(inlierIdx, :));
  if all(isfinite(m2(:)))
    model = m2;
    inlierIdx = distFcn(model, data) < maxDistance;
  end
end
inlierIdx = logical(inlierIdx(:));
end
