function [idx, D] = knnsearch(X, Y, varargin)
% Octave shim for MATLAB knnsearch (Statistics Toolbox), Euclidean, any K.
% statistics-1.7.3's knnsearch takes minutes for 600k LiDAR points x a few
% hundred queries; this blocked brute force takes ~1 s. idx/D: nY x K.
K = 1;
for k = 1:2:numel(varargin)
  if strcmpi(varargin{k}, 'k'), K = varargin{k+1}; end
end
X = double(X); Y = double(Y);
nY = size(Y,1); idx = zeros(nY, K); D = zeros(nY, K);
xx = sum(X.^2, 2)';
bs = 64;
for s = 1:bs:nY
  r = s:min(s+bs-1, nY);
  d2 = sum(Y(r,:).^2, 2) + xx - 2*Y(r,:)*X';
  if K == 1
    [m, j] = min(d2, [], 2); idx(r) = j; D(r) = sqrt(max(m, 0));
  else
    [m, j] = sort(d2, 2); idx(r,:) = j(:,1:K); D(r,:) = sqrt(max(m(:,1:K), 0));
  end
end
end
