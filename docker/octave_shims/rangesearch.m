function [idx, D] = rangesearch(X, Y, r)
% Octave shim for MATLAB rangesearch (Statistics Toolbox), Euclidean:
% cell arrays (one per query row) of indices into X (sorted by distance)
% within radius r, as row vectors like MATLAB.
X = double(X); Y = double(Y);
nY = size(Y,1); idx = cell(nY,1); D = cell(nY,1);
xx = sum(X.^2, 2)'; bs = 64; r2 = r*r;
for s = 1:bs:nY
  rr = s:min(s+bs-1, nY);
  d2 = sum(Y(rr,:).^2, 2) + xx - 2*Y(rr,:)*X';
  for q = 1:numel(rr)
    j = find(d2(q,:) <= r2);
    [dd, o] = sort(d2(q,j));
    idx{rr(q)} = j(o); D{rr(q)} = sqrt(max(dd,0));
  end
end
end
