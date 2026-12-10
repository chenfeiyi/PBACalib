function E = expm(A)
% Octave shim for expm: MATLAB's expm returns NaN for a non-finite input,
% whereas Octave's aborts (LAPACK DGEBAL XERBLA). Upstream's LM loops rely
% on the MATLAB behaviour (a NaN step is simply rejected), so mimic it.
% Finite input: exact Rodrigues formula for 3x3 skew matrices (the only use
% upstream, f_lee2rotm), otherwise scaling-and-squaring Taylor series.
if any(~isfinite(A(:)))
  E = NaN(size(A)); return;
end
if isequal(size(A), [3 3]) && norm(A + A', 1) < 1e-12*max(1, norm(A, 1))
  w = [A(3,2); A(1,3); A(2,1)]; th = norm(w);
  if th < 1e-12
    E = eye(3) + A + A*A/2;
  else
    E = eye(3) + sin(th)/th*A + (1-cos(th))/th^2*(A*A);
  end
  return;
end
s = max(0, ceil(log2(norm(A, 1))) + 1);
X = A / 2^s; E = eye(size(A)); T = eye(size(A));
for k = 1:20, T = T*X/k; E = E + T; end
for k = 1:s, E = E*E; end
end
