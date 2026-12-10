function q = rotm2quat(R)
% Octave shim for MATLAB rotm2quat (Robotics/Navigation Toolbox): [w x y z], w>=0.
q = zeros(size(R,3), 4);
for i = 1:size(R,3)
  M = R(:,:,i);
  if any(~isfinite(M(:))), q(i,:) = NaN; continue; end  % NaN in -> NaN out (no abort)
  K = [M(1,1)-M(2,2)-M(3,3), M(2,1)+M(1,2), M(3,1)+M(1,3), M(2,3)-M(3,2);
       M(2,1)+M(1,2), M(2,2)-M(1,1)-M(3,3), M(3,2)+M(2,3), M(3,1)-M(1,3);
       M(3,1)+M(1,3), M(3,2)+M(2,3), M(3,3)-M(1,1)-M(2,2), M(1,2)-M(2,1);
       M(2,3)-M(3,2), M(3,1)-M(1,3), M(1,2)-M(2,1), M(1,1)+M(2,2)+M(3,3)] / 3;
  [V, D] = eig(K);
  [~, j] = max(diag(D));
  v = V(:, j);
  qq = [v(4), -v(1), -v(2), -v(3)];   % K above is built for R'; conjugate
  if qq(1) < 0, qq = -qq; end
  q(i, :) = qq / norm(qq);
end
end
