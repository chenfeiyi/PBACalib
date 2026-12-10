function R = eul2rotm(eul, seq)
% Octave shim for MATLAB eul2rotm, default 'ZYX' sequence.
if nargin < 2, seq = 'ZYX'; end
R = zeros(3,3,size(eul,1));
for i = 1:size(eul,1)
  M = eye(3);
  for k = 1:3
    a = eul(i,k);
    switch upper(seq(k))
      case 'X', A = [1 0 0; 0 cos(a) -sin(a); 0 sin(a) cos(a)];
      case 'Y', A = [cos(a) 0 sin(a); 0 1 0; -sin(a) 0 cos(a)];
      case 'Z', A = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1];
    end
    M = M * A;
  end
  R(:,:,i) = M;
end
end
