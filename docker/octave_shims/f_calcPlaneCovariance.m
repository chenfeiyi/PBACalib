function Sigma_n_q = f_calcPlaneCovariance(U,Lambda,pts,e_d,e_theta)
% Vectorised, numerically equivalent rewrite of upstream
% matlab/utils/f_calcPlaneCovariance.m (plane normal/centre covariance from
% per-point LiDAR noise, as in VoxelMap). The upstream per-point loop takes
% minutes per frame in Octave for ~10^5 plane points.
% Uses N*N' = I - d*d' (b1, b2, d orthonormal) so that
%   Sigma_p = e_d^2 d d' + sin(e_theta)^2 r^2 (I - d d');
% points with d(3)==0 (non-orthogonal base vector upstream) use the loop.
pts = double(pts);
q = mean(pts,2); num = size(pts,2);
u1 = U(:,1); u2 = U(:,2); n = U(:,3);
c1 = num*(Lambda(3,3)-Lambda(1,1)); c2 = num*(Lambda(3,3)-Lambda(2,2));
Sd = e_d*e_d; Sa = sind(e_theta)^2;
B1 = u1*n'+n*u1'; B2 = u2*n'+n*u2';
r = sqrt(sum(pts.^2,1)); D = pts./r;
special = (D(3,:)==0);
P = pts - q;
A = (B1'*P)/c1; B = (B2'*P)/c2;          % 3 x num (a_i, b_i)
da = sum(D.*A,1); db = sum(D.*B,1);
w = Sa*r.^2;
aSa = Sd*da.^2 + w.*(sum(A.*A,1)-da.^2);
aSb = Sd*da.*db + w.*(sum(A.*B,1)-da.*db);
bSb = Sd*db.^2 + w.*(sum(B.*B,1)-db.^2);
SA = Sd*D.*da + w.*(A - D.*da);           % Sigma_p a_i
SB = Sd*D.*db + w.*(B - D.*db);
% Sigma_p summed: Sd d d' + w (I - d d')
ok = ~special & all(isfinite([aSa;aSb;bSb;SA;SB;D]),1);
MM = u1*u1'*sum(aSa(ok)) + (u1*u2'+u2*u1')*sum(aSb(ok)) + u2*u2'*sum(bSb(ok));
MS = (u1*sum(SA(:,ok),2)' + u2*sum(SB(:,ok),2)')/num;
Dk = D(:,ok); wk = w(ok);
SS = (Sd*(Dk*Dk') + sum(wk)*eye(3) - (Dk.*wk)*Dk')/num^2;
Sigma_n_q = [MM, MS; MS', SS];
idx_sp = find(special);
if ~isempty(idx_sp)
  Sigma_n_q = Sigma_n_q + loop_part(U,Lambda,pts(:,idx_sp),q,num,e_d,e_theta);
end
end

function S = loop_part(U,Lambda,pts,q,num,e_d,e_theta)
S = zeros(6); u1=U(:,1); u2=U(:,2); u3=U(:,3); n=u3;
Sigma_d = e_d*e_d; Sigma_dir = [sind(e_theta)^2,0;0,sind(e_theta)^2];
for idx=1:size(pts,2)
  pt = pts(:,idx); dir = pt./norm(pt); depth = norm(pt);
  base_vector1 = [0,1,0]';
  base_vector2 = cross(base_vector1,dir); base_vector2 = base_vector2./norm(base_vector2);
  N = [base_vector1, base_vector2];
  sk = [0,-dir(3),dir(2);dir(3),0,-dir(1);-dir(2),dir(1),0];
  A_i = [dir, -depth*sk*N];
  Sigma_p_i = A_i*[Sigma_d,0,0;[[0,0]',Sigma_dir]]*A_i';
  F13 = (pt-q)'*(u1*n'+n*u1')/(num*(Lambda(3,3)-Lambda(1,1)));
  F23 = (pt-q)'*(u2*n'+n*u2')/(num*(Lambda(3,3)-Lambda(2,2)));
  J = [U*[F13;F23;0,0,0]; eye(3)/num];
  Si = J*Sigma_p_i*J';
  if sum(isnan(Si))>0, continue; end
  S = S + Si;
end
end
