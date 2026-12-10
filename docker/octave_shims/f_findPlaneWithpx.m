function [p_model_o,p_cov]= f_findPlaneWithpx(pxs,pts_l_i,Tl2c,K)
% Same logic as upstream matlab/utils/f_findPlaneWithpx.m; only the
% rangesearch result is gathered with a single concatenation instead of
% growing an array inside a loop (quadratic, very slow in Octave for
% ~10^6 neighbour indices).
p_model_o=[0,0,0,0];
[idx,dist] = f_findPtsfromPx(pxs,pts_l_i,Tl2c,K);
pts1 = pts_l_i(:,idx);
idx_valid = find(dist<5);
pts2 = pts1(:,idx_valid);
[p_model,inliers] = f_plane_ransac(pts2,0.06);
if size(inliers,1)<6
    p_cov=[];
    p_model_o=[];
    return;
end
dists = p_model(1:3,1)'*(pts_l_i-p_model(4:6,1));
dists = abs(dists);
idxs = find(dists<0.06);
pts3 = pts_l_i(:,idxs);
[idx_range,d]=rangesearch(pts3',pts2',0.2);
idxs = unique([idx_range{:}]);
pts4 = pts3(:,idxs);
[p_model_o,inliers,p_cov] = f_plane_ransac(pts4,0.01);
end
