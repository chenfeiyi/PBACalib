% Headless Octave driver for PBACalib. Follows upstream matlab/main_cali_real.m
% step by step (same functions, same thresholds); only differences:
%  * data path / mode come from env vars PBA_DATA and PBA_MODE (real|simu)
%  * optimizers are called with is_display=false (their progress printing
%    uses MATLAB string arithmetic "a"+num2str(b), which Octave can't do)
%  * the final intensity-projection figure is written to a PNG file
%  * residual metrics are printed (plane-induced reprojection error before /
%    after optimisation; for simu also rotation/translation error vs. GT)
1;
function e = transfer_err(detect_info, Tl2c, poses, scale, K)
  % plane-induced pixel transfer error (the residual PBACalib minimises):
  % back-project u_i onto the LiDAR plane, transfer to camera j, compare to u_j
  e = [];
  for k = 1:numel(detect_info)
    d = detect_info{k};
    if isempty(poses)
      Tij = d.T_j*inv(d.T_i); Tij(1:3,4) = scale*Tij(1:3,4);
    else
      Tij = poses{d.idx_j}*inv(poses{d.idx_i});
    end
    e = [e, f_PxsWithProErr_l(d.ui, d.uj, d.p_model, Tij, Tl2c, K)];
  end
end
more off; warning('off', 'all');
pkg load statistics
up = '/opt/PBACalib/matlab';
addpath(fullfile(up,'colmap')); addpath(fullfile(up,'utils/plane_ransac'));
addpath(fullfile(up,'utils')); addpath(fullfile(up,'visualize'));
addpath(fullfile(up,'LM_solver/jocbian')); addpath(fullfile(up,'LM_solver/obj'));
addpath(fullfile(up,'LM_solver'));
addpath('/opt/octave_shims');   % last addpath => first on the path
rand('seed', 1); randn('seed', 1); rand('state', 1); randn('state', 1);

data_path = getenv('PBA_DATA'); mode = getenv('PBA_MODE');
if isempty(mode), mode = 'real'; end
out_dir = getenv('PBA_OUT'); if isempty(out_dir), out_dir = '/tmp'; end
printf('[demo] mode=%s data=%s\n', mode, data_path);

if strcmp(mode, 'real')
  % parameters from main_cali_real.m
  K = [897.4566,0,635.4040; 0,896.7992,375.3149; 0,0,1];
  TInit = [0 -1 0 0; 0 0 -1 0; 1 0 0 0; 0 0 0 1];
  if strcmp(getenv('PBA_TINIT'), 'readme')
    % TInit given in the README for data/real/scene2
    TInit = [0.0324 -0.9994 0.0130 -0.0152; 0.0215 -0.0123 -0.9997 0.0695;
             0.9992 0.0327 0.0211 -0.0132; 0 0 0 1];
  end
  img_folder = fullfile(data_path, 'img_un');
  TGt = [];
else
  % parameters from main_cali_simu.m
  K = [639.9976491530514, 0.0, 640.5; 0.0, 639.9976491530514, 360.5; 0.0, 0.0, 1.0];
  TGt = [0.1564 -0.9877 0.0000 0.2807; -0.0775 -0.0123 -0.9969 0.2108;
         0.9846 0.1560 -0.0785 -0.1296; 0 0 0 1.0000];
  delatT = [[eul2rotm([2*pi/180,3*pi/180,0]),[0.3,0.5,0]'];[0,0,0,1]];
  TInit = delatT*TGt;
  img_folder = fullfile(data_path, 'img');
end
pcd_folder = fullfile(data_path, 'pcd');
t0 = tic;
disp('***************load images and pcds*************');
[img_list,imgs_raw] = f_load_data(img_folder,'img');
[pcd_list,pcds_raw] = f_load_data(pcd_folder,'pcd');

disp('***************read sfm model *************');
[cameras,images,points3D] = read_model(fullfile(data_path,'models'));
points3D = f_planeChooseInCamera(points3D);

disp('***************Camera Pose Optimization*************');
img_keys = keys(images);
[~,pts3d] = f_getPxPoints3D(images,points3D,img_keys{1});
[p_model,inliers] = f_plane_ransac(pts3d,0.05);
detect_info = f_dataPreprocess2(images,points3D,K,p_model);
printf('camera-pair observations: %d pairs\n', numel(detect_info));
[cam_pose_o] = f_optm_MLE_cam(detect_info,images,K,false);
for idx=1:size(images,1)
  id = img_keys{idx};
  sub_image = images(id); T = cam_pose_o{id};
  sub_image.R = T(1:3,1:3); sub_image.t = T(1:3,4);
  images(id) = sub_image;
end

disp('***************Initialize transformation *************');
[T1,scale,conf,lambda_min] = f_initT_withPlane(images,points3D,pcds_raw,TInit,K);
printf('scale=%.6f conf=%.3g lambda_min=%.3g\n', scale, conf, lambda_min);
if conf<4e-5 && lambda_min<4e-3
  disp('The distribution of the input data is not good');
  disp('[demo] RESULT: FAIL (initialisation rejected)'); exit(1);
end
disp('The intial transformation from lidar to camera is:'); disp(T1);

disp('***************optimize transformation *************');
disp('data preprocessing...');
detect_info = f_dataPreprocess(images,points3D,pcds_raw,scale,T1,K);
if isempty(detect_info)
  disp('[demo] RESULT: FAIL (no plane correspondences)'); exit(1);
end
printf('LiDAR-plane / image-pair observations: %d\n', numel(detect_info));
disp('start calibration');
[T3,cam_pose3,T_cov] = f_optm_MLE_with_cam(detect_info,images,T1,K,double(scale),false);
disp('The final transformation from lidar to camera is:'); disp(T3);


e1 = transfer_err(detect_info, T1, [], scale, K);
e3 = transfer_err(detect_info, T3, cam_pose3, scale, K);
printf('plane-induced transfer error (px), init T1 : mean %.3f  median %.3f  rms %.3f  (n=%d)\n', mean(e1), median(e1), sqrt(mean(e1.^2)), numel(e1));
printf('plane-induced transfer error (px), final T3: mean %.3f  median %.3f  rms %.3f  (n=%d)\n', mean(e3), median(e3), sqrt(mean(e3.^2)), numel(e3));
% LiDAR plane fit residual (RMS point-to-plane, from the per-frame plane RANSAC)
pr = [];
for k = 1:numel(detect_info)
  d = detect_info{k}; pc = pcds_raw{d.idx_i};
  dist = abs(d.p_model(1:3)'*(double(pc) - d.p_model(4:6)));
  pr(end+1) = sqrt(mean(dist(dist<0.01).^2));
end
printf('LiDAR plane fit residual (RMS, inliers <1cm): %.4f m\n', mean(pr));
sd = sqrt(abs(diag(T_cov)))';
printf('posterior std of extrinsic [rot(rad) x3, trans(m) x3]: %s\n', mat2str(sd, 3));
eul = rotm2eul_zyx(T3(1:3,1:3))*180/pi;
printf('T3 euler ZYX (deg): %s   t (m): %s\n', mat2str(eul,4), mat2str(T3(1:3,4)',4));
[dra,dta] = f_err_analysis(T1,T3);
printf('refinement changed the extrinsic by: rot %.4f deg, trans %.4f m\n', dra, dta);
ids = []; for k=1:numel(detect_info), ids = [ids double(detect_info{k}.idx_i) double(detect_info{k}.idx_j)]; end
printf('cameras covered by LiDAR-plane observations: %d of %d\n', numel(unique(ids)), double(images.Count));
pass = all(isfinite(T3(:))) && dta > 0 && abs(det(T3(1:3,1:3))-1) < 1e-6 && median(e3) <= median(e1) + 1e-9;
if ~isempty(TGt)
  [ra1,ta1] = f_err_analysis(TGt,T1);
  [ra3,ta3] = f_err_analysis(TGt,T3);
  printf('vs ground truth: init  rot err %.4f deg, trans err %.4f m\n', ra1, ta1);
  printf('vs ground truth: final rot err %.4f deg, trans err %.4f m\n', ra3, ta3);
  pass = pass && ra3 < 1.0 && ta3 < 0.05;
end
% projection figure like main_cali_real.m (intensity coloured if available)
try
  pc_raw = pcread(fullfile(pcd_folder, strtrim(pcd_list(1,:))));
  if isempty(pc_raw.Intensity), inten = ones(1,size(pc_raw.Location,1)); else inten = pc_raw.Intensity'; end
  img_pro = f_pro_livox2cam_i(pc_raw.Location', imgs_raw{1}, K, T3, inten);
  fn = fullfile(out_dir, ['projection_' mode '.png']);
  imwrite(img_pro, fn); printf('projection image written: %s\n', fn);
catch err
  printf('projection image skipped: %s\n', err.message);
end
printf('elapsed: %.1f s\n', toc(t0));
if pass, disp('[demo] RESULT: PASS'); else, disp('[demo] RESULT: FAIL'); end
