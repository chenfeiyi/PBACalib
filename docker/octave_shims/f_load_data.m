function [file_list,varargout]=f_load_data(folder_path,varargin)
% Octave-compatible copy of upstream matlab/utils/f_load_data.m: same logic
% (sort files by the integer part of their name, load pcd/img), but using
% char/cellstr instead of MATLAB string arithmetic ("a"+"b"), split, string.
folder_path = char(folder_path);
data_list = dir(folder_path);
data_list = data_list(~ismember({data_list.name}, {'.','..'}));
names = {}; file_num = [];
for idx = 1:numel(data_list)
  if data_list(idx).isdir, continue; end
  nm = data_list(idx).name;
  sub = strsplit(nm, '.');
  file_num(end+1) = str2double(sub{1});
  names{end+1} = nm;
end
[~, I] = sort(file_num);
file_list = char(names(I));
data_raw = {};
if nargin==2 && nargout==2
  data_type = varargin{1};
  for idx = 1:size(file_list,1)
    f = fullfile(folder_path, strtrim(file_list(idx,:)));
    if strcmp(data_type, 'pcd')
      disp(['load pcd: ' strtrim(file_list(idx,:))]);
      data = pcread(f);
      data_raw{idx} = data.Location';
    elseif strcmp(data_type, 'img')
      disp(['load image: ' strtrim(file_list(idx,:))]);
      data_raw{idx} = imread(f);
    end
  end
  varargout{1} = data_raw;
end
end
