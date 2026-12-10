function pc = pcread(fname)
% Octave shim for MATLAB pcread (Computer Vision Toolbox): ASCII PCD only.
% Returns a struct with Location (N x 3 single) and, if present, Intensity.
fname = char(fname);
fid = fopen(fname, 'r');
if fid < 0, error('pcread: cannot open %s', fname); end
fields = {}; 
while true
  l = fgetl(fid);
  if ~ischar(l), error('pcread: no DATA line in %s', fname); end
  t = strsplit(strtrim(l));
  if strcmp(t{1}, 'FIELDS'), fields = t(2:end); end
  if strcmp(t{1}, 'DATA')
    if ~strcmp(t{2}, 'ascii'), error('pcread shim: only ascii PCD supported'); end
    break;
  end
end
nf = numel(fields);
A = fscanf(fid, '%f', [nf, inf])';
fclose(fid);
pc = struct();
ix = find(strcmp(fields,'x')); iy = find(strcmp(fields,'y')); iz = find(strcmp(fields,'z'));
pc.Location = single(A(:, [ix iy iz]));
ii = find(strcmp(fields,'intensity'));
if ~isempty(ii), pc.Intensity = single(A(:, ii)); else pc.Intensity = []; end
pc.Count = size(A,1);
end
