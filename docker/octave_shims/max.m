function varargout = max(varargin)
% Octave shim: adds MATLAB's max(x,[],'all') form; everything else -> builtin.
n = nargout; if n < 1, n = 1; end
if nargin == 3 && ischar(varargin{3}) && strcmpi(varargin{3}, 'all')
  [varargout{1:n}] = builtin('max', varargin{1}(:));
else
  [varargout{1:n}] = builtin('max', varargin{:});
end
end
