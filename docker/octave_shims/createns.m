function ns = createns(X, varargin)
% Octave shim for MATLAB createns (Statistics Toolbox): the searcher object
% is replaced by the raw reference matrix (consumed by the knnsearch shim).
ns = double(X);
end
