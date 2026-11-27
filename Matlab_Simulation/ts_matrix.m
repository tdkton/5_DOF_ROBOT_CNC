function M = ts_matrix(x)
%TS_MATRIX timeseries tu To Workspace -> ma tran N x n (moi hang 1 mau, ma tran 3x3 -> 9 cot theo cot).
N = numel(x.Time);
D = x.Data;
if ismatrix(D) && size(D, 1) == N && N > 1
    M = D;                                        % da la N x n
else
    M = reshape(D, [], N)';                       % n1 x n2 x N
end
end
