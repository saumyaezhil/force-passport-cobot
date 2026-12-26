function [net, st] = net_update(net, st, O, A, w, lr)
% One Adam step on the weighted log-likelihood  sum_n w_n * log pi(A_n | O_n)  (to be MAXIMISED).
%   w = advantages  -> policy gradient (REINFORCE)
%   w = ones        -> behaviour cloning (supervised)
n = numel(A);
H = tanh(net.W1*O + net.b1);
Z = net.W2*H + net.b2; Z = Z - max(Z,[],1); Pm = exp(Z); Pm = Pm./sum(Pm,1);
dZ = Pm; idx = sub2ind(size(dZ), A, 1:n); dZ(idx) = dZ(idx) - 1;
dZ = dZ.*w(:)'/n;
g.W2 = dZ*H'; g.b2 = sum(dZ,2); dH = (net.W2'*dZ).*(1-H.^2); g.W1 = dH*O'; g.b1 = sum(dH,2);
if isempty(st), st.t = 0; for f = {'W1','b1','W2','b2'}, st.m.(f{1}) = zeros(size(net.(f{1}))); st.v.(f{1}) = st.m.(f{1}); end, end
st.t = st.t + 1;
for f = {'W1','b1','W2','b2'}
    k = f{1};
    st.m.(k) = 0.9*st.m.(k) + 0.1*g.(k); st.v.(k) = 0.999*st.v.(k) + 0.001*g.(k).^2;
    net.(k) = net.(k) - lr*(st.m.(k)/(1-0.9^st.t))./(sqrt(st.v.(k)/(1-0.999^st.t)) + 1e-8);
end
end
