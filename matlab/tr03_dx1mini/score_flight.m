function S = score_flight(est, gt, rpe_window)
%SCORE_FLIGHT  Score an onboard trajectory against Vicon ground truth, eqs. (3.1)-(3.6).
%   est, gt: N x 8 arrays [t x y z qw qx qy qz] (seconds, metres, unit quaternion body->world),
%   e.g. readmatrix('estimate.csv') with the header row removed.
%   Returns a struct with the clock offset, the alignment and ATE, RPE and attitude errors.
if nargin < 3, rpe_window = 1.0; end

% (3.1) clock offset: maximize the correlation of the angular-rate magnitudes
we = rate_mag(est); wg = rate_mag(gt);
taus = -1:0.002:1; c = -inf(size(taus));
for k = 1:numel(taus)
    b = interp1(wg(:,1), wg(:,2), we(:,1) + taus(k), 'linear', NaN);
    ok = ~isnan(b);
    if nnz(ok) > 10, cc = corrcoef(we(ok,2), b(ok)); c(k) = cc(1,2); end
end
[~, kbest] = max(c); S.tau = taus(kbest);

% associate: ground truth sampled at the estimate's time stamps
tq = est(:,1) + S.tau;
in = tq >= gt(1,1) & tq <= gt(end,1);
est = est(in,:); tq = tq(in);
P = est(:,2:4);
Q = interp1(gt(:,1), gt(:,2:4), tq);
qg = interp1(gt(:,1), gt(:,5:8), tq, 'nearest');
S.n = size(P,1);

% (3.2)-(3.3) Umeyama / Kabsch alignment, rotation and translation only
pm = mean(P); qm = mean(Q);
H = (P - pm)' * (Q - qm);
[U, ~, V] = svd(H);
D = diag([1 1 sign(det(V*U'))]);
S.R = V*D*U'; S.t = qm' - S.R*pm';

% (3.4) absolute trajectory error
Pa = (S.R*P' + S.t)';
e = sqrt(sum((Pa - Q).^2, 2));
S.ate_rmse = sqrt(mean(e.^2)); S.ate_max = max(e); S.ate_t = tq; S.ate = e;

% (3.6) attitude error as one rotation angle, and its yaw part
ang = zeros(S.n,1); yaw = ang;
for i = 1:S.n
    Re = quat_to_rotm(qg(i,:))' * S.R * quat_to_rotm(est(i,5:8));
    ang(i) = acosd(max(-1, min(1, (trace(Re) - 1)/2)));
    yaw(i) = atan2d(Re(2,1), Re(1,1));
end
S.att_rmse_deg = sqrt(mean(ang.^2)); S.att_max_deg = max(ang); S.yaw_rmse_deg = sqrt(mean(yaw.^2)); S.att = ang;

% (3.5) relative pose error over a fixed time window (translation part)
j = 1; r = [];
for i = 1:S.n
    while j <= S.n && tq(j) < tq(i) + rpe_window, j = j + 1; end
    if j > S.n, break; end
    Ri = quat_to_rotm(est(i,5:8)); Rg = quat_to_rotm(qg(i,:));
    dP = Ri' * (P(j,:) - P(i,:))';           % displacement in the estimate's body frame
    dQ = Rg' * (Q(j,:) - Q(i,:))';           % same in the ground-truth body frame
    r(end+1) = norm(dP - dQ); %#ok<AGROW>
end
S.rpe_window = rpe_window; S.rpe_trans_rmse = sqrt(mean(r.^2));
end

function w = rate_mag(tr)
n = size(tr,1); w = zeros(n-1, 2);
for i = 2:n
    dR = quat_to_rotm(tr(i-1,5:8))' * quat_to_rotm(tr(i,5:8));
    w(i-1,:) = [(tr(i,1) + tr(i-1,1))/2, acos(max(-1, min(1, (trace(dR) - 1)/2))) / (tr(i,1) - tr(i-1,1))];
end
end
