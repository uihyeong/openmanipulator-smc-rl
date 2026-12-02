%% export_smc_check.m  (9차/10차 준비) omx_dynamics.py, smc_law.py 검증값과 7차 SMC 게인을 내보낸다
% 실행: 프로젝트 폴더에서 MATLAB R2024b.  결과: w9_ubuntu/dynamics_check.txt, w9_ubuntu/smc_check.txt, 화면에 7차 게인
root = fileparts(fileparts(mfilename('fullpath')));  cd(root);  addpath(root);  addpath(fullfile(root,'w8_dyn'));
W = load(fullfile('w7_out','w7_results.mat'), 'cfg', 'Mbar', 'k_sel');
K2 = W.cfg.ftsmc.K2(:);  phi = max(W.cfg.ftsmc.phi_default*ones(4,1), W.cfg.ftsmc.phi_min(:));
fprintf('k_sel %g\nK2 %s\nphi_min %s\nphi %s\nMbar %s\nTc %g\n', W.k_sel, mat2str(K2',8), mat2str(W.cfg.ftsmc.phi_min(:)',8), mat2str(phi',8), mat2str(W.Mbar',8), W.cfg.Tc);
[M0,h0] = omx_dyn(zeros(4,1), zeros(4,1), 1, 0);  fprintf('M0diag(q=0) %s\nG(q=0) %s\n', mat2str(diag(M0)',6), mat2str(h0',6));
P = w8_params();  fprintf('alpha %g xi %g tau_limit %g\n', P.alpha, P.xi, P.tau_limit);
rng(3);
fid = fopen(fullfile('w9_ubuntu','dynamics_check.txt'), 'w');
for k = 1:10
    q = (2*rand(4,1)-1).*[2.5;1.3;1.2;1.5];  dq = 2*(2*rand(4,1)-1);  rho = 1 + 0.2*(k>5);  mp = 0.2*(mod(k,2)==0);
    [M,h] = omx_dyn(q, dq, rho, mp);
    fprintf(fid, '%s | %s | %s | %s | %s\n', num2str(q',12), num2str(dq',12), num2str([rho mp],12), num2str(M(:)',12), num2str(h',12));
end
fclose(fid);
% SMC 검증: 8차 법칙 (w8_ctrl, 토크 한계 포함) 과 7차 법칙
fid = fopen(fullfile('w9_ubuntu','smc_check.txt'), 'w');
for k = 1:10
    q = (2*rand(4,1)-1).*[1;1;1;1];  dq = 0.5*(2*rand(4,1)-1);
    qd = q + 0.05*(2*rand(4,1)-1);  dqd = dq + 0.2*(2*rand(4,1)-1);  ddqd = 0.5*(2*rand(4,1)-1);
    if k <= 5, g = [100 0 0 0 100]; else, g = [10 0 0 0 0] + rand(1,5).*[50 20 20 20 50]; end
    t8 = w8_ctrl(P, g, q, dq, qd, dqd, ddqd);
    e = qd - q;  de = dqd - dq;  lam = W.k_sel;  s = de + lam*e;
    [M,h] = omx_dyn(q, dq, 1, 0);
    t7 = M*(ddqd + W.k_sel*s + lam*de) + h + K2.*max(min(s./phi, 1), -1);
    t7 = min(max(t7, -2.05), 2.05);
    fprintf(fid, '%s | %s | %s | %s | %s | %s | %s | %s\n', num2str(q',12), num2str(dq',12), num2str(qd',12), num2str(dqd',12), num2str(ddqd',12), num2str(g,12), num2str(t8',12), num2str(t7',12));
end
fclose(fid);
disp('done');
