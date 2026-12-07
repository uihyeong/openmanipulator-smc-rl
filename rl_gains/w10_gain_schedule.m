%% w10_gain_schedule.m  (10차) 8차 강화학습(ddpg_v3) 정책이 0.1 s 마다 고른 게인을 CSV 로 뽑는다
%  실제 로봇(pid_control.py --gain-csv)이 시간에 따라 이 게인을 그대로 따라 쓴다 (정책을 로봇에서 실시간으로 돌리지 않음).
%  경로: 10차 실제 로봇과 같은 시간표 (run10.py COMMON, pid_control.py ref)
%        시작 자세 0 에서 3 s 멈춤 -> 3 s 5차 다항식으로 [0.8 0.4 -0.5 0.6] rad -> 2 s 멈춤 -> 3 s 돌아옴 -> 2 s 멈춤 = 13 s
%  시뮬레이션 조건: 8차 학습 플랜트 (링크 관성 1.2배), 외란 없음, 물체 0 / 50 / 100 / 200 g (처음부터 붙어 있음)
%  정책: OMX_w8_eval.m 이 고른 체크포인트 2250 (w8_eval_log_ddpg_v3.txt)
%  출력: w9_ubuntu/rl_gains/rl_gains_<무게>g.csv  열 = t_s, lam, K1, K2, K3, K4 (시뮬레이션 값, 실제 로봇 배율 곱하기 전)
%        각 행의 게인은 t_s 부터 다음 행 t_s 전까지 쓴다.
%  실행: matlab -batch "w10_gain_schedule"   (윈도우 시뮬레이션 프로젝트 폴더에서. w8_*.m, w8_dyn, w8_out/agents_ddpg_v3 가 필요해서
%        이 레포의 사본은 기록용이다)
addpath('w8_dyn');
[envOpts, ~] = w8_version('ddpg_v3');
outdir = fullfile('w9_ubuntu', 'rl_gains');  if ~isfolder(outdir), mkdir(outdir); end
L = load(fullfile('w8_out', 'agents_ddpg_v3', 'Agent2250.mat'));
P0 = w8_params(envOpts);
actor = getActor(L.saved_agent);
pol_rl = @(ob) w8_gainmap(P0, cell2mat(getAction(actor, {ob})));

mps = [0 0.05 0.1 0.2];
fid = fopen(fullfile(outdir, 'rl_gains_요약.txt'), 'w', 'n', 'UTF-8');
logf = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
logf('8차 ddpg_v3 체크포인트 2250, 10차 실제 로봇 경로 13 s, 외란 없음, 플랜트 관성 1.2배\n');
logf('%6s | %-44s | %-22s | %s\n', '무게', '강화학습 게인 평균 (lam K1 K2 K3 K4)', '움직이는 구간 평균', '평균 오차 [deg] (강화학습 / 고정 게인 100,0,0,0,100)');
for im = 1:numel(mps)
    P = w8_params(envOpts);
    P.mp = mps(im);  P.dist_level = 0;
    [P, ref] = ref10(P);
    r_rl  = run10(P, ref, pol_rl);
    r_fix = run10(P, ref, @(ob) P0.g_init);
    G = r_rl.G;  tA = (0:size(G,1)-1)'*P.Ta;
    fn = fullfile(outdir, sprintf('rl_gains_%dg.csv', round(1000*mps(im))));
    T = array2table([tA G], 'VariableNames', {'t_s', 'lam', 'K1', 'K2', 'K3', 'K4'});
    writetable(T, fn);
    mv = (tA >= 3 & tA < 6) | (tA >= 8 & tA < 11);
    logf('%4.0f g | %6.1f %6.1f %6.1f %6.1f %6.1f              | %5.1f %5.1f %5.1f %5.1f %5.1f | %.3f / %.3f%s\n', ...
         1000*mps(im), mean(G,1), mean(G(mv,:),1), rad2deg(r_rl.mae), rad2deg(r_fix.mae), ...
         ternary(r_rl.fail, '  (강화학습 발산)', ''));
end
fclose(fid);

function [P, ref] = ref10(P)
% pid_control.py 의 ref() 와 같은 시간표 (hold_before 3, T 3, hold_mid 2, hold_after 2)
    tb = 3;  Tm = 3;  hm = 2;  ha = 2;
    P.T = tb + Tm + hm + Tm + ha;
    P.N = round(P.T/P.dt);  P.K = round(P.T/P.Tc);
    t = (0:P.N)'*P.dt;
    dlt = [0.8 0.4 -0.5 0.6];
    [s1, ds1, dds1] = quint((t - tb)/Tm, Tm);
    [s2, ds2, dds2] = quint((t - tb - Tm - hm)/Tm, Tm);
    ref.q   = dlt.*(s1 - s2);
    ref.dq  = dlt.*(ds1 - ds2);
    ref.ddq = dlt.*(dds1 - dds2);
    ref.t = t;
end

function [s, ds, dds] = quint(x, T)
    x = min(max(x, 0), 1);
    s = 10*x.^3 - 15*x.^4 + 6*x.^5;
    ds = (30*x.^2 - 60*x.^3 + 30*x.^4)/T;
    dds = (60*x - 180*x.^2 + 120*x.^3)/T^2;
end

function out = run10(P, ref, policy)
% w8_run 과 같은 계산 (관측, 0.1 s 마다 게인 선택, 0.01 s 제어, 1 ms RK4). 경로만 ref 로 받는다.
    K = P.K;  nC = P.nC;
    d_all = zeros(P.N+1, 4);
    q = ref.q(1,:)';  dq = ref.dq(1,:)';
    E = nan(P.N, 4);  G = nan(ceil(K/P.nA), 5);
    [~, h0] = omx_dyn(q, dq, 1, 0);
    tau_prev = h0;  g = [];  ia = 0;  fail = false;
    tr_sum = zeros(4,1);  dt_sum = 0;  nw = 0;
    for k = 1:K
        i0 = (k-1)*nC + 1;
        qd = ref.q(i0,:)';  dqd = ref.dq(i0,:)';  ddqd = ref.ddq(i0,:)';
        if mod(k-1, P.nA) == 0
            feat = zeros(5,1);  if nw > 0, feat = [tr_sum/nw; dt_sum/nw]; end
            obs = w8_obs(P, q, dq, qd, dqd, tau_prev, feat);
            g = policy(obs);  g = g(:)';  ia = ia + 1;  G(ia,:) = g;
            tr_sum = zeros(4,1);  dt_sum = 0;  nw = 0;
        end
        [tau, tau_r] = w8_ctrl(P, g, q, dq, qd, dqd, ddqd);
        tr_sum = tr_sum + tau_r;  dt_sum = dt_sum + sum(abs(tau - tau_prev));  nw = nw + 1;
        idx = i0 + (1:nC);
        [q, dq, Er] = w8_plant(P, q, dq, tau, d_all(idx-1,:), ref.q(idx,:));
        E(idx-1,:) = Er;  tau_prev = tau;
        if any(~isfinite(q)) || any(abs(Er(:)) > P.fail_err), fail = true; break; end
    end
    out.fail = fail;  out.G = G(1:ia,:);
    out.mae = mean(abs(E(:)), 'omitnan');
end

function y = ternary(c, a, b)
    if c, y = a; else, y = b; end
end
