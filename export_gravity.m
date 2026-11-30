%% export_gravity.m  (9차 준비) 8차와 같은 4축 모델의 중력 토크 G(q)를 Python 함수로 내보낸다
% G(q) = GL(q) + mp*Gp(q).  GL = link2~link5 의 중력 토크, Gp = end_effector_link 원점에 1 kg 을 달았을 때의 중력 토크.
% 결과: w9_ubuntu/omx_gravity.py,  검증용 값: w9_ubuntu/gravity_check.txt (gravityTorque 와 비교)
% 실행: 프로젝트 폴더에서 MATLAB R2024b
root = fileparts(fileparts(mfilename('fullpath')));  cd(root);  addpath(root);
robot = omx_load_robot();
q = sym('q', [4 1], 'real');  g = robot.Gravity(:);
chain = {'link1','link2','link3','link4','link5','end_effector_link'};
T = sym(eye(4));  Tw = cell(1,5);  jIdx = 0;
for b = 1:numel(chain)
    J = getBody(robot, chain{b}).Joint;
    Tj = sym(J.JointToParentTransform);
    if strcmp(J.Type, 'revolute')
        jIdx = jIdx + 1;  ax = sym(J.JointAxis(:) / norm(J.JointAxis));
        K = [0 -ax(3) ax(2); ax(3) 0 -ax(1); -ax(2) ax(1) 0];
        Rz = eye(3) + sin(q(jIdx))*K + (1 - cos(q(jIdx)))*(K*K);
        Tq = [Rz sym(zeros(3,1)); 0 0 0 1];
    else
        Tq = sym(eye(4));
    end
    T = T * Tj * Tq * sym(J.ChildToJointTransform);
    if b >= 2, Tw{b-1} = T; end
end
names = {'link2','link3','link4','link5'};
GL = sym(zeros(4,1));
for i = 1:4
    B = getBody(robot, names{i});
    pc = Tw{i}(1:3,4) + Tw{i}(1:3,1:3)*sym(B.CenterOfMass(:));
    GL = GL + jacobian(-B.Mass*(g.'*pc), q).';
end
pe = Tw{5}(1:3,4);
Gp = jacobian(-(g.'*pe), q).';
GL = simplify(GL);  Gp = simplify(Gp);

% Python 코드로 변환
toPy = @(e) regexprep(regexprep(char(vpa(e, 10)), '\<q(\d)\>', 'q[${num2str(str2double($1)-1)}]'), '\^', '**');
fid = fopen(fullfile('w9_ubuntu','omx_gravity.py'), 'w', 'n', 'UTF-8');
fprintf(fid, '"""OpenMANIPULATOR-X 중력 토크 G(q) [N*m] (export_gravity.m 이 8차와 같은 URDF 모델로 만든 파일, 직접 고치지 말 것).\n\n');
fprintf(fid, 'q: 관절각 4개 [rad] (joint1~joint4, ROS /joint_states 와 같은 순서·부호여야 함 -> 9차에서 확인)\n');
fprintf(fid, 'payload_kg: 집게 끝(end_effector_link)에 단 물체 질량 [kg]\n');
fprintf(fid, '집게 손가락 링크(gripper_left/right_link) 질량은 5~8차 모델처럼 빠져 있다.\n"""\n');
fprintf(fid, 'from math import sin, cos\n\n\ndef gravity_torque(q, payload_kg=0.0):\n');
for i = 1:4
    fprintf(fid, '    gl%d = %s\n', i, strrep(strrep(toPy(GL(i)), 'sin(', 'sin('), 'cos(', 'cos('));
    fprintf(fid, '    gp%d = %s\n', i, toPy(Gp(i)));
end
fprintf(fid, '    return [gl1 + payload_kg*gp1, gl2 + payload_kg*gp2, gl3 + payload_kg*gp3, gl4 + payload_kg*gp4]\n');
fclose(fid);

% 검증값: 무작위 자세 5개에서 gravityTorque (0 g, 200 g)
rng(1);  Q = (rand(4,5) - 0.5) * 2;
rob2 = omx_load_robot();  ee = getBody(rob2, 'end_effector_link');  ee.Mass = ee.Mass + 0.2;
fid = fopen(fullfile('w9_ubuntu','gravity_check.txt'), 'w');
for k = 1:5
    fprintf(fid, '%s | %s | %s\n', mat2str(Q(:,k)', 10), mat2str(gravityTorque(robot, Q(:,k))', 10), mat2str(gravityTorque(rob2, Q(:,k))', 10));
end
fclose(fid);
disp('done');
