%% 공식 평가 + 0.4 g 판정 (수업 안내 기준). 배포 평가 파일은 고치지 않음
% 작업 폴더 : evaluation 폴더가 있는 영문 경로. Ctrl_mode 1 PP / 2 Stanley / 3 PID / 4 LQR
clear; clc; addpath(fullfile(pwd,'evaluation'));
if isempty(which('lqr')), addpath(fullfile(pwd,'lqr_shim')); end
Ctrl_mode = 2;
E = pt_evaluate('PathTracking_26_02_261125', Ctrl_mode);
pt_print_eval(E);
a = arrayfun(@(s) s.M.Max_acc_g, E.scen);
for i = 1:numel(a), fprintf(' %-14s 최대 합성 가속도 %.4f g\n', E.scen(i).name, a(i)); end
if max(a) > 0.4, fprintf(' 0.4 g 판정 : FAIL\n'); else, fprintf(' 0.4 g 판정 : PASS\n'); end
