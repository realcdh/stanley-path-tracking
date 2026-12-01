function delta_f = Stanley(path_local, e_y, e_yaw, vx, vy, yawrate, curv, Ts)
%#codegen
% =========================================================================
%  Stanley 경로 추종 제어기  (PBL 제출 양식)
%  제출 파일명 : Stanley_학번.m   (예: Stanley_20261234.m)
%
%  [작성 규칙]
%   1. "학생 수정 영역" 과 "보조 함수 영역" 안에서만 수정 (그 밖의 줄은 수정 금지)
%   2. 튜닝 파라미터는 수정 영역 안에 선언하고 이 파일 안에서만 사용
%      (init_param.m, workspace 변수, 다른 .m 파일 사용 금지)
%   3. 보조 함수가 필요하면 "보조 함수 영역" 에 local function 으로 작성
%   4. 출력 delta_f 는 반드시 계산할 것
%
%  [입력]
%   path_local : 2x100 국지 경로 [x; y] [m] (차체 좌표, 무게중심 원점, x 전방, y 좌측, 빈칸은 NaN)
%   e_y        : 횡방향 오차 [m]   (> 0 : 차량이 경로 좌측)
%   e_yaw      : 헤딩 오차 [rad]   (> 0 : 차량이 경로보다 좌측을 향함)
%   vx, vy     : 종/횡방향 속도 [m/s]
%   yawrate    : 요레이트 [rad/s]  (> 0 : 좌회전)
%   curv       : 최근접점 경로 곡률 [1/m] (> 0 : 좌회전 경로)
%   Ts         : 샘플링 시간 [s]
%  [출력]
%   delta_f    : 전륜 조향각 명령 [rad] (> 0 : 좌조향)
% =========================================================================

    % ----- 차량 제원 (nominal, 수정 금지) -----
    L   = 2.7;      % 휠베이스 [m]
    lf  = 1.08;     % 무게중심 ~ 전륜축 [m]
    lr  = 1.62;     % 무게중심 ~ 후륜축 [m]
    m   = 1573;     % 질량 [kg]
    Iz  = 2873;     % 요 관성 모멘트 [kg m^2]
    Caf = 8.0e4;    % 전륜 타이어 1개 코너링 강성 [N/rad]
    Car = 8.0e4;    % 후륜 타이어 1개 코너링 강성 [N/rad]

    %% ======================== 학생 수정 영역 시작 ========================
    % 개선 Stanley = 전륜축 Stanley + 정상상태(슬립·언더스티어) 보상 + 조향 지연 preview + 요레이트 감쇠
    %   delta = C_ss*delta_ss(kp) - (psi_e - psi_ss(kp)) - atan(k*(e_fa - e_ss(kp))/(vx + eps)) - k_r*(r - vx*kp)
    %   kp : T_d 초 앞의 경로 곡률 (path_local 의 접선각 차이로 계산)

    % ----- 튜닝 파라미터 -----
    k     = 2.5;                        % 횡방향 오차 게인 [1/s]
    eps_v = 1.0;                        % 저속 발산 방지용 속도 보정 [m/s]
    T_d   = 0.11;                       % preview 시간 [s] (조향 1차 지연 0.1 s + 이산 지연)
    T_w   = 0.10;                       % 곡률을 평균할 구간 [s]
    k_r   = 0.10;                       % 요레이트 감쇠 게인 [s]
    C_ss  = 1.0;                        % 정상상태 보상 비율 (0 : 끔, 1 : 전부)

    valid = ~isnan(path_local(1,:));
    n  = sum(valid);
    xc = path_local(1, :);              % 무게중심 원점 국지 경로 (앞 n 개만 유효)
    yc = path_local(2, :);
    xf = xc - lf;                       % 전륜축 원점

    % ----- 1) 전륜축 최근접점 오차 (Baseline 과 같은 계산) -----
    [i, t] = nearSeg(xf, yc, n);
    xp  = xf(i) + t*(xf(i+1) - xf(i));
    yp  = yc(i) + t*(yc(i+1) - yc(i));
    th  = tangentAt(xf, yc, n, i + t);
    e_fa  = sin(th)*xp - cos(th)*yp;    % cross-track error [m] (> 0 : 전륜축이 경로 좌측)
    psi_e = -th;                        % 헤딩 오차 [rad]

    % ----- 2) T_d 초 앞의 경로 곡률 : 구간 양 끝 접선각 차이 / 구간 길이 -----
    ds = 0.5;                           % 경로점 간격 [m]
    [j, u] = nearSeg(xc, yc, n);
    s  = j + u + vx*T_d/ds;             % 무게중심 최근접점에서 T_d 초 앞 (점 번호 단위)
    w  = max(vx*T_w/ds, 2);
    kp = (tangentAt(xc, yc, n, s + w/2) - tangentAt(xc, yc, n, s - w/2)) / (w*ds);

    % ----- 3) 무게중심이 경로 위에 있을 때의 정상상태 (2DOF 선형 자전거 모델) -----
    Kus    = m/L*(lr/(2*Caf) - lf/(2*Car));              % 언더스티어 계수 [rad/(m/s^2)]
    b_ss   = lr - m*lf*vx^2/(L*2*Car) - vx*Ts/2;         % 슬립각/곡률 (마지막 항 : 이산 적분 반 스텝)
    del_ss = (L + Kus*vx^2)*kp;                          % 필요 조향각
    psi_ss = -(b_ss + lf)*kp;                            % 이때 전륜 최근접점 기준 헤딩 오차
    e_ss   = -(lf*b_ss + lf^2/2)*kp;                     % 이때 전륜축 횡방향 오차

    % ----- 4) 제어 법칙 : 정상상태에서 벗어난 양만 Stanley 로 되먹임 -----
    delta_f = C_ss*del_ss - (psi_e - C_ss*psi_ss) ...
              - atan(k*(e_fa - C_ss*e_ss) / (vx + eps_v)) ...
              - k_r*(yawrate - vx*kp);

    %% ======================== 학생 수정 영역 끝 ==========================
end

%% ======================== 보조 함수 영역 시작 ========================
% 필요한 local function 을 이 아래에 작성

function [i, t] = nearSeg(x, y, n)
% 원점에서 가장 가까운 경로 구간 [i, i+1] 과 수선의 발 비율 t
    best = inf;  i = 2;
    for q = 1:n
        d = x(q)^2 + y(q)^2;
        if d < best, best = d;  i = q; end
    end
    i = min(max(i, 2), n - 2);
    if footRatio(x, y, i) < 0 && i > 2  % 수선의 발이 앞 구간에 있으면 한 구간 뒤로
        i = i - 1;
    end
    t = min(max(footRatio(x, y, i), 0), 1);
end

function t = footRatio(x, y, i)
    dx = x(i+1) - x(i);  dy = y(i+1) - y(i);
    t  = -(x(i)*dx + y(i)*dy) / max(dx^2 + dy^2, 1e-9);
end

function th = tangentAt(x, y, n, p)
% 실수 점 번호 p 에서의 경로 접선각 (중앙 차분 접선각을 보간)
    p = min(max(p, 2), n - 1.001);
    i = floor(p);
    a = atan2(y(i+1) - y(i-1), x(i+1) - x(i-1));
    b = atan2(y(i+2) - y(i),   x(i+2) - x(i));
    th = a + (p - i)*(b - a);
end

%% ======================== 보조 함수 영역 끝 ==========================
