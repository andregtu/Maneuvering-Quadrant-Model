%% MANEUVERING QUADRANT MODEL (2026)
% 
% Tufte, A. G. Maneuvering Model with Inflow Effects for Azimuth
% Thruster Propulsion--Trials (2026). Modeling, Identification and Control.
% 
% Equivalent Fossen's marine craft model due to azimuth propulsion:
% eta_dot = R(psi)*nu 
% M*nu_dot + C_eq(alpha, nu)*nu + D_eq(alpha, u, nu)*nu = B(alpha)*u
%
% Actuator dynamics:
% T_E*u_dot + u = u_c
% alpha_dot = Delta_alpha * sgn(alpha_c - alpha)
%
% Input thrust (i = 1,...,M):
% u_i = (1-t_i) |n_i|n_i
% B(alpha) = T(alpha) K
% K = rho * diag(K_T0i * D_i^4, ... , K_T0M * D_M^4)
% D_loss = - sum_i sqrt(1-t_i) * T_|n|ua * t_i(alpha_i) * t_i(alpha_i)^T *
% sqrt(|u_i|)*(1-w_i)
%
% Appendage forces:
% C_az = -sum_i 0.5 * rho * A * C_L(alpha_e) * U * T_li^T * S_3 * T_li
% D_az = sum_i 0.5 * rho * A * C_D(alpha_e) * U * H_li
%
% Matrices:
% M = M_RB + M_A
% C_eq = C + C_az
% D_eq = D + D_az + D_loss
%
% Quadrants
%       |  n_i  |  ua_i |  thrust deduction t_i |  inflow number w_i
% -----------------------------------------------------------------------
% 1st   |   >0  |   >0  |    tractor (puller)   |    pusher
% 2nd   |   <0  |   >0  |    pusher             |    pusher
% 3rd   |   <0  |   <0  |    pusher             |    tracotr (puller)
% 4th   |   >0  |   <0  |    tractor (puller)   |    tractor (puller)
%
%
% Details of the modeling equations can be found in:
% Tufte, A. G. Maneuvering Model with Inflow Effects for Azimuth
% Thruster Propulsion--Trials (2026). Modeling, Identification and Control
%
% HOW TO RUN:
%
% (1) Define your MODEL parameters according to template below.
% (2) Load the parameters into the MARINE CRAFT structure.
% (3) Choose SIMULATION settings and necessary adjustments.
%
%% MODEL CRAFT milliAmpere1

% HYDRODYNAMICS
milliAmpere1.m        = 1800;
milliAmpere1.I_z      = 4860;
milliAmpere1.X_u      = -140;
milliAmpere1.Y_v      = -330;
milliAmpere1.Y_r      = 0;
milliAmpere1.N_r      = -980;
milliAmpere1.N_v      = 0;
milliAmpere1.a1       = 3.0;
milliAmpere1.a2       = 1.2;
milliAmpere1.a3       = 0.95;
milliAmpere1.X_uu     = -130;
milliAmpere1.Y_vv     = -370;
milliAmpere1.N_rr     = -1060;
milliAmpere1.X_udot   = -2200;
milliAmpere1.Y_vdot   = -1250;
milliAmpere1.N_rdot   = -3500;

% PROPULSION
milliAmpere1.Lx = [1.8, 1.8, -1.8, -1.8];
milliAmpere1.Ly = [-0.8, 0.8, 0.8, -0.8];
milliAmpere1.Diameter = 0.30*ones(1,4);
milliAmpere1.KT0 = 0.222*ones(1,4);
milliAmpere1.Delta_KT = -0.40*ones(1,4);
milliAmpere1.thrustDeduction_Push = 0.295*ones(1,4);
milliAmpere1.thrustDeduction_Pull = 0*ones(1,4);
milliAmpere1.inflowFraction_Push = 0.40*ones(1,4);
milliAmpere1.inflowFraction_Pull = 0*ones(1,4);
milliAmpere1.motorTimeConstants = [0.2, 0.2, 0.2, 0.2];
milliAmpere1.motorTimeDelay = [0.3, 0.3, 0.3, 0.3];
milliAmpere1.rpsLowerLimit = [-15.0, -15.0, -15.0, -15.0];
milliAmpere1.rpsUpperLimit = [15.0, 15.0, 15.0, 15.0];
milliAmpere1.azimuthAngleLowerLimitDeg = [90.0, -180.0, -90.0, 0.0];
milliAmpere1.azimuthAngleUpperLimitDeg = [180.0, -90.0, 0.0, 90.0];
milliAmpere1.azimuthAngleLowerLimitDeg = [90.0, 165.0, -90.0, -15.0];
milliAmpere1.azimuthAngleUpperLimitDeg = [195.0, 270.0, 15.0, 90.0];
milliAmpere1.azimuthAngleRateDegPerS = [30.0, 30.0, 30.0, 30.0];
milliAmpere1.CLa = [2.1, 2.1, 2.1, 2.1];
milliAmpere1.CDa = [3.5, 3.5, 3.5, 3.5];
milliAmpere1.appendageArea = pi/4 * milliAmpere1.Diameter.^2;

%% MODEL CRAFT milliAmpere2 
% Estimate based on hydrodynamic scaling

% HYDRODYNAMICS
milliAmpere2.m        = 6000;
milliAmpere2.I_z      = 43500;
milliAmpere2.X_u      = -500;
milliAmpere2.Y_v      = -820;
milliAmpere2.Y_r      = 0;
milliAmpere2.N_r      = -3200;
milliAmpere2.N_v      = 0;
milliAmpere2.a1       = 3.0;
milliAmpere2.a2       = 1.2;
milliAmpere2.a3       = 1.0;
milliAmpere2.X_uu     = -600;
milliAmpere2.Y_vv     = -1000;
milliAmpere2.N_rr     = -2650;
milliAmpere2.X_udot   = -700;
milliAmpere2.Y_vdot   = -5400;
milliAmpere2.N_rdot   = -40000;
milliAmpere2.Y_rdot   = 0;
milliAmpere2.N_vdot   = 0;

% PROPULSION (four azimuth thrusters)
milliAmpere2.Lx = [3.0, 3.0, -3.0, -3.0];
milliAmpere2.Ly = [-0.8, 0.8, 0.8, -0.8];
milliAmpere2.Lz = [0.5, 0.5, 0.5, 0.5];
milliAmpere2.Diameter = [0.40, 0.40, 0.40, 0.40];
milliAmpere2.KT0 = [0.340, 0.340, 0.340, 0.340];
milliAmpere2.Delta_KT = [-0.40, -0.40, -0.40, -0.40]; % CHECK THIS
milliAmpere2.thrustDeduction_Push = [0.30, 0.30, 0.30, 0.30];
milliAmpere2.thrustDeduction_Pull = [0, 0, 0, 0];
milliAmpere2.inflowFraction_Push = [0.40, 0.40, 0.40, 0.40];
milliAmpere2.inflowFraction_Pull = [0, 0, 0, 0];
milliAmpere2.motorTimeConstants = [0.2, 0.2, 0.2, 0.2];
milliAmpere2.motorTimeDelay = [0.3, 0.3, 0.3, 0.3];

% Motor speed limits (provisional)
milliAmpere2.rpsLowerLimit = [-15, -15, -15, -15];
milliAmpere2.rpsUpperLimit = [15, 15, 15, 15];
milliAmpere2.azimuthAngleLowerLimitDeg = [90, 165, -90, -15];
milliAmpere2.azimuthAngleUpperLimitDeg = [195, 270, 15, 90];
milliAmpere2.azimuthAngleRateDegPerS = [30, 30, 30, 30];
milliAmpere2.CLa = [0, 0, 0, 0];
milliAmpere2.CDa = [2, 2, 2, 2];
milliAmpere2.propellerPitch = [0.33, 0.33, 0.33, 0.33];
milliAmpere2.numBlades = [3, 3, 3, 3];
milliAmpere2.bladeAreaRatio = [0.58, 0.58, 0.58, 0.58];

% Reference area (assumed propeller disk area)
milliAmpere2.appendageArea = pi/4 * milliAmpere2.Diameter.^2;

%% MODEL CRAFT Otter (legacy MSS)
% Two FIXED-direction propellers (no azimuth steering).
% Ignore cross-flow

% HYDRODYNAMICS
otter.m        = 80; % 55 kg hull + 25 kg default payload
otter.L        = 2.0;
otter.I_z      = 17;
otter.X_u      = -20;
otter.Y_v      = -325;
otter.Y_r      = 0;
otter.N_r      = -40;
otter.N_v      = 0;
otter.a1       = 3.0;
otter.a2       = 0;
otter.a3       = 0;
otter.X_uu     = -25;
otter.Y_vv     = 0; % Excludes separate crossFlowDrag contribution
otter.N_rr     = -400;
otter.X_udot   = -10;
otter.Y_vdot   = -85;
otter.N_rdot   = -25;
otter.Y_rdot   = 0;
otter.N_vdot   = 0;

% PROPULSION: two fixed propellers, +x thrust directions
otter.Lx = [-1.0, -1.0];
otter.Ly = [-0.395, 0.395];
otter.Diameter = [0.20, 0.20];
otter.KT0 = [0.267, 0.267];
otter.Delta_KT = [0, 0];
otter.thrustDeduction_Push = [0.3, 0.3];
otter.thrustDeduction_Pull = [0, 0];
otter.inflowFraction_Push = [0, 0];
otter.inflowFraction_Pull = [0, 0];
otter.motorTimeConstants = [0.1, 0.1];
otter.motorTimeDelay = [0, 0];
otter.rpsLowerLimit = [-16.5, -16.5];
otter.rpsUpperLimit = [16.2, 16.2];
otter.azimuthAngleLowerLimitDeg = [0, 0];
otter.azimuthAngleUpperLimitDeg = [0, 0];
otter.azimuthAngleRateDegPerS = [0, 0];
otter.CLa = [0, 0];
otter.CDa = [0, 0];
otter.appendageArea = [0, 0];

%% MARINE CRAFT PARAMETERS

craft = milliAmpere1; % / milliAmpere2 / otter;

rho = 1025;
K = rho * diag(craft.KT0 .* craft.Diameter.^4);
T_nua = (rho * craft.Diameter.^3 .* craft.Delta_KT).';
T_E = diag(craft.motorTimeConstants);
Delta_alpha = deg2rad(craft.azimuthAngleRateDegPerS(:));

Mass = [craft.m-craft.X_udot, 0, 0;
        0, craft.m-craft.Y_vdot, 0;
        0, 0, craft.I_z-craft.N_rdot];
D_lin = -[craft.X_u, 0, 0;
          0, craft.Y_v, craft.Y_r;
          0, craft.N_v, craft.N_r];
A = diag([craft.a1, craft.a2, craft.a3]);
D_p = @(nu) D_lin*diag(exp(-A*abs(nu)));
D_quadr = -[craft.X_uu, 0, 0;
            0, craft.Y_vv, 0;
            0, 0, craft.N_rr];
D_v = @(nu) D_quadr*diag(abs(nu));
C = @(nu) [0, 0, (craft.Y_vdot-craft.m)*nu(2);
           0, 0, (craft.m - craft.X_udot)*nu(1);
           (craft.m-craft.Y_vdot)*nu(2), (craft.X_udot-craft.m)*nu(1), 0];
L1 = [1, 0, 0]; L2 = [1, 0, 0; 0, 1, 0];
Ones = ones(1, size(craft.KT0,2));
R = @(t) [cos(t), -sin(t), 0; sin(t), cos(t), 0; 0, 0, 1];
T_l = @(lx,ly) [1, 0, -ly; 0, 1, lx; 0, 0, 1];
T_alpha = @(alpha) [cos(alpha(:)).'; sin(alpha(:)).';
    craft.Lx(:).'.*sin(alpha(:)).' - craft.Ly(:)'.*cos(alpha(:)).'];
Up = @(alpha, nu) T_alpha(alpha).' * nu;

% FOUR QUADRANT scheduling of thrust deduction t and inflow number w:
thrustDeduction = @(rps) craft.thrustDeduction_Push(:) .* (rps(:) < 0) + ...
    craft.thrustDeduction_Pull(:) .* (rps(:) >= 0);
inflowFraction = @(axial_vel) craft.inflowFraction_Pull(:) .* (axial_vel(:) < 0) + ...
    craft.inflowFraction_Push(:) .* (axial_vel(:) >= 0);

% Thrust deduction
D_loss = @(alpha, u, nu) -T_alpha(alpha) * diag( ...
    sqrt(1 - thrustDeduction(u)) .* T_nua .* ...
    (1 - inflowFraction(Up(alpha, nu))) .* ...
    sqrt(abs(u(:))) ) * T_alpha(alpha).';

% Appendage forces:
C_az = @(alpha, nu) appendageLiftMatrix(alpha, nu, craft, rho);
D_az = @(alpha, u, nu) appendageDragMatrix(alpha, nu, craft, rho);

%% SIMULATION

simulation.time_init = 0.0;
simulation.time_step = 0.1;
simulation.time_final = 20;

dt = simulation.time_step;
simulation.Time = simulation.time_init:dt:simulation.time_final;

N = numel(simulation.Time);
M = numel(craft.KT0);

simulation.eta = zeros(3,N);
simulation.nu = zeros(3,N);
simulation.u = zeros(M,N);
simulation.alpha = zeros(M,N);

% INITIAL VALUES
simulation.eta_initial = [0; 0; 0];
simulation.nu_initial = [0; 0; 0];
% simulation.nu_initial = [1.94; 0; 0]; % SURGE
% simulation.nu_initial = [0; 1.39; 0]; % SWAY
% simulation.nu_initial = [0; 0; 0.37]; % YAW
simulation.u_initial = [0; 0; 0; 0];
% simulation.u_initial = [-158.625; -158.625; 225; 225]; % SURGE
% simulation.u_initial = [-158.625; 225; 225; -158.625]; % SWAY
% simulation.u_initial = [225; -158.625; 225; -158.625]; % YAW
% simulation.alpha_initial = deg2rad([180; -180; -0; 0]); % TRANSIT
% simulation.alpha_initial = deg2rad([90; -90; -90; 90]); % TRANSVERSAL
simulation.alpha_initial = deg2rad([135; -135; -45; 45]); % DEFAULT
simulation.eta(:,1) = simulation.eta_initial;
simulation.nu(:,1) = simulation.nu_initial;
simulation.u(:,1) = simulation.u_initial;
simulation.alpha(:,1) = simulation.alpha_initial;

% Example constant commands
u_c = [-100; -100; 100; 100];

alpha_c = deg2rad([180; -180; -0; 0]);

% Environmental and current disturbances, in BODY
w = zeros(3,1);
nu_c = zeros(3,1);

%% FORWARD EULER INTEGRATION
for k = 1:N-1
    
    % Current states
    eta_k = simulation.eta(:,k);
    nu_k = simulation.nu(:,k);
    u_k = simulation.u(:,k);
    alpha_k = simulation.alpha(:,k);

    % Relative vessel velocity
    nu_r = nu_k - nu_c;

    % ACTUATOR DYNAMICS
    u_dot = T_E \ (u_c - u_k);

    % Shortest angular difference
    alpha_error = atan2( ...
        sin(alpha_c - alpha_k), ...
        cos(alpha_c - alpha_k));

    % Constant-rate azimuth dynamics
    alpha_dot = Delta_alpha .* sign(alpha_error);

    % Prevent overshoot of azimuth command during one time step
    alpha_step = alpha_dot * dt;

    idx = abs(alpha_step) > abs(alpha_error);
    alpha_step(idx) = alpha_error(idx);

    % PROPULSION
    B = T_alpha(alpha_k) * K;
    tau = B * u_k;

    % HYDRODYNAMICS
    D_hull = D_p(nu_r) + D_v(nu_r);

    % Inflow-induced propulsion damping
    Dl = D_loss(alpha_k, u_k, nu_r);

    % Appendage terms
    Caz = C_az(alpha_k, nu_r);
    Daz = D_az(alpha_k, u_k, nu_r);

    Ceq = C(nu_r) + Caz;
    Deq = D_hull + Daz + Dl;

    % EQUATIONS OF MOTION
    eta_dot = R(eta_k(3)) * nu_k;

    nu_dot = Mass \ ( ...
        tau + w ...
        - Ceq * nu_r ...
        - Deq * nu_r );

    % FORWARD EULER

    simulation.eta(:,k+1) = eta_k + dt * eta_dot;
    simulation.nu(:,k+1) = nu_k + dt * nu_dot;
    simulation.u(:,k+1) = u_k + dt * u_dot;
    simulation.alpha(:,k+1) = alpha_k + alpha_step;
end

%% EXAMPLE, POSITION PLOT

% Position
figure(1);
plot(simulation.eta(2,:), simulation.eta(1,:), 'LineWidth', 1.5);
axis equal;
grid on;
xlabel('East [m]');
ylabel('North [m]');
title('Vessel trajectory');

%% EXAMPLE, ACTUATOR INPUT PLOT
figure(2); clf;

tiledlayout(M, 1);
for i = 1:M
    nexttile;
    plot(simulation.Time, simulation.u(i,:), ...
        'LineWidth', 1.5);
    hold on;

    yline(u_c(i), '--', 'LineWidth', 1.5);

    grid on;
    xlabel('Time [s]');
    ylabel(sprintf('$u_{%d}^{}$', i), 'Interpreter', 'latex', 'FontSize', 15);
    title(sprintf('Thruster %d', i), 'Interpreter', 'latex', 'FontSize', 12);

    legend('Actual', 'Desired', 'Location', 'best');
end

sgtitle('Effective actuator input');

%% EXAMPLE, AZIMUTH ANGLES PLOT

wrapToSector = @(angleDeg, lowerDeg, upperDeg) ...
    angleDeg + 360 * round( ...
    (min(max(angleDeg, lowerDeg), upperDeg) - angleDeg) / 360 );

figure(3);
clf;

alpha_deg = rad2deg(simulation.alpha);
alpha_c_deg = rad2deg(alpha_c);

alpha_lower = craft.azimuthAngleLowerLimitDeg(:);
alpha_upper = craft.azimuthAngleUpperLimitDeg(:);

tiledlayout(M, 1);

for i = 1:M

    % Wrap actual angles to the representation closest to the sector
    alpha_plot = alpha_deg(i,:);

    for k = 1:numel(alpha_plot)

        candidates = alpha_plot(k) + 360*(-2:2);

        inside = candidates >= alpha_lower(i) & ...
                 candidates <= alpha_upper(i);

        if any(inside)
            alpha_plot(k) = candidates(find(inside,1,'first'));
        else
            sector_center = 0.5 * ...
                (alpha_lower(i) + alpha_upper(i));

            [~,idx] = min(abs(candidates - sector_center));
            alpha_plot(k) = candidates(idx);
        end
    end

    % Wrap desired angle in the same manner
    candidates = alpha_c_deg(i) + 360*(-2:2);

    inside = candidates >= alpha_lower(i) & ...
             candidates <= alpha_upper(i);

    if any(inside)
        alpha_c_plot = candidates(find(inside,1,'first'));
    else
        sector_center = 0.5 * ...
            (alpha_lower(i) + alpha_upper(i));

        [~,idx] = min(abs(candidates - sector_center));
        alpha_c_plot = candidates(idx);
    end

    nexttile;

    plot(simulation.Time, alpha_plot, ...
        'LineWidth', 1.5);
    hold on;

    yline(alpha_c_plot, '--', ...
        'LineWidth', 1.5);

    grid on;
    xlabel('Time [s]');
    ylabel('\alpha_i [deg]');
    title(sprintf('Thruster %d', i));

    ylim([alpha_lower(i)-10, alpha_upper(i)+10]);

    legend('Actual', 'Desired', ...
        'Location', 'best');
end

sgtitle('Azimuth angles');

%% LOCAL FUNCTIONS for APPENDAGE forces

function Caz = appendageLiftMatrix(alpha, nu, craft, rho)
% Computes the skew-symmetric appendage lift matrix
%
%   C_az(alpha,nu)
%
% such that the generalized lift force is
%
%   tau_L = -C_az(alpha,nu)*nu
%
% using
%
%   C_L(alpha_e) = C_La*sin(2*alpha_e).
%

    M = numel(alpha);

    Caz = zeros(3,3);

    L2 = [1 0 0;
          0 1 0];

    e1 = [1 0 0];
    e2 = [0 1 0];

    S3 = [ 0  1  0;
          -1  0  0;
           0  0  0];

    for i = 1:M

        % Translation from BODY origin to appendage position
        Tl = [1 0 -craft.Ly(i);
              0 1  craft.Lx(i);
              0 0  1];

        % BODY-to-APPENDAGE rotation
        Ralpha = [cos(alpha(i)) -sin(alpha(i)) 0;
                  sin(alpha(i))  cos(alpha(i)) 0;
                  0              0             1];

        % Local APPENDAGE-frame velocity components
        up = e1 * Ralpha.' * Tl * nu;
        vp = e2 * Ralpha.' * Tl * nu;

        % Local translational speed
        Hl = Tl.' * L2.' * L2 * Tl;
        U2 = nu.' * Hl * nu;

        if U2 > eps

            U = sqrt(U2);

            % Reduced-order lift coefficient contribution:
            %
            % 0.5*rho*A*C_L*U
            % = rho*A*C_La*(up*vp/U)

            cL = rho*craft.appendageArea(i)*craft.CLa(i) * up * vp / U;

            Caz = Caz - cL * Tl.' * S3 * Tl;

        end
    end
end


function Daz = appendageDragMatrix(alpha, nu, craft, rho)
% Computes the symmetric positive-semidefinite appendage
% drag matrix
%
%   D_az(alpha,nu)
%
% such that the generalized drag force is
%
%   tau_D = -D_az(alpha,nu)*nu
%
% using
%
%   C_D(alpha_e) = CDa*sin(alpha_e)^2.
%

    M = numel(alpha);

    Daz = zeros(3,3);

    L2 = [1 0 0;
          0 1 0];

    e2 = [0 1 0];

    for i = 1:M

        % Translation from BODY origin to appendage position
        Tl = [1 0 -craft.Ly(i);
              0 1  craft.Lx(i);
              0 0  1];

        % BODY-to-APPENDAGE rotation
        Ralpha = [cos(alpha(i)) -sin(alpha(i)) 0;
                  sin(alpha(i))  cos(alpha(i)) 0;
                  0              0             1];

        % Local transverse APPENDAGE-frame velocity
        vp = e2 * Ralpha.' * Tl * nu;

        % H_l = T_l^T L_2^T L_2 T_l
        Hl = Tl.' * L2.' * L2 * Tl;

        % U^2 = nu^T H_l nu
        U2 = nu.' * Hl * nu;

        if U2 > eps

            U = sqrt(U2);
            % Reduced-order drag coefficient contribution:
            %
            % 0.5*rho*A*C_D*U
            % = 0.5*rho*A*C_Da*vp^2/U

            dD = 0.5 * rho * craft.appendageArea(i) * ...
                 craft.CDa(i) * vp^2 / U;

            Daz = Daz + dD * Hl;
        end
    end
end