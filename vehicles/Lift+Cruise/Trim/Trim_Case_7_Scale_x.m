%% Trim_Case_7_Scale_x.m
function fname = Trim_Case_7_Scale_x(SimIn, UH, WH, R, trans_start, trans_end)
% arguments
%     SimIn struct
% end

vehID = SimIn.vehID;

switch vehID
    case {0,-1}
        vehTag = 'GUAM';
    case 1
        vehTag = 'HERO';
    case 2
        vehTag = 'DJIF330';
    otherwise
        vehTag = sprintf('VEH%d', SimIn.vehID);
end


buildScale   = abs(SimIn.ScalingFactor);
pct = round(buildScale * 100);

scriptFullPath = mfilename('fullpath');
[scriptDir,~,~] = fileparts(scriptFullPath);
out_path = scriptDir;

if any(SimIn.vehID == [0 -1]) && abs(buildScale - 1.0) < 1e-9
    fname = sprintf('Trim_%s_XU0_interp.mat', vehTag);
elseif any(SimIn.vehID == [0 -1])          % GUAM with scale != 1
    fname = sprintf('Trim_%s_Scale_%02d_XU0_interp.mat', vehTag, pct);
else                                       % non-scalable vehicles
    fname = sprintf('Trim_%s_XU0_interp.mat', vehTag);
end

out_file = fullfile(out_path, fname);

% if the file already exists, skip the trim work
if isfile(out_file)
  fprintf('Trim file "%s" already exists. Skipping trim generation.\n', fname);
  return;
end

% Build model
% LPC = build_Lift_plus_Cruise(buildScale);
LPC = build_vehicle(SimIn);
LPC.om_p = zeros(1,SimIn.numEngines);

% Set SFunction flag and blending
global POLY
POLY = 0;
blending_method = 2;

% Load simulation units and environment
kts2ft = SimIn.Units.nmile/SimIn.Units.ft/3600;
a = 1125.33;  % Sound speed in ft/s

% Define speed vectors scaled by sqrt(geometric scale)
speedScale = sqrt(buildScale);
UH = UH(:).' * kts2ft;
WH = WH * kts2ft;
R = R;
trans_start = trans_start * kts2ft;
trans_end = trans_end * kts2ft;

% Optimization settings and physical constants
max_evals      = 5000;   max_iter      = 500;
max_evals2     = 11000;  max_iter2     = 1000;
GRAV = SimIn.Environment.Earth.Gravity.g0(3);
RHO  = SimIn.Environment.Atmos.rho0;

d2r = pi/180;

Ns   = SimIn.numSurfaces - 1;
Np   = SimIn.numEngines;
Num_FreeVars  = 5 + Ns + Np;

hasPusher = (mod(Np, 2) == 1) && (Np > 1);
if hasPusher
    N_lift = Np - 1;
else
    N_lift = Np;
end
Npl = int32(N_lift / 2);

% Bounds for strip theory
% th, phi, p, q, r
LB_motion = [-5*d2r, -60*d2r, -2*pi, -2*pi, -2*pi];
UB_motion = [ 15*d2r, 60*d2r,  2*pi,  2*pi,  2*pi];
% flp, ail, elv, rud
LB_surf   = repmat(-30*d2r, 1, Ns);
UB_surf   = repmat( 30*d2r, 1, Ns);
LB_prop   = zeros(1, Np);
UB_prop   = zeros(1, Np);

for ip = 1:Np
    UB_prop(ip) = LPC.Prop{ip}.max_rpm * 2*pi/60;
end

LB = [LB_motion, LB_surf, LB_prop];
UB = [UB_motion, UB_surf, UB_prop];

xoVert = (UB(5+Ns+1 : 5+Ns+N_lift) - LB(5+Ns+1 : 5+Ns+N_lift)) / 2;
if hasPusher
    xoPp = (UB(end) - LB(end)) / 2;
else
    xoPp = [];
end

% Preallocate
XEQ     = nan(numel(UH), Num_FreeVars+3, numel(WH), numel(R));
XEQ_All = XEQ;

% Default quadratic cost weighting matrix Q
Q_default = diag([ones(1, 5+Ns), ones(1, Np)]);

if hasPusher
    if N_lift == 8
        base = [1 0 1 0];
    elseif N_lift == 4
        base = [1 1];
    else
        base = ones(1, Npl);
    end
    gang_lift = [ones(ceil(double(Npl)/2),1); 2*ones(floor(double(Npl)/2),1); ...
                 3*ones(ceil(double(Npl)/2),1); 4*ones(floor(double(Npl)/2),1)];
    if length(gang_lift) < N_lift
        gang_lift = [gang_lift; zeros(N_lift - length(gang_lift), 1)];
    elseif length(gang_lift) > N_lift
        gang_lift = gang_lift(1:N_lift);
    end
    gang_default = [zeros(5+Ns,1); gang_lift; 0];
else
    gang_default = zeros(Num_FreeVars, 1);
end

% Loop through trim points
numPts = numel(UH)*numel(WH)*numel(R);
count = 0;
for ii = 1:numel(R)
    for kk = 1:numel(WH)
        for jj = 1:numel(UH)
            count = count + 1;
            fprintf('Trimming point %d/%d  (UH = %.1f ft/s, WH = %.1f, R = %g)\n', ...
                count, numPts, UH(jj), WH(kk), R(ii));

            if ~hasPusher
                % Pure multirotor / Quadcopter (all rotors remain active across all speeds)
                pitch_est = -min(20*d2r, max(-20*d2r, (UH(jj)/50)^2 * 10*d2r));
                X0      = [pitch_est; 0; 0; 0; 0; zeros(Ns,1); xoVert(:)];
                FreeVar = boolean([1 1 0 0 0, ones(1,Ns), ones(1,Np)]);
                offset  = zeros(Num_FreeVars,1);
                scale   = ([repmat(1/d2r, 1, 5+Ns), ones(1, Np)]' ./ (UB - LB)');
                gang    = gang_default;
                Q       = Q_default;
                x0      = X0(FreeVar);
            else
                % Select trim condition based on UH
                if UH(jj) <= trans_start
                    % Hover case 7
                    X0_hover = [-2*d2r; 0; 0; 0; 0; -25*d2r; zeros(Ns-1,1); xoVert(:); 0.0];
                    FreeVar_hover = boolean([1 1 0 0 0 ones(1,Ns) base base 1]);
                    offset_x0_hover = zeros(Num_FreeVars,1);
                    offset_x0_hover(1) = UH(jj)/trans_start * 6*d2r;
                    offset_x0_hover(6) = (1 - UH(jj)/trans_start) * -25*d2r;
                    offset_x0_hover(Num_FreeVars-Np+1:Num_FreeVars-1) = xoVert(1);
                    scale_hover = ([repmat(1/d2r, 1, 5+Ns), ones(1, Np)]' ./ (UB - LB)');
                    gang_hover  = gang_default;
                    Q_hover = Q_default;
    
                    FreeVar         = FreeVar_hover;
                    offset          = offset_x0_hover;
                    x0              = X0_hover(FreeVar);
                    X0              = X0_hover;
                    scale           = scale_hover;
                    gang            = gang_hover;
                    Q               = Q_hover;
                elseif UH(jj) <= trans_end
                    % Transition case 7
                    X0_trans = [6*d2r; 0; 0; 0; 0; zeros(Ns,1); xoVert(:); xoPp];
                    FreeVar_trans = boolean([1 0 0 0 0 ones(1,Ns) base base 1]);
                    offset_x0_trans = zeros(Num_FreeVars,1);
                    offset_x0_trans(1) = 6*d2r + UH(jj)/trans_end * 1.8*d2r;
                    if UH(jj) > (trans_end - 10*speedScale) % Change by % of vel
                        offset_x0_trans(Num_FreeVars-Np+1:Num_FreeVars-1) = xoVert(1)*(trans_end - UH(jj))*speedScale/10;
                    end
                    scale_trans = ([repmat(1/d2r, 1, 5+Ns), ones(1, Np)]' ./ (UB - LB)');
                    gang_trans = gang_default;
                    Q_trans = Q_default;
    
                    FreeVar             = FreeVar_trans;
                    offset              = offset_x0_trans;
                    x0                  = X0_trans(FreeVar);
                    X0                  = X0_trans;
                    scale               = scale_trans;
                    gang                = gang_trans;
                    Q                   = Q_trans;
                else
                    % Cruise case 7
                    X0_cruise = [8*d2r; 0; 0; 0; 0; zeros(Ns,1); zeros(N_lift,1); xoPp];
                    FreeVar_cruise = boolean([1 1 0 0 0, ones(1,Ns), zeros(1,N_lift), 1]);
                    offset_x0_cruise = zeros(Num_FreeVars,1);
                    scale_cruise = ([repmat(1/d2r, 1, 5+Ns), ones(1, Np)]' ./ (UB - LB)');
                    gang_cruise = zeros(Num_FreeVars,1);
                    Q_cruise = Q_default;
    
                    FreeVar             = FreeVar_cruise;
                    offset              = offset_x0_cruise;
                    x0                  = X0_cruise(FreeVar);
                    X0                  = X0_cruise;
                    scale               = scale_cruise;
                    gang                = gang_cruise;
                    Q                   = Q_cruise;
                end
            end

            % RHB = Rx(x0(2)) * Ry(x0(1));
            % vH  = RHB' * [UH(jj) 0 WH(kk)]';
            vH  = [UH(jj) 0 WH(kk)]';

            TRIM_POINT = [vH(1) vH(3) R]; 

            lb = LB(FreeVar);
            ub = UB(FreeVar);

            opts = optimoptions(@fmincon,'algorithm','interior-point','tolcon', 1e-7, ...
                'Display', 'final', 'SpecifyObjectiveGradient', true, 'SpecifyConstraintGradient', false, ...
                'MaxFunctionEvaluations', max_evals,'CheckGradients', false,...
                'FiniteDifferenceType','central', 'MaxIterations', max_iter, 'StepTolerance', 1e-10);
            opts2 = optimoptions(@fmincon,'algorithm','interior-point','tolcon', 1e-7, ...
                'Display', 'final', 'SpecifyObjectiveGradient', true, 'SpecifyConstraintGradient', false, ...
                'MaxFunctionEvaluations', max_evals2,'CheckGradients', false,...
                'FiniteDifferenceType','central', 'MaxIterations', max_iter2, 'StepTolerance', 1e-10);

            % Run primary fmincon
            [x,fval,exitflag,output] = fmincon(@(x) mycost(x, X0, FreeVar, Q, offset, scale, gang), x0, [],[],[],[], lb, ub, ...
                @(x) nlinCon_helix(x, [TRIM_POINT X0(~FreeVar)'], LPC, GRAV, RHO, Ns, Np, FreeVar, gang, kts2ft, a, blending_method), opts);

            % If needed, run alternate solver
            if exitflag <= 0
                if ~isempty(output.bestfeasible)
                    X02 = X0;
                    X02(FreeVar) = output.bestfeasible.x;
                    [x,fval,exitflag,output] = fmincon(@(x) mycost(x, X02, FreeVar, Q, offset, scale, gang), x0, [],[],[],[], lb, ub, ...
                        @(x) nlinCon_helix(x,[TRIM_POINT X0(~FreeVar)'], LPC, GRAV, RHO, Ns, Np, FreeVar, gang, kts2ft, a, blending_method), opts2);
                    if exitflag <= 0
                        if ~isempty(output.bestfeasible.x)
                            % Just output the best feasible
                            exitflag = 99;
                            x = output.bestfeasible.x;
                        end
                    end
                else
                    [x,fval,exitflag,output] = fmincon(@(x) mycost(x, X0, FreeVar, Q, offset, scale, gang), x0, [],[],[],[], lb, ub, ...
                        @(x) nlinCon_helix(x,[TRIM_POINT X0(~FreeVar)'], LPC, GRAV, RHO, Ns, Np, FreeVar, gang, kts2ft, a, blending_method), opts2);
                    if exitflag <= 0
                        if ~isempty(output.bestfeasible)
                            % Just output the best feasible
                            exitflag = 99;
                            x = output.bestfeasible.x;
                        else
                            disp('***** No feasible solution found...'); 
                        end
                    end
                end
            end

            xeq = X0;
            xeq(FreeVar) = x;

            % Now update the final output vector due to gang_vec as appropriate..
            if any(gang)
                % First find the unique (non-zero gang vector entries)
                uniq_gang = unique(gang);
                uniq_gang = uniq_gang(uniq_gang ~= 0); 
                % Now cycle thru them and substitute the values
                for gang_loop = uniq_gang'
                    g_ind = find(gang==gang_loop);
                    for inner = 1:length(g_ind)
                      xeq(g_ind(inner)) = xeq(g_ind(1));
                    end
                end
            end

            if exitflag > 0
                if exitflag ~= 99 && ~isempty(output.bestfeasible) &&  any(output.bestfeasible.x-x)...
                    && ((fval > output.bestfeasible.fval) && output.bestfeasible.constrviolation <1e-6)
                    xeq_alt = X0;
                    xeq_alt(FreeVar) = output.bestfeasible.x;
                    
                    if any(gang)
                        % First find the unique (non-zero gang vector entries)
                        uniq_gang = unique(gang);
                        uniq_gang = uniq_gang(uniq_gang ~= 0); 
                        % Now cycle thru them and substitute the values
                        for gang_loop = uniq_gang'
                            g_ind = find(gang==gang_loop);
                            for inner = 1:length(g_ind)
                                xeq_alt(g_ind(inner)) = xeq(g_ind(1));
                            end
                        end
                    end

                    XEQ(jj,:,kk,ii) = [ TRIM_POINT xeq' ];
                    
                    % Store all results regardless of convergence status
                    XEQ_All(jj,:,kk,ii) = [ TRIM_POINT xeq_alt' ];
                else % no feasible solution was returned
                    XEQ(jj,:,kk,ii) = [ TRIM_POINT xeq' ];
                    XEQ_All(jj,:,kk,ii) = [ TRIM_POINT xeq' ];
                end
            else % no solution and no best feasible
                XEQ_All(jj,:,kk,ii) = [ TRIM_POINT xeq' ];
            end
        end
    end
end

% Build XU0_interp
numUH = size(XEQ_All, 1);
numWH = size(XEQ_All, 3);

XU0_interp = zeros(12 + Ns + Np, numUH, numWH);

for k = 1:numWH
    XEQ_slice = XEQ_All(:,:,k);
    for i = 1:numUH
      X = XEQ_slice(i,1:8);
      U = XEQ_slice(i,9:end);
    
      ubar = X(1);
      wbar = X(2);
      th   = X(4);
      phi  = X(5);
      psi  = 0;
      p    = X(6);
      q    = X(7);
      r    = X(8);
    
      vbar = [ubar; 0; wbar];
      om   = [p; q; r];
      ab   = [-GRAV*sin(th);
               GRAV*cos(th)*sin(phi);
               GRAV*cos(th)*cos(phi)];
      eta  = [phi; th; psi];
    
      % For initial conditions we need vbar
      % Rot = Rx(phi)*Ry(th);
      % vb = Rot*vbar;
    
      del = U(1:Ns);
      omp = U(Ns+1:Ns+Np);
    
      XU0_interp(:,i,k) = [vbar; om; ab; eta; del(:); omp(:)];
    end
end

if numWH == 1
    XU0_interp = repmat(XU0_interp, 1, 1, 3);
    WH = [WH-1e-6, WH, WH+1e-6];
end

save(out_file, 'XU0_interp', 'R', 'UH', 'WH', '-v7.3');

end
