function [Model]=LpC_model_parameters(SimIn)
% Select vehicle model based on SimIn.vehID
if any(SimIn.vehID == [0 -1])
    vehModel = 'GUAM';
elseif SimIn.vehID == 1
    vehModel = 'HERO';
elseif SimIn.vehID == 2
    vehModel = 'DJIF330';
% elseif SimIn.vehID == 3
%     vehModel = 'SKYWALKER';
else
    error('Unknown vehID: %d', SimIn.vehID);
end

if strcmp(vehModel,'GUAM')
    % Lift + Cruise NASA model
    % LpC_model_parameters - model parameters for the Lift+Cruise aircraft
    %
    % INPUTS:
    %   SimIn
    %
    % OUTPUTS:
    %   Model - model parameters for the polynomial model
    % Modifications:
    % 3-22-2023 MJA: Updated file to use SACD Lift+Cruise reference
    % configuration (publicly releaseable configuration data)
    % Lift+Cruise configuration information is from:
    % https://sacd.larc.nasa.gov/uam-refs/
    % See Lift+Cruise configuration, NDARC model files for Turbo-electric variant
    % Ref. [1} list-cruiseTE6.list
    % Ref. [2] lift-cruiseTE6.xlsv
    Model.mass= 181.789249; % Computed using build_Lift_plus_Cruise
    % Model.mass= 164.057876; % total vehicle mass [slug], see Ref. [2]
    % total vehicle moment of inertia tensor [slug-ft^2]
    Model.I = diag([13051.74318, 16660.75897, 24735.13582]);  % Computed using build_Lift_plus_Cruise
    % Model.I = diag([9954.76683, 9524.15468, 17986.287957]); % Ixx, Iyy, Izz see Ref. [2]
    % Ixy = 4.759894, Ixz=1072.91327, Iyz=2.886055 see RE[2]
    Model.cm_b = [-13.841959237973750, -0.000000144320024, -4.603304281304035]; % Computed using build_Lift_plus_Cruise
    %Model.cm_b=[-12.265719, 0.005163, -5.930782]; % vehicle CG location (+fwd, +right, +down) [ft] see Ref. [2]
    % reference area [ft^2], Ref. [2]
    Model.S= 186.0; % see Ref. [1]
    % mean aerodynamic chord [ft], see Ref. [1]
    Model.cbar=3.18;
    % wingspan [ft], see Ref. [1]
    Model.b=47.5;
    % propeller/rotor locations [ft], see Ref. [2]
    Model.Prop_location = ...
          [ -5.07,  -4.63, -4.63, -5.07,  -19.2,  -18.76,-18.76,-19.2,  -31.94;
           -18.750, -8.45,  8.45, 18.750, -18.750, -8.45,  8.45, 18.750,  0.000;
            -6.73,  -7.04, -7.04, -6.73,   -9.01,  -9.3,  -9.3,  -9.01,  -7.79];
    % Propeller/rotor diameter [ft], see Ref [1]
    Model.Prop_D=[10*ones(1,8),9];
    % Propeller/rotor rotation direction (CW=+1, CCW=-1), see Ref. [1]
    Model.prop_spin = [ -1  1  -1  1  1 -1  1 -1  1];
    % rotors - as viewed from below looking up
    %     Poly model: N1 => +N, N2 => -N, N3 => +N, N4 => -N
    %                 N5 => -N, N6 => +N, N7 => -N, N8 => +N
    % pusher prop - as viewed from the rear
    %     Poly model: N9 => +L
    % Propeller/rotor rotational moment of inertia [slug-ft^2], Ref. [1]
    Model.Ip=[13.486*ones(1,8),17.486];
    % propeller/rotor orientation angles (roll-pitch-yaw) [deg], see Ref. [1]
    Model.Prop_angles=[  0,   0,   0,   0,   0,   0,   0,   0,   0
                       -90, -90, -90, -90, -90, -90, -90, -90,   0
                         0,  +8,  -8,   0,   0,  +8,  -8,   0,   0];
    % unit vector of the axis of rotation and hub rotation matrix
    Model.Prop_rot_axis_e=zeros(3,SimIn.numEngines);
    Model.Prop_R_BH=zeros(3,3,SimIn.numEngines);
    for ii=1:SimIn.numEngines
        % orientation angles [rad]
        phi=Model.Prop_angles(1,ii)*pi/180;
        theta=Model.Prop_angles(2,ii)*pi/180;
        psi=Model.Prop_angles(3,ii)*pi/180;
        
        % Rotation matrix from the body frame to the hub frame
        R_HB=[ cos(psi)*cos(theta), cos(psi)*sin(phi)*sin(theta) - cos(phi)*sin(psi), sin(phi)*sin(psi) + cos(phi)*cos(psi)*sin(theta);
               cos(theta)*sin(psi), cos(phi)*cos(psi) + sin(phi)*sin(psi)*sin(theta), cos(phi)*sin(psi)*sin(theta) - cos(psi)*sin(phi);
                       -sin(theta),                              cos(theta)*sin(phi),                              cos(phi)*cos(theta)];
        
        % propeller/rotor axis of rotation matrix from the hub frame to the body frame       
        Model.Prop_R_BH(:,:,ii)=R_HB';
        
        % unit vector of the propeller/rotor axis of rotation         
        Model.Prop_rot_axis_e(:,ii)=R_HB'*[1;0;0];
    end
    % axial thrust direction unit vector (to match S-function calculations)
    Model.p_T_e=Model.Prop_rot_axis_e;


elseif strcmp(vehModel,'HERO')
    % Makeflyeasy HERO VTOL
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Assumptions:
    %   - HERO parameters are extracted from build file.
    % Modifications:
    %   - 02/11/2026, MLF: Updated using 02/06/2026 version of HERO build.
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    
    % Mass properties
    % total mass [slug] - mass
    Model.mass= 0.416072625600000;
    % vehicle CG [ft] - cm_b
    Model.cm_b = [-0.002107579044020, 0.0, -0.001472132919542];
    % total moment of inertia tensor [slug-ft^2] - I
    Model.I = diag([0.333656866679198, ...
                    0.365679603021041, ...
                    0.691271848590261]);
    
    % Geometry properties
    % reference area [ft^2] - b_e * (c_root+c_tip)/2
    Model.S = 5.6703515161;
    % mean aerodynamic chord [ft] - from OVSP model
    Model.cbar = 0.8028215223097113;
    % wingspan [ft] - b
    Model.b = 7.145669519999999;
    % prop locations [ft] - Prop.p_b
    Model.Prop_location = ...
          [ 1.1318898,  1.1318898, -1.1318898, -1.1318898, -2.5115486368;
            -1.148294,  1.1482940, -1.1482940, 1.14829400, 0.0;
            -0.191043,  -0.191043, -0.1910433, -0.1910433, -0.0787401600];
    % prop diameter [ft] - Prop.Dp
    Model.Prop_D=[1.25000 * ones(1,4), 1.25000];
    % prop rotation direction (CW=+1, CCW=-1) - Prop.spin
    Model.prop_spin = [+1 -1 -1 +1 +1];
    % rotors - as viewed from below looking up
    %     Poly model: N1 => +N, N2 => -N
    %                 N3 => -N, N4 => +N
    % pusher prop - as viewed from the rear
    %     Poly model: N5 => +L
    % prop rotational moment of inertia [slug-ft^2]
    Model.Ip=[0.0002944295*ones(1,4), 0.0002944295];
    % prop orientation angles (roll-pitch-yaw) [deg]
    Model.Prop_angles=[  0,   0,   0,   0,   0
                       -90, -90, -90, -90,   0
                         0,  0,  0,   0,   0];
    % unit vector of the axis of rotation and hub rotation matrix
    Model.Prop_rot_axis_e=zeros(3,SimIn.numEngines);
    Model.Prop_R_BH=zeros(3,3,SimIn.numEngines);
    for ii=1:SimIn.numEngines
        % orientation angles [rad]
        phi=Model.Prop_angles(1,ii)*pi/180;
        theta=Model.Prop_angles(2,ii)*pi/180;
        psi=Model.Prop_angles(3,ii)*pi/180;
        % Rotation matrix from the body frame to the hub frame
        R_HB=[ cos(psi)*cos(theta), cos(psi)*sin(phi)*sin(theta) - cos(phi)*sin(psi), sin(phi)*sin(psi) + cos(phi)*cos(psi)*sin(theta);
               cos(theta)*sin(psi), cos(phi)*cos(psi) + sin(phi)*sin(psi)*sin(theta), cos(phi)*sin(psi)*sin(theta) - cos(psi)*sin(phi);
                       -sin(theta),                              cos(theta)*sin(phi),                              cos(phi)*cos(theta)];
        % propeller/rotor axis of rotation matrix from the hub frame to the body frame       
        Model.Prop_R_BH(:,:,ii)=R_HB';
        
        % unit vector of the propeller/rotor axis of rotation         
        Model.Prop_rot_axis_e(:,ii)=R_HB'*[1;0;0];
    end
    
    % axial thrust direction unit vector (to match S-function calculations)
    Model.p_T_e=Model.Prop_rot_axis_e;

elseif strcmp(vehModel,'DJIF330')
    % DJI F330 Quadcopter
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Assumptions:
    %   - Mass, CG, and inertia extracted from OpenVSP DJI_MassProps.txt
    %   - 4 Rotors (8x4.5 propellers) mounted in Quad-X layout
    %   - Units converted to English System (slug, ft, s)
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    
    % Unit conversions
    kg_to_slug      = 0.0685218;
    m_to_ft         = 3.28084;
    kgm2_to_slugft2 = 0.737562;
    
    % Mass properties
    % Total mass [slug] (1.180 kg)
    Model.mass = 1.180000 * kg_to_slug; % ~0.080856 slug
    
    % Vehicle CG [ft] - cm_b
    Model.cm_b = [-1.271186e-04, 0.0, -1.542373e-02] * m_to_ft;
    
    % Moment of Inertia Tensor [slug-ft^2] (including Ixz product of inertia)
    Ixx = 6.788763e-03 * kgm2_to_slugft2;
    Iyy = 7.637569e-03 * kgm2_to_slugft2;
    Izz = 1.078776e-02 * kgm2_to_slugft2;
    Ixz = 3.721864e-04 * kgm2_to_slugft2;
    
    Model.I = [ Ixx,   0, -Ixz;
                  0, Iyy,    0;
               -Ixz,   0,  Izz ];
    
    % Geometry properties
    % Parasite drag reference area [ft^2]
    Model.S = 0.0350 * (m_to_ft^2); 
    % Reference chord / length scale [ft]
    Model.cbar = 0.330 * m_to_ft; 
    % Arm span / characteristic length [ft]
    Model.b = 0.330 * m_to_ft; 
    
    % Propeller locations [ft] (3x4 matrix for 4 rotors: [FR, RL, FL, RR])
    % Transformed from meters [±0.12m, ±0.12m, +0.02m]
    Model.Prop_location = ...
          [  0.1200, -0.1200,  0.1200, -0.1200;
             0.1200, -0.1200, -0.1200,  0.1200;
             0.0200,  0.0200,  0.0200,  0.0200 ] * m_to_ft;
             
    % Propeller diameter [ft] (8 inches = 0.2032 m)
    Model.Prop_D = (8/12) * ones(1,4); 
    
    % Propeller spin direction (CW=-1, CCW=+1)
    % [Front-Right (CW), Rear-Left (CCW), Front-Left (CCW), Rear-Right (CW)]
    Model.prop_spin = [-1, +1, +1, -1];
    
    % Propeller rotational moment of inertia [slug-ft^2] (~9g 8x4.5 prop)
    Model.Ip = 2.28e-5 * ones(1,4); 
    
    % Propeller orientation angles (roll-pitch-yaw) [deg]
    % -90 deg pitch rotates the thrust axis straight UP along -Z body axis
    Model.Prop_angles = [  0,   0,   0,   0;
                         -90, -90, -90, -90;
                           0,   0,   0,   0 ];
                       
    % Set engine count for the loop
    SimIn.numEngines = 4;
    
    % Unit vector of rotation axis and hub rotation matrix
    Model.Prop_rot_axis_e = zeros(3, SimIn.numEngines);
    Model.Prop_R_BH       = zeros(3, 3, SimIn.numEngines);
    
    for ii = 1:SimIn.numEngines
        % Orientation angles [rad]
        phi   = Model.Prop_angles(1,ii) * pi/180;
        theta = Model.Prop_angles(2,ii) * pi/180;
        psi   = Model.Prop_angles(3,ii) * pi/180;
        
        % Rotation matrix from body frame to hub frame
        R_HB = [ cos(psi)*cos(theta), cos(psi)*sin(phi)*sin(theta) - cos(phi)*sin(psi), sin(phi)*sin(psi) + cos(phi)*cos(psi)*sin(theta);
                 cos(theta)*sin(psi), cos(phi)*cos(psi) + sin(phi)*sin(psi)*sin(theta), cos(phi)*sin(psi)*sin(theta) - cos(psi)*sin(phi);
                         -sin(theta),                              cos(theta)*sin(phi),                              cos(phi)*cos(theta)];
                             
        % Propeller axis rotation matrix from hub frame to body frame       
        Model.Prop_R_BH(:,:,ii) = R_HB';
        
        % Unit vector of the propeller axis of rotation         
        Model.Prop_rot_axis_e(:,ii) = R_HB' * [1; 0; 0];
    end
    
    % Axial thrust direction unit vector
    Model.p_T_e = Model.Prop_rot_axis_e;
end


% Diagrams from "setupControl.m"
%
% propellers are number from left to right, then front to back
% 
%                 
%                          / \
%                  (1) (2) | | (3) (4)
%                 ,-------------------,
%                 '-------------------'
%                  (5) (6) | | (7) (8)
%                          | |
%                       ,-------,
%                       '-------'
%                          (9)
%
% %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% surface allocation
%                            
%                          / \
%                          | |  
%                 ,-------------------,
%                 '-1---------------2-'
%                          | |  
%                          | |
%                       ,---|---,
%                       '3--|--4'
%                           5 
%
% %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    