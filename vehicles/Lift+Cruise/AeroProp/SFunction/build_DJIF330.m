function [DJIF330] = build_DJIF330(~)
%% DJI F330 Quadcopter Build Script
% This script specifies the DJI F330 quadcopter configuration.
% Geometry, mass properties, and inertias are populated directly from 
% DJI_MassProps.txt (OpenVSP model).

%% Unit conversion variables
kg_to_slug = 0.0685218;
m_to_ft = 3.28084;
kgm2_to_slugft2 = 0.737562;

%% Define Scaling Factor
scaling_factor = 1.0;

%% === Fuselage ===
% Using a dummy mass to prevent division by zero in CG calculations.
m_body = 1e-9 * scaling_factor^3 * kg_to_slug; 

% moment of inertia of fuselage
Ib  = diag([0.001, 0.001, 0.002] * scaling_factor^5) * kgm2_to_slugft2;

% body center of mass in the body frame
body_cm_b = [0; 0; 0] * scaling_factor * m_to_ft;

% Aerodynamic reference areas for parasite body drag
S_b = 0.01 * scaling_factor^2 * m_to_ft^2;  % Frontal area
S_p = 0.02 * scaling_factor^2 * m_to_ft^2;  % Planform area
S_s = 0.04 * scaling_factor^2 * m_to_ft^2;  % Wetted area
f_ld = 2.0;                                 % Fineness ratio

% Build the body
Body = BodyClass( m_body, ... % mass
                  Ib, ... % inertia matrix
                  body_cm_b, ... % center of mass in the body frame
                  S_b, ...
                  S_p, ...
                  S_s, ...
                  f_ld);

%% === Aerodynamic Surfaces (Zeroed for Quadcopter) ===
% Load generic airfoil profile data to satisfy class constructor
wing_airfoil = readmatrix('wing_NACA3412_geom.txt');
wing_aero_coeff = load("NACA_3412_ext.mat");
alf = double(wing_aero_coeff.alpha);
NACA_3412_pp.alf = alf * pi/180;
NACA_3412_pp.cl  = spline(alf*pi/180, wing_aero_coeff.Cl);
NACA_3412_pp.cd  = spline(alf*pi/180, wing_aero_coeff.Cd);
NACA_3412_pp.cm  = spline(alf*pi/180, wing_aero_coeff.Cm);

b_span   = 0.5; % Non-zero span to prevent NS = 0 in SetupStrips
c_chord  = 1e-6;
gamma    = 0;
m_w_dummy = 1e-9;
Iw_dummy  = zeros(3,3);
w_cm_b    = [0; 0; 0];
c4_b      = [0; 0; 0];

% Build the Wing
Wing = WingClass( wing_airfoil, ...
                  NACA_3412_pp, ...
                  [b_span b_span], ...
                  [c_chord c_chord], ...
                  gamma, ...
                  [0 0], ...
                  [0 0], ...
                  c4_b, ...
                  m_w_dummy, ... 
                  Iw_dummy, ...
                  w_cm_b);

% Build the wing-propeller combination
WingProp = WingPropClass(Wing);
WingProp.tilt_angle = 0;

% Dummy V-Tail / Horizontal Tail
vtail_airfoil = readmatrix('tail_NACA0009_geom.txt');
vtail_aero_coeff = load("NACA_0009_ext.mat");
alf = double(vtail_aero_coeff.alpha);
NACA_0009_pp.alf = alf * pi/180;
NACA_0009_pp.cl  = spline(alf*pi/180, vtail_aero_coeff.Cl);
NACA_0009_pp.cd  = spline(alf*pi/180, vtail_aero_coeff.Cd);
NACA_0009_pp.cm  = spline(alf*pi/180, vtail_aero_coeff.Cm);

vTail = VerticalTailClass(vtail_airfoil, ... 
                            NACA_0009_pp, ...
                            b_span, ...
                            [c_chord c_chord], ...
                            [0 0], ...
                            c4_b, ...
                            m_w_dummy, ...
                            zeros(3,3), ...
                            w_cm_b, ...
                            0 );

hTail = WingClass( vtail_airfoil, ...
                    NACA_0009_pp, ...
                    [b_span b_span], ...
                    [c_chord c_chord], ...
                    0, ...
                    [0 0], ...
                    [0 0], ...
                    c4_b, ...
                    m_w_dummy, ...
                    zeros(3,3), ...
                    w_cm_b );

Tail  = TailClass(hTail, vTail);
Tail.tilt_angle = 0;
Tail.TailType   = 'Vtail';

%% === Lift and Cruise Propellers ===
% number of props
NP = 4;
% diameter of each propellers
D = repmat(0.2032, 1, NP) * scaling_factor * m_to_ft;

% propeller location in the body frame [Front-Left, Front-Right, Rear-Left, Rear-Right]
% OpenVSP indicates cgZ for propellers is 0.02
arm_x = 0.120 * scaling_factor; 
arm_y = 0.120 * scaling_factor;
p_b = [  arm_x,  arm_x, -arm_x, -arm_x;   % X
        -arm_y,  arm_y, -arm_y,  arm_y;   % Y
         -0.02,  -0.02, -0.02,  -0.02 ] * m_to_ft; % Z

% motor location in the body frame
% OpenVSP indicates cgZ for motors is 0.00
mot_pos_b = [  arm_x,  arm_x, -arm_x, -arm_x;   % X
              -arm_y,  arm_y, -arm_y,  arm_y;   % Y
                0.00,   0.00,   0.00,   0.00 ] * m_to_ft; % Z

% Spin Directions for Quad-X configuration: 
% [-1 (CW), +1 (CCW), +1 (CCW), -1 (CW)] mapping to [FL, FR, RL, RR]
prop_spin = [-1, +1, +1, -1];

% Thrust Vectors: All pointing vertically upward (-Z in body frame)
p_T_e = [ 0,  0,  0,  0;
          0,  0,  0,  0;
         -1, -1, -1, -1 ];

% Load APC 8x4.5E scaled performance coefficients
scale_prop_coef_8x4p5(scaling_factor);
prop_coefs = load('APCE_8x4p5_scaled_coef.mat');

% Rotor component assembly mass (Motor + Propeller + ESC)
rotor_mass = (0.053 + 0.009 + 0.023) * scaling_factor^3 * kg_to_slug;
m_m = repmat(rotor_mass, 1, NP);

% Max RPM for 8x4.5 propellers on 3S/4S motors
max_rpm = 14000;

% build and array of props
Prop = cell(NP,1);
for ii = 1:NP
  prop = PropellerClass( prop_coefs.APCE_8x4p5_scaled_coef,...
                         prop_spin(ii),...
                         D(ii), ...
                         p_b(:,ii), ...
                         mot_pos_b(:,ii), ...
                         m_m(ii), ...
                         max_rpm, ...
                         p_T_e(:,ii));
   Prop{ii} = prop;
end

%% === Extra Mass Components ===

% Battery properties
a = 33.6 / 1000;    % z-axis dimension (m)
b = 41.84 / 1000;   % y-axis dimension (m)
c = 135.06 / 1000;  % x-axis dimension (m)

Ixx_per_m = (1/12) * (b^2 + a^2);
Iyy_per_m = (1/12) * (c^2 + a^2);
Izz_per_m = (1/12) * (c^2 + b^2);

I_normalized = diag([Ixx_per_m, Iyy_per_m, Izz_per_m]);

m_bat = 0.411; % Replace with actual mass in kg
I_bat = m_bat * I_normalized;

Batt        = MassClass(m_bat * scaling_factor^3 * kg_to_slug, I_bat *scaling_factor^5 * kgm2_to_slugft2, [0.0; 0.0; 0.050] * scaling_factor * m_to_ft);
GPS         = MassClass(0.060 * scaling_factor^3 * kg_to_slug, zeros(3,3), [0.065; 0.0; -0.060] * scaling_factor * m_to_ft);
CubeOrange  = MassClass(0.075 * scaling_factor^3 * kg_to_slug, zeros(3,3), [0.0; 0.0; -0.030] * scaling_factor * m_to_ft);
RPi4        = MassClass(0.068 * scaling_factor^3 * kg_to_slug, zeros(3,3), [0.0; 0.0; -0.050] * scaling_factor * m_to_ft);

% Structural components (Symmetrical pairs/quads are grouped by their combined weight and average CG)
Arms        = MassClass(0.140 * scaling_factor^3 * kg_to_slug, zeros(3,3), [0.0; 0.0; 0.010] * scaling_factor * m_to_ft);
Gear        = MassClass(0.096 * scaling_factor^3 * kg_to_slug, zeros(3,3), [0.0; 0.0; 0.060] * scaling_factor * m_to_ft);
ExtraStruct = MassClass(0.070 * scaling_factor^3 * kg_to_slug, zeros(3,3), [0.070; 0.0; 0.0] * scaling_factor * m_to_ft);
Rangefinder = MassClass(0.040 * scaling_factor^3 * kg_to_slug, zeros(3,3), [-0.070; 0.0; 0.060] * scaling_factor * m_to_ft);
CFBooms     = MassClass(0.028 * scaling_factor^3 * kg_to_slug, zeros(3,3), [0.0; 0.0; 0.135] * scaling_factor * m_to_ft);
Telemetry   = MassClass(0.025 * scaling_factor^3 * kg_to_slug, zeros(3,3), [-0.090; 0.0; 0.010] * scaling_factor * m_to_ft);
PowerMod    = MassClass(0.020 * scaling_factor^3 * kg_to_slug, zeros(3,3), [0.050; 0.0; 0.050] * scaling_factor * m_to_ft);

% Compile into final array
Extra_Mass = {Batt, GPS, CubeOrange, RPi4, Arms, Gear, ExtraStruct, Rangefinder, CFBooms, Telemetry, PowerMod};

%% === Final Quadcopter Class Assembly ===
DJIF330 = TiltWingClass(WingProp, Tail, Body, Prop, Extra_Mass);