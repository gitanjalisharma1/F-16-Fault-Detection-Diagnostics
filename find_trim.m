%% Search for a specified operating point for the model - Avionics_Fault_Detection.
%
% Aggressive 6DOF Trim Search for high-fidelity convergence.

clear; clc;
% --- 1. LOAD REQUIRED WORKSPACE VARIABLES ---
disp('Loading F-16 Aerodynamics and Parameters...');
F16AeroData = load_aerodynamics();
F16_Params = load_F16_params();

% Initialize fault blocks to zero so the model compiles cleanly
delta_e_fault_deg = 0;
delta_a_fault_deg = 0;
delta_r_fault_deg = 0;

% The doublet blocks need these to compile. Zero amplitude = no excitation.
amp_ail = 0; amp_ele = 0; amp_rud = 0;
t0_exc = 1.3; t0_ele = 1.8; t0_rud = 2.3; w_exc = 0.1;



%% Specify the model name
model = 'Avionics_Fault_Detection';

%% Create the operating point specification object.
opspec = operspec(model);

%% Set the constraints on the states in the model.
% State (1) - Avionics_Fault_Detection/6DOF (Euler Angles)
% Order: [u; v; w; X; Y; Z; p; q; r; phi; theta; psi]
% Update the starting speed to 350 ft/s
opspec.States(1).x = [350; 0; 0; 0; 0; -10000; 0; 0; 0; 0; -0.0048; 0];

% Feed it the exact control positions it just discovered as starting guesses
opspec.Inputs(1).u = -5.6194;  % Elevator
opspec.Inputs(2).u = 1.4267;   % Rudder
opspec.Inputs(3).u = 0.13229;  % Aileron
opspec.Inputs(4).u = 0.0074296; % Throttle

% Known: We uncheck 'w' (index 3) and 'theta' (index 11)
opspec.States(1).Known = [true; true; false; false; false; true; true; true; true; true; false; true];

% SteadyState: We uncheck X (index 4) and Y (index 5) so it can fly forward
opspec.States(1).SteadyState = [true; true; true; false; false; true; true; true; true; true; true; true];

%% Set the constraints on the inputs in the model.
% Ensure all four control surfaces/thrust are completely unlocked (Known = false)
% Input (1) - Elevator
opspec.Inputs(1).Known = false;
% Input (2) - Rudder
opspec.Inputs(2).Known = false;
% Input (3) - Aileron
opspec.Inputs(3).Known = false;
% Input (4) - Throttle
opspec.Inputs(4).Known = false;
opspec.Inputs(4).u = 0.5; % Jumpstart the engine

%% Create the aggressive options (Simplex)
opt = findopOptions('OptimizerType', 'simplex', 'DisplayReport', 'iter');

% Set strict tolerances for the simplex algorithm
opt.OptimizationOptions.TolX = 1e-6;
opt.OptimizationOptions.TolFun = 1e-6;

% Give the simplex algorithm plenty of time to converge
opt.OptimizationOptions.MaxIter = 4000;
opt.OptimizationOptions.MaxFunEvals = 20000;

%% Execute the Trim Search
disp('Starting aggressive trim search...');
[op, opreport] = findop(model, opspec, opt);

disp('--- FINAL TRIM REPORT ---');
opreport