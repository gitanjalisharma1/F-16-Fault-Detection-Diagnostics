% load_F16_data.m
% This script ONLY loads variables. No simulation commands here.

F16AeroData = load_aerodynamics();
F16_Params = load_F16_params();

% Initialize fault blocks to zero so the model compiles cleanly
delta_e_fault_deg = 0;
delta_a_fault_deg = 0;
delta_r_fault_deg = 0;