function [Force_xyz, Moment_xyz] = get_F16_forces(V, alpha, beta, q_bar, p, q, r, delta_e, delta_a, delta_r, throttle, F16_Params)
    
    % 1. Grab the complex lookup tables
    F16AeroData = evalin('base', 'F16AeroData');
    % 2. REFERENCE GEOMETRY
    S = F16_Params.S;       
    b = F16_Params.b;       
    c_bar = F16_Params.cbar; 
    
    % HARDEN: Protect against 1/V division-by-zero during stalls
    if abs(V) < 0.1
        V = 0.1 * sign(V); 
        if V == 0; V = 0.1; end
    end
    
    % HARDEN: Convert Radians to Degrees for the NASA tables
    a_deg = alpha * (180/pi);
    b_deg = beta * (180/pi);
    
    % 3. AERODYNAMIC COEFFICIENTS
    C_X_bas = F16AeroData.Cx(a_deg, b_deg, delta_e);
    C_Z_bas = F16AeroData.Cz(a_deg, b_deg, delta_e);
    C_m_bas = F16AeroData.Cm(a_deg, b_deg, delta_e);
    
    C_Y_bas = F16AeroData.Cy(a_deg, b_deg);
    C_l_bas = F16AeroData.Cl(a_deg, b_deg, delta_e);
    C_n_bas = F16AeroData.Cn(a_deg, b_deg, delta_e);
    
    C_X_q = F16AeroData.Cxq(a_deg);
    C_Z_q = F16AeroData.Czq(a_deg);
    C_m_q = F16AeroData.Cmq(a_deg);
    
    C_X = C_X_bas + (c_bar / (2*V)) * (C_X_q * q);
    C_Z = C_Z_bas + (c_bar / (2*V)) * (C_Z_q * q);
    C_m = C_m_bas + (c_bar / (2*V)) * (C_m_q * q);
    
    C_Y_p = F16AeroData.Cyp(a_deg);
    C_Y_r = F16AeroData.Cyr(a_deg);
    C_l_p = F16AeroData.Clp(a_deg);
    C_l_r = F16AeroData.Clr(a_deg);
    C_n_p = F16AeroData.Cnp(a_deg);
    C_n_r = F16AeroData.Cnr(a_deg);
    
    delta_C_Y_da = F16AeroData.Cy_a20(a_deg, b_deg) * (delta_a / 20);
    delta_C_Y_dr = F16AeroData.Cy_r30(a_deg, b_deg) * (delta_r / 30);
    delta_C_l_da = F16AeroData.Cl_a20(a_deg, b_deg) * (delta_a / 20);
    delta_C_l_dr = F16AeroData.Cl_r30(a_deg, b_deg) * (delta_r / 30);
    delta_C_n_da = F16AeroData.Cn_a20(a_deg, b_deg) * (delta_a / 20);
    delta_C_n_dr = F16AeroData.Cn_r30(a_deg, b_deg) * (delta_r / 30);
    
    C_Y = C_Y_bas + delta_C_Y_da + delta_C_Y_dr + (b / (2*V)) * (C_Y_p * p + C_Y_r * r);
    C_l = C_l_bas + delta_C_l_da + delta_C_l_dr + (b / (2*V)) * (C_l_p * p + C_l_r * r);
    C_n = C_n_bas + delta_C_n_da + delta_C_n_dr + (b / (2*V)) * (C_n_p * p + C_n_r * r);
    
    % --- NEW THRUST MODEL ---
    % Assuming a standard F-16 military maximum thrust of ~19,000 lbf. 
    % The throttle input [0 to 1] scales this linearly.
    Max_Thrust = 19000; 
    Thrust_X = throttle * Max_Thrust;
    
    % 4. DIMENSIONAL FORCES & MOMENTS
    % Thrust is added specifically to the Body X-axis force
    Force_xyz = [(q_bar * S * C_X) + Thrust_X; 
                 q_bar * S * C_Y; 
                 q_bar * S * C_Z];
                 
    Moment_xyz = [q_bar * S * b * C_l; 
                  q_bar * S * c_bar * C_m; 
                  q_bar * S * b * C_n];
end