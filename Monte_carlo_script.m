% =========================================================================
% F-16 FDIR v4: seeded sweep + paired excitation runs
%
% WHAT CHANGED FROM v3
%  1. Filter input is the COMMANDED signal u_cmd (not u_data, which
%     contained the fault). Residual now means "aircraft did not do what
%     was commanded".
%  2. Each attempt = 2 sims with the SAME seed, same noise:
%       pass 1: no doublet (passive)
%       pass 2: three staggered doublets (active):
%               aileron at onset + exc_delay,
%               elevator ele_delay after that, rudder rud_delay after that
%  3. Fault onset time is randomized per run. Fault severity range now
%     goes down to small values (for the severity sweep).
%  4. Continuous stats (PitchStat/RollStat/YawStat) are SAVED, so alert
%     thresholds can be changed offline without regenerating data.
%  5. Excitation features, each read from its own axis. Two families:
%       RESIDUAL family (EKF residual, active minus passive):
%         Exc_Roll, Exc_Yaw        aileron window (roll, yaw rows)
%         Exc_Pitch                elevator window (pitch row)
%         Exc_RollR                rudder window (roll row)
%       RAW family (measured rate, active minus passive). The EKF removes
%       most of a slow doublet response, so the raw rate keeps more signal:
%         Raw_Roll_ind             aileron window (roll row)
%         Raw_Pitch_ind            elevator window (pitch row)
%         Raw_RollR_ind            rudder window (roll row)
%     The residual family has a shared-noise and an *_ind version.
%     The raw family is only saved with independent noise (realistic).
%     Report the *_ind versions as the headline numbers.
%  6. config.json + config.mat saved in the output folder.
%  7. Smoke checks now need a real gap (jam median below 0.8 x healthy),
%     not just "any difference".
%
% SIMULINK REQUIREMENTS (workspace variables read by the model):
%   amp_ail, t0_exc   aileron doublet
%   amp_ele, t0_ele   elevator doublet
%   amp_rud, t0_rud   rudder doublet
%   w_exc             shared doublet segment width (s)
%   Doublet blocks sit upstream of the jam blocks, so a jammed surface
%   does not respond to its doublet.
%
% WORKFLOW: 'smoke' -> 'healthycal' -> 'full'
% For flight condition 2: change cfg.trim_file and cfg.cond_name, and
% re-run healthycal there (healthy data only).
% =========================================================================
MODE = 'full';   % 'smoke' | 'healthycal' | 'full'

% ---------------- CONFIG (everything reproducible lives here) ----------
cfg.cond_name   = 'cond1';
cfg.trim_file   = 'trim_baseline_u350.mat';
cfg.base_seed   = 2026;
cfg.noise_on    = true;
cfg.noise_scale = 3.0;
cfg.sigma_pos   = 1e-3;     % ft
cfg.sigma_vel   = 0.05;     % ft/s
cfg.sigma_rate  = 2e-5;     % rad/s
cfg.sim_time    = 2.8;
cfg.baseline_start = 0.5;
cfg.onset_range = [0.9 1.1];   % s, fault onset drawn uniformly
cfg.exc_delay   = 0.4;         % aileron doublet starts this long after onset
cfg.exc_width   = 0.1;         % s, each doublet segment
cfg.exc_win_len = 0.3;         % s, window used for excitation features
cfg.amp_ail_deg = 2.0;         % doublet amplitude (deg)
cfg.amp_ele_deg = 2.0;         % no crashes at 2 deg in smoke; raise to 3 if the elevator signal is weak
cfg.amp_rud_deg = 5.0;
cfg.rud_delay   = 1.0; 
cfg.ele_delay   = 0.5;
cfg.gap_ratio   = 0.8;         % smoke check: jam median must be below this x healthy

% Jam position ranges (deg, magnitude). Elevator negative only (positive
% crashes the solver).
cfg.elev_range  = [-18 -1];
cfg.ail_range   = [1 15];
cfg.rud_range   = [1 12];
% Provisional thresholds. Replace with healthycal output (cond 1 only).
% These only affect the alert columns. Stats are saved, so thresholds can
% be changed offline.
cfg.thresh      = [8.6e-5 9.3e-5 8.6e-5];   % pitch, roll, yaw
TARGET_FULL = 300;

% Shared doublet width must exist in this workspace because the model runs
% with SrcWorkspace='current'. Remove this line if the model already
% defines w_exc itself and you want that value to win.
w_exc = cfg.exc_width;

switch MODE
    case 'smoke',      TARGET_VALID_RUNS = 80;           N_attempts = 100;
    case 'healthycal', TARGET_VALID_RUNS = 100;          N_attempts = 120;
    case 'full',       TARGET_VALID_RUNS = TARGET_FULL;  N_attempts = TARGET_FULL + 150;
    otherwise, error('MODE must be smoke, healthycal or full.');
end

% ---------------- DOUBLET VARIABLES NEEDED AT COMPILE TIME --------------
% update(op) and linearize() compile the model, and the doublet blocks
% read these workspace variables. They must exist BEFORE the linear model
% section. Amplitudes are 0, so no doublet is active during linearization;
% the t0 values are placeholders that the run loop overwrites.
amp_ail = 0; amp_ele = 0; amp_rud = 0;
t0_exc = 1.3;
t0_ele = t0_exc + cfg.ele_delay;
t0_rud = t0_exc + cfg.rud_delay;

% ---------------- LINEAR MODEL (runs once) ------------------------------
disp('--- INITIALIZING LINEAR MODEL (Running Once) ---');
mdl = 'Avionics_Fault_Detection';
load(cfg.trim_file);
op = update(op);
io = getlinio(mdl);
sys = linearize(mdl, op, io);
A = sys.A(1:12,1:12); B = sys.B(1:12, end-3:end);
C = sys.C(:,1:12);    D = sys.D(:, end-3:end);
Ts = 0.01;
Ad = eye(12) + A*Ts;  Bd = B*Ts;
num_measurements = size(C,1);
assert(num_measurements >= 9, 'Expected at least 9 measurement rows.');
Q_base = eye(12) * 1e-3;

sigma_vec = cfg.sigma_rate * ones(num_measurements,1);
sigma_vec(1:3) = cfg.sigma_pos;
sigma_vec(4:6) = cfg.sigma_vel;
sigma_vec(7:9) = cfg.sigma_rate;
sigma_vec = sigma_vec * cfg.noise_scale;
R_floor = 1e-12;

blk_elev = 'Avionics_Fault_Detection/ACTUATOR DYNAMICS/Step';
blk_ail  = 'Avionics_Fault_Detection/ACTUATOR DYNAMICS/Step1';
blk_rud  = 'Avionics_Fault_Detection/ACTUATOR DYNAMICS/Step2';

pitch_row = 8; roll_row = 7; yaw_row = 9; u_row = 4; v_row = 5;
cmd_row = [0 2 3 4];   % u_cmd row for fault types 1..4 (healthy has none)

% ---------------- OUTPUT FOLDER + CONFIG LOG ---------------------------
out_dir = fullfile(pwd, sprintf('F16v4_%s_%s_%s', cfg.cond_name, MODE, datestr(now,'yyyymmdd_HHMMSS')));
mkdir(out_dir);
save(fullfile(out_dir,'config.mat'), 'cfg', 'MODE', 'sigma_vec');
fid = fopen(fullfile(out_dir,'config.json'),'w');
fprintf(fid, '%s', jsonencode(struct('cfg',cfg,'MODE',MODE,'sigma_vec',sigma_vec)));
fclose(fid);
fprintf('Output folder: %s\n', out_dir);

% ---------------- RESULTS (numeric matrix, names below) ----------------
names = {'Run','Seed','True_Fault','Jam_Pos_deg','Fault_Delta_deg','Onset_s', ...
         'PitchStat','RollStat','YawStat','Pitch_Alert','Roll_Alert','Yaw_Alert', ...
         'RollYaw_Ratio','Sideslip_Feature','Exc_Roll','Exc_Yaw','Exc_Roll_ind','Exc_Yaw_ind', ...
         'Exc_Pitch','Exc_Pitch_ind','Exc_RollR','Exc_RollR_ind', ...
         'Raw_Roll_ind','Raw_Pitch_ind','Raw_RollR_ind'};
M = nan(N_attempts, numel(names));
attempt_times = nan(N_attempts,1);
valid_runs = 0; n_crashed = 0; n_attempts = 0;
n_crashed_type = zeros(1,4);   % crashes per fault type (1=healthy, 2=elev, 3=ail, 4=rud)
n_pass = 2; if strcmp(MODE,'healthycal'), n_pass = 1; end

fprintf('\n--- MODE=%s: %d attempts, target %d valid ---\n', MODE, N_attempts, TARGET_VALID_RUNS);

% =========================================================================
for i = 1:N_attempts
    if valid_runs >= TARGET_VALID_RUNS
        fprintf('Target of %d valid runs reached at attempt %d.\n', TARGET_VALID_RUNS, i);
        break;
    end
    n_attempts = i; t_run = tic;
    run_seed = cfg.base_seed + i;
    rng(run_seed);
    if mod(i,100)==0, fprintf('Attempt %d of %d (valid so far: %d)\n', i, N_attempts, valid_runs); end

    % ---- all random draws happen here, in a fixed order ----
    switch MODE
        case 'smoke',      fault_type = mod(i-1,4) + 1;
        case 'healthycal', fault_type = 1;
        otherwise,         fault_type = randi([1 4]);
    end
    fault_sign = sign(randn()); if fault_sign == 0, fault_sign = 1; end
    mag_u  = rand();
    onset  = cfg.onset_range(1) + rand()*diff(cfg.onset_range);
    R_jit  = 0.8 + 0.4*rand();

    % The last doublet window (rudder) must fit inside the sim
    assert(onset + cfg.exc_delay + cfg.rud_delay + cfg.exc_win_len <= cfg.sim_time, 'Window exceeds sim_time.');

    jam_pos = 0;
    switch fault_type
        case 2, jam_pos = cfg.elev_range(1) + mag_u*(cfg.elev_range(2)-cfg.elev_range(1));
        case 3, jam_pos = fault_sign*(cfg.ail_range(1) + mag_u*diff(cfg.ail_range));
        case 4, jam_pos = fault_sign*(cfg.rud_range(1) + mag_u*diff(cfg.rud_range));
    end

    set_param(blk_elev,'Time',num2str(onset),'After','0');
    set_param(blk_ail ,'Time',num2str(onset),'After','0');
    set_param(blk_rud ,'Time',num2str(onset),'After','0');
    switch fault_type
        case 2, set_param(blk_elev,'After',num2str(jam_pos));
        case 3, set_param(blk_ail ,'After',num2str(jam_pos));
        case 4, set_param(blk_rud ,'After',num2str(jam_pos));
    end

    t0_exc = onset + cfg.exc_delay;
    t0_ele = t0_exc + cfg.ele_delay;
    t0_rud = t0_exc + cfg.rud_delay;

    if cfg.noise_on
        R = diag(max(sigma_vec.^2, R_floor)) * R_jit;
    else
        R = eye(num_measurements) * 1e-5 * R_jit;
    end

    try
        res = cell(1,3); noise = []; noise2 = [];
        for pass = 1:n_pass
            % Staggered doublet amplitudes (zero in the passive pass)
            amp_ail = (pass==2) * cfg.amp_ail_deg;
            amp_ele = (pass==2) * cfg.amp_ele_deg;
            amp_rud = (pass==2) * cfg.amp_rud_deg;

            simOut = sim(mdl,'StopTime',num2str(cfg.sim_time),'TimeOut',10,'SrcWorkspace','current');

            y_clean = simOut.y_data';
            if isfield(simOut,'t_data'), t_data = simOut.t_data'; else, t_data = simOut.tout'; end
            u_cmd = [simOut.u_data(:,1), simOut.u_cmd_ele, simOut.u_cmd_ail, simOut.u_cmd_rud]';
            y_trim = y_clean(:,1);

            if pass == 1
                if cfg.noise_on
                    noise  = sigma_vec .* randn(size(y_clean));
                    noise2 = sigma_vec .* randn(size(y_clean));   % independent noise for the realistic active pass
                else
                    noise = zeros(size(y_clean)); noise2 = noise;
                end
                t_ref = t_data; u_cmd_pass1 = u_cmd; y_noisy1 = y_clean + noise;
            else
                assert(isequal(size(y_clean), size(noise)), 'Pass sizes differ.');
            end

            y_data = y_clean + noise;
            res{pass} = ekf_residuals(u_cmd, y_data, y_trim, Ad, Bd, C, D, Q_base, R);
            if pass == 2
                res{3} = ekf_residuals(u_cmd, y_clean + noise2, y_trim, Ad, Bd, C, D, Q_base, R);
            end
        end
        % Reset amplitudes after the active loop
        amp_ail = 0; amp_ele = 0; amp_rud = 0;
        t_data = t_ref;

        % ---------- passive features (pass 1, window before doublet) ----
        r = res{1};
        pRes = abs(r(pitch_row,:)); rRes = abs(r(roll_row,:)); yRes = abs(r(yaw_row,:));
        baseIdx = t_data >= cfg.baseline_start & t_data < onset;
        postIdx = t_data >= onset & t_data < onset + cfg.exc_delay;
        pitchStat = max(pRes(postIdx)) - max(pRes(baseIdx));
        rollStat  = max(rRes(postIdx)) - max(rRes(baseIdx));
        yawStat   = max(yRes(postIdx)) - max(yRes(baseIdx));
        alerts = [pitchStat rollStat yawStat] > cfg.thresh;

        rollPeak = max(rRes(postIdx)); yawPeak = max(yRes(postIdx));
        if yawPeak > 1e-9, ratio = rollPeak/yawPeak; else, ratio = NaN; end
        beta = atan2(y_noisy1(v_row,:), y_noisy1(u_row,:));
        sideslip = mean(abs(beta(postIdx) - mean(beta(baseIdx))));   % windowed mean

        % ---------- excitation features (paired difference) -------------
        excRoll = NaN; excYaw = NaN; excRollI = NaN; excYawI = NaN;
        excPitch = NaN; excPitchI = NaN; excRollR = NaN; excRollRI = NaN;
        rawRollI = NaN; rawPitchI = NaN; rawRollRI = NaN;

        if n_pass == 2
            % Doublet windows
            w  = t_data >= t0_exc & t_data < t0_exc + cfg.exc_win_len;   % aileron
            we = t_data >= t0_ele & t_data < t0_ele + cfg.exc_win_len;   % elevator
            wr = t_data >= t0_rud & t_data < t0_rud + cfg.exc_win_len;   % rudder

            % Residual family
            dR = res{2}(roll_row,w) - res{1}(roll_row,w);
            dY = res{2}(yaw_row,w)  - res{1}(yaw_row,w);
            excRoll  = sqrt(mean(dR.^2));
            excYaw   = sqrt(mean(dY.^2));
            excRollI = sqrt(mean((res{3}(roll_row,w) - res{1}(roll_row,w)).^2));
            excYawI  = sqrt(mean((res{3}(yaw_row,w)  - res{1}(yaw_row,w)).^2));

            excPitch  = sqrt(mean((res{2}(pitch_row,we) - res{1}(pitch_row,we)).^2));
            excPitchI = sqrt(mean((res{3}(pitch_row,we) - res{1}(pitch_row,we)).^2));
            excRollR  = sqrt(mean((res{2}(roll_row,wr)  - res{1}(roll_row,wr)).^2));
            excRollRI = sqrt(mean((res{3}(roll_row,wr)  - res{1}(roll_row,wr)).^2));

            % Raw family: active-pass measurement (independent noise) minus
            % passive-pass measurement. y_clean here is the active pass.
            ya = y_clean + noise2;  yp = y_noisy1;
            rawRollI  = sqrt(mean((ya(roll_row,w)   - yp(roll_row,w)).^2));
            rawPitchI = sqrt(mean((ya(pitch_row,we) - yp(pitch_row,we)).^2));
            rawRollRI = sqrt(mean((ya(roll_row,wr)  - yp(roll_row,wr)).^2));
        end

        % deflection change relative to trim (severity axis)
        if fault_type == 1
            delta = 0;
        else
            pre = find(t_data < onset, 1, 'last');
            delta = jam_pos - u_cmd_pass1(cmd_row(fault_type), pre);
        end

        valid_runs = valid_runs + 1;
        M(valid_runs,:) = [i run_seed fault_type jam_pos delta onset ...
            pitchStat rollStat yawStat alerts(1) alerts(2) alerts(3) ...
            ratio sideslip excRoll excYaw excRollI excYawI ...
            excPitch excPitchI excRollR excRollRI ...
            rawRollI rawPitchI rawRollRI];

        if mod(valid_runs,100)==0
            ckpt = M(1:valid_runs,:); save(fullfile(out_dir,'checkpoint.mat'),'ckpt','names','cfg');
        end

    catch ME
        % Reset amplitudes on failure so they don't leak into the next try
        amp_ail = 0; amp_ele = 0; amp_rud = 0;
        n_crashed = n_crashed + 1;
        n_crashed_type(fault_type) = n_crashed_type(fault_type) + 1;
        fprintf('Run %d crashed [type=%d, jam=%.2f]: %s\n', i, fault_type, jam_pos, ME.message);
    end
    attempt_times(i) = toc(t_run);
end

if valid_runs < TARGET_VALID_RUNS
    fprintf('WARNING: only %d valid runs out of target %d.\n', valid_runs, TARGET_VALID_RUNS);
end
fprintf('Complete: %d valid, %d crashed.\n', valid_runs, n_crashed);
fprintf('Crashes by type: Healthy %d | Elev %d | Ail %d | Rud %d\n', n_crashed_type);

% restore model to a clean state
set_param(blk_elev,'After','0'); set_param(blk_ail,'After','0'); set_param(blk_rud,'After','0');

M = M(1:valid_runs,:);
results = array2table(M, 'VariableNames', names);
writetable(results, fullfile(out_dir, sprintf('F16v4_%s_%s.csv', cfg.cond_name, MODE)));
fprintf('Saved to %s\n', out_dir);

% =========================================================================
% REPORTS
% =========================================================================
cls = {'Healthy','Elev','Ail','Rud'};
if strcmp(MODE,'smoke')
    mt = mean(attempt_times(1:n_attempts),'omitnan');
    est = mt * (n_attempts/max(valid_runs,1)) * TARGET_FULL / 3600;
    fprintf('\n=========== SMOKE REPORT ===========\n');
    fprintf('Mean time per attempt: %.2f s | crashes: %d/%d | est. full run (%d): %.1f h\n', ...
        mt, n_crashed, n_attempts, TARGET_FULL, est);
    for c = 1:4
        s = results(results.True_Fault==c,:);
        if isempty(s), continue; end
        fprintf('%-8s n=%2d\n', cls{c}, height(s));
        fprintf('   Residual, independent noise: Roll %.2e [%.2e, %.2e] | Pitch %.2e [%.2e, %.2e] | RollR %.2e [%.2e, %.2e]\n', ...
            median(s.Exc_Roll_ind),   min(s.Exc_Roll_ind),   max(s.Exc_Roll_ind), ...
            median(s.Exc_Pitch_ind),  min(s.Exc_Pitch_ind),  max(s.Exc_Pitch_ind), ...
            median(s.Exc_RollR_ind),  min(s.Exc_RollR_ind),  max(s.Exc_RollR_ind));
        fprintf('   Raw rate,  independent noise: Roll %.2e [%.2e, %.2e] | Pitch %.2e [%.2e, %.2e] | RollR %.2e [%.2e, %.2e]\n', ...
            median(s.Raw_Roll_ind),   min(s.Raw_Roll_ind),   max(s.Raw_Roll_ind), ...
            median(s.Raw_Pitch_ind),  min(s.Raw_Pitch_ind),  max(s.Raw_Pitch_ind), ...
            median(s.Raw_RollR_ind),  min(s.Raw_RollR_ind),  max(s.Raw_RollR_ind));
    end

    h  = results.True_Fault==1;
    e  = results.True_Fault==2;
    a  = results.True_Fault==3;
    rr = results.True_Fault==4;
    g  = cfg.gap_ratio;
    below = @(col, grp) median(results.(col)(grp)) < g*median(results.(col)(h));
    leak  = @(col, grp) abs(median(results.(col)(grp)) - median(results.(col)(h))) < 0.1*median(results.(col)(h));

    fprintf('\nCHECKS (jam median must be below %.1f x healthy median):\n', g);
    fprintf('  Aileron-jam   Exc_Roll_ind ............ %s\n', passfail(below('Exc_Roll_ind',  a)));
    fprintf('  Elevator-jam  Exc_Pitch_ind ........... %s\n', passfail(below('Exc_Pitch_ind', e)));
    fprintf('  Rudder-jam    Exc_RollR_ind ........... %s\n', passfail(below('Exc_RollR_ind', rr)));
    fprintf('  Aileron-jam   Raw_Roll_ind ............ %s\n', passfail(below('Raw_Roll_ind',  a)));
    fprintf('  Elevator-jam  Raw_Pitch_ind ........... %s\n', passfail(below('Raw_Pitch_ind', e)));
    fprintf('  Rudder-jam    Raw_RollR_ind ........... %s\n', passfail(below('Raw_RollR_ind', rr)));
    fprintf('LEAK CHECKS (aileron-jam must look like healthy in the rudder window):\n');
    fprintf('  Ail-jam Exc_RollR_ind ~ healthy ....... %s\n', passfail(leak('Exc_RollR_ind', a)));
    fprintf('  Ail-jam Raw_RollR_ind ~ healthy ....... %s\n', passfail(leak('Raw_RollR_ind', a)));
    fprintf('OTHER:\n');
    fprintf('  No NaN in Sideslip .................... %s\n', passfail(~any(isnan(results.Sideslip_Feature))));
    fprintf('  No NaN in excitation features ......... %s\n', passfail(~any(isnan([results.Exc_Roll_ind results.Exc_Pitch_ind results.Exc_RollR_ind results.Raw_Roll_ind results.Raw_Pitch_ind results.Raw_RollR_ind]),'all')));
    fprintf('  Crash rate <= 5%% ...................... %s\n', passfail(n_crashed/n_attempts <= 0.05));
    fprintf('====================================\n');
end

if strcmp(MODE,'healthycal')
    S = [results.PitchStat results.RollStat results.YawStat];
    mx = max(S,[],1); mu = mean(S,1); sd = std(S,0,1);
    fprintf('\n===== HEALTHY CALIBRATION (n=%d) =====\n', valid_runs);
    fprintf('chan     mean        std         max         suggested = max(1.5*max, mean+5std)\n');
    ch = {'pitch','roll','yaw'};
    for k = 1:3
        fprintf('%-6s  %.3e   %.3e   %.3e   %.3e\n', ch{k}, mu(k), sd(k), mx(k), max(1.5*mx(k), mu(k)+5*sd(k)));
    end
    fprintf('Thresholds only affect the alert columns. Stats are saved, so\n');
    fprintf('you can apply new thresholds offline without regenerating.\n');
    fprintf('======================================\n');
end

% =========================================================================
function res = ekf_residuals(u, y, y_trim, Ad, Bd, C, D, Q, R)
    n = size(Ad,1); N = size(u,2); u_trim = u(:,1);
    x = zeros(n,1); P = eye(n); res = zeros(size(C,1), N);
    for k = 1:N
        du = u(:,k) - u_trim; dy = y(:,k) - y_trim;
        xp = Ad*x + Bd*du; Pp = Ad*P*Ad' + Q;
        r = dy - (C*xp + D*du);
        S = C*Pp*C' + R; K = Pp*C'/S;
        x = xp + K*r; P = (eye(n) - K*C)*Pp;
        res(:,k) = r;
    end
end

function s = passfail(tf)
    if tf, s = 'PASS'; else, s = 'FAIL'; end
end