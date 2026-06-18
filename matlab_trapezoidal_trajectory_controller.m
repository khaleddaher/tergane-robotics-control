% --- TERGANE: TRAPEZOIDAL TRAJECTORY CLOSED-LOOP CONTROLLER ---
clc; delete(serialportfind);close all;

% ==========================================
% USER CONTROLS
% ==========================================
TARGET_JOINT    = 'wrist';      % 'base' 'shoulder' 'elbow' 'wrist' 'grip'
TARGET_DEGREES  = 3;          % Final target in Degrees
CONTROLLER_NAME = 'raw';        % 'raw' or name of PID object in workspace

% --- Trapezoidal Trajectory Settings ---
TRAJ_END_TIME   = 2.67;          % Total trajectory time (seconds)
TRAJ_PEAK_VEL   = 1 / TRAJ_END_TIME * 1.5;  % Normalized peak velocity (auto-calculated)

% Extra hold time after trajectory completes to observe settling
HOLD_TIME_SEC   = 1.0;
RUN_TIME_SEC    = TRAJ_END_TIME + HOLD_TIME_SEC;

% Convert Degrees to Volts for the ESP32 payload (Matches Simulink 3.3/360 Gain block)
TARGET_VOLTAGE = TARGET_DEGREES * (3.3 / 360.0);

% ==========================================

% Joint routing and parameter assignment
switch lower(TARGET_JOINT)
  case 'base'
    SENSOR_INDEX = 1; MOTOR_INDEX = 1;
    KP = 115.929311299854; KI = 13.5717061940131; KD = 0; N = 100;
    FF_STICTION = 0; DEADBAND_V = 0;
    NUM = [142.9]; DEN = [1, 130.8, 2351, 0];
  case 'shoulder'
    SENSOR_INDEX = 2; MOTOR_INDEX = 2;
    KP = 45.9424; KI = 30.4600; KD = 2.1967; N = 285.7070;
    FF_STICTION = 0; DEADBAND_V = 0;
    NUM = [5.353]; DEN = [1, 16.84, 101.3, 26.23];
  case 'elbow'
    SENSOR_INDEX = 3; MOTOR_INDEX = 3;
    KP = 80.0030;  KI = 57.4640;  KD = 2.2487;  N = 457.1300;
    FF_STICTION = 0; DEADBAND_V = 0;
    NUM = [66.01]; DEN = [1, 39.15, 1281, 0];
  case 'wrist'
    SENSOR_INDEX = 4; MOTOR_INDEX = 4;
    KP = 75.7172; KI = 57.5026; KD = 2.0452; N = 5.9470;
    FF_STICTION = 0; DEADBAND_V = 0;
    NUM = [51.5213]; DEN = [1, 77.3108, 822.36842, 0];
  case 'grip'
    SENSOR_INDEX = 1; MOTOR_INDEX = 5;
    KP = 50; KI = 0; KD = 0; N = 100;
    FF_STICTION = 0; DEADBAND_V = 0;
    NUM = [1]; DEN = [1, 1, 1, 1];
  otherwise
    error('Unknown joint.');
end

% Serial setup
esp32 = serialport("COM8", 500000);
esp32.Timeout = 0.05;
flush(esp32);

% ── BEFORE sending any command, read current absolute position ────────────────
fprintf('Reading initial position...\n');
flush(esp32);
rxBuf = uint8([]);
initial_abs_volts = NaN;

t_sync = tic;
while toc(t_sync) < 0.5
  if esp32.NumBytesAvailable > 0
    rxBuf = [rxBuf, read(esp32, esp32.NumBytesAvailable, 'uint8')];
  end
  while numel(rxBuf) >= 30
    idx = find(rxBuf == 0xBB, 1);
    if isempty(idx), rxBuf = uint8([]); break; end
    if idx > 1, rxBuf = rxBuf(idx:end); end
    if numel(rxBuf) < 30, break; end
    payload = rxBuf(2:29);
    crcByte = rxBuf(30);
    if calcCRC8(payload) == crcByte
      voltages = typecast(uint8(payload(1:16)), 'single');
      initial_abs_volts = double(voltages(SENSOR_INDEX));
    end
    rxBuf = rxBuf(31:end);
  end
  pause(0.005);
end

if isnan(initial_abs_volts)
  error('Could not read initial position from ESP32. Check connection.');
end

fprintf('Initial absolute voltage: %.4f V\n', initial_abs_volts);

% ── Load PID gains ───────────────────────────────────────────────────────────
if strcmpi(CONTROLLER_NAME, 'raw')
  Kp = KP;
  Ki = KI;
  Kd = KD;
  filter_n = N;
  fprintf('Mode: TRAPEZOIDAL CLOSED LOOP | Gains: raw defaults\n');
else
  C = evalin('base', CONTROLLER_NAME);
  Kp = C.Kp;
  Ki = C.Ki;
  Kd = C.Kd;
  if isprop(C, 'FilterCoefficient'), filter_n = C.FilterCoefficient; else filter_n = N; end
  fprintf('Mode: TRAPEZOIDAL CLOSED LOOP | Gains from "%s"\n', CONTROLLER_NAME);
end

fprintf('Target: %.1f Deg | Traj Time: %.1f s | Joint: %s\n', ...
  TARGET_DEGREES, TRAJ_END_TIME, upper(TARGET_JOINT));

% CRC8
function crc = calcCRC8(data)
  crc = uint8(0);
  for i = 1:numel(data)
    crc = bitxor(crc, uint8(data(i)));
    for j = 1:8
      if bitand(crc, uint8(0x80))
        crc = bitxor(bitshift(crc, 1), uint8(0x07));
      else
        crc = bitshift(crc, 1);
      end
    end
  end
end

% ── Trapezoidal Trajectory Generator (Normalized 0→1) ────────────────────────
% Returns normalized position (0 to 1) at time t, given end_time and peak_vel.
% Uses symmetric accel/decel phases. Identical math to Simulink block.
function pos = trapezoidalProfile(t, end_time, peak_vel)
  D = 1;  % Normalized distance
  T = end_time;
  V = peak_vel;

  % Acceleration time (symmetric: t_accel = t_decel)
  t_a = T - D / V;
  a = V / t_a;  % Acceleration magnitude

  if t <= 0
    pos = 0;
  elseif t < t_a
    % Phase 1: Accelerating
    pos = 0.5 * a * t^2;
  elseif t < (T - t_a)
    % Phase 2: Cruising at peak velocity
    pos = 0.5 * a * t_a^2 + V * (t - t_a);
  elseif t < T
    % Phase 3: Decelerating
    dt3 = t - (T - t_a);
    pos = D - 0.5 * a * (t_a - dt3)^2;
  else
    % Phase 4: Trajectory complete, hold final position
    pos = D;
  end
end

% ── Send INITIAL command (setpoint = current position, i.e. don't move yet) ──
current_setpoint_v = initial_abs_volts;  % Start at current position
sp_byte  = typecast(single(current_setpoint_v), 'uint8');
kp_byte  = typecast(single(Kp), 'uint8');
ki_byte  = typecast(single(Ki), 'uint8');
kd_byte  = typecast(single(Kd), 'uint8');
ff_byte  = typecast(single(FF_STICTION), 'uint8');
db_byte  = typecast(single(DEADBAND_V), 'uint8');
n_byte   = typecast(single(filter_n), 'uint8');
joint_idx = uint8(SENSOR_INDEX - 1);  % 0-indexed for ESP32

% CLOSEDLOOP: [0xAA][0x01][uint8 joint_idx][F32 sp][F32 kp][F32 ki]
%             [F32 kd][F32 ff][F32 db][F32 N][CRC] -> 32 bytes total
payload = [uint8(1), joint_idx, sp_byte, kp_byte, ki_byte, kd_byte, ff_byte, db_byte, n_byte];
pkt = [uint8(170), payload, calcCRC8(payload)];
write(esp32, pkt, 'uint8');

fprintf('Sending initial CL packet: joint=%d sp=%.3f V Kp=%.1f\n', ...
  joint_idx, current_setpoint_v, Kp);

disp('Running... Trapezoidal trajectory active...');

% ── Recording loop ────────────────────────────────────────────────────────────
timeData    = [];
posData     = [];
effortData  = [];
trajRefData = [];  % Store the trajectory reference for plotting
crcFails    = 0;
rxBuf       = uint8([]);
startTime   = tic;
initial_pos = NaN;
last_send_time = -inf;

while toc(startTime) < RUN_TIME_SEC

  elapsed = toc(startTime);

  % ── Compute current trapezoidal setpoint ──────────────────────────────────
  traj_normalized = trapezoidalProfile(elapsed, TRAJ_END_TIME, TRAJ_PEAK_VEL);
  current_setpoint_v = initial_abs_volts + traj_normalized * TARGET_VOLTAGE;

  % ── Send updated setpoint to ESP32 (every ~8ms to match PID loop) ─────────
  if (elapsed - last_send_time) >= 0.008
    sp_byte = typecast(single(current_setpoint_v), 'uint8');
    payload = [uint8(1), joint_idx, sp_byte, kp_byte, ki_byte, kd_byte, ff_byte, db_byte, n_byte];
    pkt = [uint8(170), payload, calcCRC8(payload)];
    write(esp32, pkt, 'uint8');
    last_send_time = elapsed;
  end

  % Drain serial into rolling buffer
  n = esp32.NumBytesAvailable;
  if n > 0
    rxBuf = [rxBuf, read(esp32, n, 'uint8')];
  end

  % Parse all complete 30-byte packets
  while numel(rxBuf) >= 30
    idx = find(rxBuf == 0xBB, 1);
    if isempty(idx), rxBuf = uint8([]); break; end
    if idx > 1, rxBuf = rxBuf(idx:end); end
    if numel(rxBuf) < 30, break; end

    payload = rxBuf(2:29);
    crcByte = rxBuf(30);

    if calcCRC8(payload) == crcByte
      voltages = typecast(uint8(payload(1:16)), 'single');
      raw_micros = typecast(uint8(payload(17:20)), 'uint32');
      pwms = typecast(uint8(payload(21:28)), 'int16');

      hardwareTime = double(raw_micros) / 1e6;
      current_pos = double(voltages(SENSOR_INDEX));
      current_pwm = double(pwms(SENSOR_INDEX));

      if isnan(initial_pos), initial_pos = current_pos; end
      zeroed_pos = current_pos - initial_abs_volts;

      timeData    = [timeData,    hardwareTime];
      posData     = [posData,     zeroed_pos];
      effortData  = [effortData,  current_pwm];
    else
      crcFails = crcFails + 1;
    end
    rxBuf = rxBuf(31:end);
  end

  pause(0.001);
end

% ── Stop ──────────────────────────────────────────────────────────────────────
sp_zero = typecast(single(0), 'uint8');
kp_zero = typecast(single(0), 'uint8');
joint_idx = uint8(SENSOR_INDEX - 1);
payload = [uint8(1), joint_idx, sp_zero, kp_zero, kp_zero, kp_zero, kp_zero, kp_zero, zeros(1, 2, 'uint8')];
stop_pkt = [uint8(170), payload, calcCRC8(payload)];
write(esp32, stop_pkt, 'uint8');
delete(esp32);

fprintf('CRC failures: %d / %d\n', crcFails, length(posData)+crcFails);

% Zero hardware timeline and calculate precise trajectory reference
if ~isempty(timeData)
  timeData = timeData - timeData(1);
  
  % Evaluate the reference exactly at the hardware timestamps
  % This eliminates plotting artifacts caused by Windows thread sleeping
  trajRefData = zeros(size(timeData));
  for i = 1:length(timeData)
    trajRefData(i) = trapezoidalProfile(timeData(i), TRAJ_END_TIME, TRAJ_PEAK_VEL) * TARGET_VOLTAGE;
  end
end

% ── Theoretical Simulation with Trapezoidal Reference ─────────────────────────
try
  sys_tf = tf(NUM, DEN);
  dt_sim = 0.002;
  t_th = (0:dt_sim:RUN_TIME_SEC)';

  % Convert tf to state-space for discretization
  sys_ss = ss(sys_tf);
  sys_d = c2d(sys_ss, dt_sim, 'zoh');

  y_th_v   = zeros(size(t_th));
  u_th     = zeros(size(t_th));
  ref_th_v = zeros(size(t_th));  % Trapezoidal reference in volts
  x        = zeros(size(sys_d.A, 1), 1);
  int_err  = 0;

  % First step: compute reference to initialize prev_e properly
  ref_0 = trapezoidalProfile(0, TRAJ_END_TIME, TRAJ_PEAK_VEL) * TARGET_VOLTAGE;
  prev_e = ref_0;  % Initialize error to avoid D-kick

  for k = 1:length(t_th)
    y_k = sys_d.C * x;
    y_th_v(k) = y_k;

    % Trapezoidal reference at this time step (in Volts)
    ref_v = trapezoidalProfile(t_th(k), TRAJ_END_TIME, TRAJ_PEAK_VEL) * TARGET_VOLTAGE;
    ref_th_v(k) = ref_v;

    % Error = reference - output
    e = (ref_v - y_k);

    % PID terms
    p_term = Kp * e;
    i_term = int_err;
    d_term = Kd * (e - prev_e) / dt_sim;
    prev_e = e;

    % PID output in VOLTS (matches Simulink P(s) block output)
    u_raw = p_term + i_term + d_term;

    % Saturation at ±15V (matches Simulink Saturation block)
    u_sat = max(min(u_raw, 15), -15);
    u_th(k) = u_raw;

    % Feed VOLTS directly to plant TF (matches Simulink signal flow)
    x = sys_d.A * x + sys_d.B * u_sat;

    % Anti-windup: Clamping (Prevents Integrator Poisoning)
    if Ki > 0.0001
      is_sat = (u_raw > 15 && e > 0) || (u_raw < -15 && e < 0);
      if ~is_sat
        int_err = int_err + Ki * e * dt_sim;
      end
    else
      int_err = 0;
    end
  end

  has_tf = true;
catch
  has_tf = false;
  warning('TF or Controller not found — skipping theory overlay.');
end

% ── FIGURE 1: POSITION ───────────────────────────────────────────────────────
posData_deg = posData * (360.0 / 3.3);
trajRefData_deg = trajRefData * (360.0 / 3.3);

fig_name_pos = sprintf('TERGANE | %s | TRAPEZOIDAL POSITION | Tgt: %.1f Deg', ...
  upper(TARGET_JOINT), TARGET_DEGREES);
figure('Name', fig_name_pos, 'Color', 'w', 'WindowState', 'maximized');
hold on; grid on;

% Plot final target line
plot([0 timeData(end)], [TARGET_DEGREES TARGET_DEGREES], 'k--', 'LineWidth', 1, 'DisplayName', 'Final Target');

% Plot trapezoidal trajectory reference (what the PID is chasing)
plot(timeData, trajRefData_deg, 'm-', 'LineWidth', 2, 'DisplayName', 'Trajectory Ref');

% Plot theoretical response
if has_tf
  ref_th_deg = ref_th_v * (360.0 / 3.3);
  y_th_deg   = y_th_v   * (360.0 / 3.3);
  plot(t_th, y_th_deg, 'b--', 'LineWidth', 2, 'DisplayName', 'Theory');
end

% Plot hardware response
plot(timeData, posData_deg, 'r-', 'LineWidth', 2.5, 'DisplayName', 'Hardware');

title(sprintf('[%s] Trapezoidal Response | Target: %.1f Deg | Traj: %.1f s | Kp=%.3f Ki=%.3f Kd=%.3f N=%.1f', ...
  upper(TARGET_JOINT), TARGET_DEGREES, TRAJ_END_TIME, Kp, Ki, Kd, filter_n), 'Interpreter', 'none');
ylabel('Joint Position (Degrees)');
xlabel('Time (s)');
legend('Location', 'southeast');
y_margin = max(5, abs(TARGET_DEGREES) * 0.2);
ylim([min(0, TARGET_DEGREES) - y_margin, max(0, TARGET_DEGREES) + y_margin]);
hold off;

% ── FIGURE 2: CONTROL EFFORT ─────────────────────────────────────────────────
fig_name_eff = sprintf('TERGANE | %s | EFFORT | Tgt: %.1f Deg', ...
  upper(TARGET_JOINT), TARGET_DEGREES);
figure('Name', fig_name_eff, 'Color', 'w', 'WindowState', 'maximized');
hold on; grid on;

% Plot theoretical effort (already in Volts)
if has_tf
  u_th_clipped = max(min(u_th, 15.0), -15.0);
  plot(t_th, u_th_clipped, 'b--', 'LineWidth', 2, 'DisplayName', 'Theory V');
end

% Plot hardware effort (convert PWM → Volts, flip sign for inverted joints)
effort_v15 = effortData * (15.0 / 255.0);
plot(timeData, effort_v15, 'g-', 'LineWidth', 2, 'DisplayName', 'Hardware V');

title('Control Effort (Motor Voltage)');
xlabel('Time (s)');
ylabel('Motor Voltage (-15V to 15V)');

yline(0, 'k-', 'LineWidth', 1);
yline(15.0, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Saturation (15V)');
yline(-15.0, 'r--', 'LineWidth', 1.5);
ylim([-16 16]);
legend('Location', 'northeast');
hold off;

% ── EXPORT CLOSED-LOOP DATA FOR SYSTEM ID ────────────────────────────────────
disp('Packaging closed-loop data...');
dt_avg = mean(diff(timeData));
u_target = trajRefData_deg(:);  % Use the actual trajectory reference, not a constant
y_pos = posData(:) * (360.0 / 3.3);
Data_CL = iddata(y_pos, u_target, dt_avg);
Data_CL.InputName  = 'Trajectory Reference';
Data_CL.InputUnit  = 'Degrees';
Data_CL.OutputName = 'Joint Angle';
Data_CL.OutputUnit = 'Degrees';

target_str = strrep(num2str(TARGET_DEGREES), '.', '_');
save_name = sprintf('Data_TRAP_%s_Deg', target_str);
assignin('base', save_name, Data_CL);
disp('--- SUCCESS ---');
fprintf('Trapezoidal data saved to workspace as "%s".\n', save_name);

% ── PERFORMANCE METRICS ──────────────────────────────────────────────────────
disp(' ');
disp('====================================');
disp('   TERGANE TRAPEZOIDAL SUMMARY      ');
disp('====================================');
fprintf('Joint Tested     : %s\n', upper(TARGET_JOINT));

if has_tf
  fprintf('Plant Model (TF) : (302.1/15) / (s^3 + 25.58s^2 + 324.9s)\n');
else
  fprintf('Plant Model (TF) : NONE LOADED\n');
end

fprintf('Target           : %.1f Degrees\n', TARGET_DEGREES);
fprintf('Trajectory Time  : %.1f s\n', TRAJ_END_TIME);
fprintf('Peak Velocity    : %.4f (normalized)\n', TRAJ_PEAK_VEL);
fprintf('PID Gains        : Kp=%.3f | Ki=%.3f | Kd=%.3f\n', Kp, Ki, Kd);
fprintf('Final Position   : %.1f Degrees\n', posData_deg(end));

steady_err = TARGET_DEGREES - posData_deg(end);
fprintf('Steady Error     : %.2f Degrees\n', steady_err);

max_overshoot = max(0, max(posData_deg) - TARGET_DEGREES);
fprintf('Max Overshoot    : %.2f Degrees\n', max_overshoot);

fprintf('Peak Voltage     : %.2f V\n', max(abs(effortData)) * (15.0 / 255.0));

samples_to_average = min(length(effortData), floor(0.5 / dt_avg));
if samples_to_average > 0
  steady_volts = mean(effortData(end-samples_to_average+1:end)) * (15.0 / 255.0);
else
  steady_volts = effortData(end) * (15.0 / 255.0);
end
fprintf('Steady Effort    : %.2f V (Holding)\n', steady_volts);

fprintf('CRC Failures     : %d\n', crcFails);
disp('====================================');
disp(' ');