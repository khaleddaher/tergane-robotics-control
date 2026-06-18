% --- TERGANE: CLOSED LOOP CONTROLLER (CLOSEDLOOP MODE) ---
clc; delete(serialportfind); close all;

% ==========================================
% USER CONTROLS
% ==========================================
TARGET_JOINT = 'elbow';         % 'base' 'shoulder' 'elbow' 'wrist' 'grip'
RUN_TIME_SEC = 4;

% CLOSEDLOOP mode settings
TARGET_DEGREES  = 93 ; % Input target strictly in Degrees (Matches Simulink Step block)
CONTROLLER_NAME = 'raw';       % 'raw' or name of PID object in workspace

% Convert Degrees to Volts for the ESP32 payload (Matches Simulink 3.3/360 Gain block)
TARGET_VOLTAGE = TARGET_DEGREES * (3.3 / 360.0);
% ==========================================

% Joint routing and parameter assignment
switch lower(TARGET_JOINT)
  case 'base'
    SENSOR_INDEX = 1; MOTOR_INDEX = 1;
    KP = 106.8; KI = 11.63; KD = 0; N = 100;
    FF_STICTION = 0; DEADBAND_V = 0;
    NUM = [142.9]; DEN = [1, 130.8, 2351, 0];
  case 'shoulder'
    SENSOR_INDEX = 2; MOTOR_INDEX = 2;
    KP = 56.76; KI = 16.49; KD = 0; N = 285.7070;
    FF_STICTION = 0; DEADBAND_V = 0;
    NUM = [5.353]; DEN = [1, 16.84, 101.3, 26.23];
  case 'elbow'
    SENSOR_INDEX = 3; MOTOR_INDEX = 3;
    KP = 177.4;  KI = 30;  KD = 0;  N = 457.1300;
    FF_STICTION = 0; DEADBAND_V = 0;
    NUM = [185.2]; DEN = [1, 157.3, 3145, 180.4];
  case 'wrist'
    SENSOR_INDEX = 4; MOTOR_INDEX = 4;
    KP = 87.31; KI = 8.258; KD = 0; N = 5.9470;
    FF_STICTION = 0; DEADBAND_V = 0;
    NUM = [645.4]; DEN = [1, 480.3, 1.013e04, 0];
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
initial_abs_rad = NaN;

% Wait for first valid packet to get current absolute angle
t_init = tic;
% --- SYNC & INITIAL STATE ---
disp('Reading initial position...');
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
      initial_abs_volts = double(voltages(SENSOR_INDEX));  % absolute volts from ESP32
    end
    rxBuf = rxBuf(31:end);
  end
end

if isnan(initial_abs_volts)
  error('Could not read initial position from ESP32. Check connection.');
end

fprintf('Initial absolute voltage: %.4f V\n', initial_abs_volts);

% ── Compute ABSOLUTE setpoint = current position + relative target ────────────
ABSOLUTE_SETPOINT = initial_abs_volts + TARGET_VOLTAGE;
fprintf('Relative target:  %.1f Degrees (%.4f V)\n', TARGET_DEGREES, TARGET_VOLTAGE);
fprintf('Absolute setpoint: %.4f V (sending this to ESP32)\n', ABSOLUTE_SETPOINT);


% Load PID gains
if strcmpi(CONTROLLER_NAME, 'raw')
  Kp = KP; Ki = KI; Kd = KD; filter_n = N;
  fprintf('Mode: CLOSED LOOP | Gains: raw defaults\n');
else
  C = evalin('base', CONTROLLER_NAME);
  Kp = C.Kp; Ki = C.Ki; Kd = C.Kd; 
  if isprop(C, 'FilterCoefficient'), filter_n = C.FilterCoefficient; else filter_n = N; end
  fprintf('Mode: CLOSED LOOP | Gains from "%s"\n', CONTROLLER_NAME);
end
fprintf('Target: %.1f Deg | Joint: %s\n', TARGET_DEGREES, upper(TARGET_JOINT));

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

% Send initial command
% CLOSEDLOOP: [0xAA][0x01][uint8 joint_idx][F32 sp][F32 kp][F32 ki][F32 kd][F32 ff][F32 db][F32 N][CRC] -> 32 bytes total
sp_byte = typecast(single(ABSOLUTE_SETPOINT), 'uint8');
kp_byte = typecast(single(Kp), 'uint8');
ki_byte = typecast(single(Ki), 'uint8');
kd_byte = typecast(single(Kd), 'uint8');
ff_byte = typecast(single(FF_STICTION), 'uint8');
db_byte = typecast(single(DEADBAND_V), 'uint8');
n_byte  = typecast(single(filter_n), 'uint8');
joint_idx = uint8(SENSOR_INDEX - 1); % 0-indexed for ESP32
payload = [uint8(1), joint_idx, sp_byte, kp_byte, ki_byte, kd_byte, ff_byte, db_byte, n_byte];
pkt = [uint8(170), payload, calcCRC8(payload)];
write(esp32, pkt, 'uint8');
% Debug: print exactly what we're sending
fprintf('Sending CL packet: mode=0x01 joint=%d sp=%.3f Kp=%.1f\n', ...
  joint_idx, ABSOLUTE_SETPOINT, Kp);

disp('Running... Recording data...');

% ── Recording loop ────────────────────────────────────────────────────────────
% ── Recording loop ────────────────────────────────────────────────────────────
timeData = []; posData = []; effortData = []; % <-- Changed variable name
crcFails = 0;
rxBuf    = uint8([]);
startTime = tic;
initial_pos = NaN;

while toc(startTime) < RUN_TIME_SEC

  % Drain serial into rolling buffer
  n = esp32.NumBytesAvailable;
  if n > 0
    rxBuf = [rxBuf, read(esp32, n, 'uint8')];
  end

  % Parse all complete 30-byte packets (UPDATED FOR PWM)
  while numel(rxBuf) >= 30
    idx = find(rxBuf == 0xBB, 1);
    if isempty(idx), rxBuf = uint8([]); break; end
    if idx > 1, rxBuf = rxBuf(idx:end); end
    if numel(rxBuf) < 30, break; end

    payload = rxBuf(2:29); % Now 28 bytes long
    crcByte = rxBuf(30);

    if calcCRC8(payload) == crcByte
      voltages = typecast(uint8(payload(1:16)), 'single');  
      raw_micros = typecast(uint8(payload(17:20)), 'uint32');
      pwms = typecast(uint8(payload(21:28)), 'int16'); % <-- Extract PWMs
      
      hardwareTime = double(raw_micros) / 1e6;
      current_pos = double(voltages(SENSOR_INDEX));
      current_pwm = double(pwms(SENSOR_INDEX)); % <-- Get specific joint PWM

      if isnan(initial_pos), initial_pos = current_pos; end
      zeroed_pos = current_pos - initial_abs_volts; 

      timeData = [timeData, hardwareTime];
      posData  = [posData,  zeroed_pos];
      effortData = [effortData, current_pwm]; % <-- Store real hardware PWM

      % Resend gains every loop in case of packet loss
      if mod(length(timeData), 20) == 0  
        write(esp32, pkt, 'uint8');
      end

    else
      crcFails = crcFails + 1;
    end
    rxBuf = rxBuf(31:end); % Advance past the 30-byte packet
  end

  pause(0.001);
end

% Stop
sp_zero = typecast(single(0), 'uint8');
kp_zero = typecast(single(0), 'uint8');
joint_idx = uint8(SENSOR_INDEX - 1);
payload = [uint8(1), joint_idx, sp_zero, kp_zero, kp_zero, kp_zero, kp_zero, kp_zero, zeros(1, 2, 'uint8')];
stop_pkt = [uint8(170), payload, calcCRC8(payload)];
write(esp32, stop_pkt, 'uint8');
delete(esp32);

fprintf('CRC failures: %d / %d\n', crcFails, length(posData)+crcFails);

% Zero hardware timeline
if ~isempty(timeData)
  timeData = timeData - timeData(1);
end

% ── Plots ─────────────────────────────────────────────────────────────────────
fig_name_pos1 = sprintf('TERGANE | %s | POSITION | Tgt: %.1f Deg', upper(TARGET_JOINT), TARGET_DEGREES);
figure('Name', fig_name_pos1, 'Color', 'w', 'WindowState', 'maximized');

    % --- NEW: Calculate both Position AND Control Effort Theory ---
    try
      % Manually define the Transfer Function here
      sys_tf = tf(NUM, DEN);
      
      % --- NONLINEAR THEORETICAL SIMULATION ---
      % Perfectly mimics the Simulink Scope with Saturation and Back-Calculation!
      dt_sim = 0.002; % High resolution simulation
      t_th = (0:dt_sim:RUN_TIME_SEC)';
      
      % FATAL CRASH FIX: Convert the tf model to State-Space before discretization!
      sys_ss = ss(sys_tf);
      sys_d = c2d(sys_ss, dt_sim, 'zoh');
      
      y_th_v = zeros(size(t_th));
      u_th = zeros(size(t_th));
      x = zeros(size(sys_d.A,1), 1);
      int_err = 0;
      prev_e = TARGET_VOLTAGE; % Initialize error properly to avoid D-kick
      
      for k = 1:length(t_th)
          y_k = sys_d.C * x;
          y_th_v(k) = y_k;
          
          e = (TARGET_VOLTAGE - y_k);
          
          % --- PURE PID TERMS (Matches Simulink Clean Math) ---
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
          
          % Anti-Windup: Clamping (Prevents Integrator Poisoning)
          if Ki > 0.0001
              is_sat = (u_raw > 15 && e > 0) || (u_raw < -15 && e < 0);
              if ~is_sat
                  int_err = int_err + Ki * e * dt_sim;
              end
          else
              int_err = 0;
          end
      end
      
      % Normalize output to act like 'step()' so plot logic remains pristine
      if TARGET_VOLTAGE ~= 0
          y_th = y_th_v / TARGET_VOLTAGE;
      else
          y_th = y_th_v;
      end
      
      has_tf = true;
    catch
      has_tf = false;
      warning('TF or Controller not found — skipping theory overlay.');
    end

  % --- FIGURE 1: POSITION ---
  posData_deg = posData * (360.0 / 3.3);
  
  hold on; grid on;
  plot([0 timeData(end)], [TARGET_DEGREES TARGET_DEGREES], 'k-', 'LineWidth', 1.5, 'DisplayName', 'Target');
  if has_tf
    plot(t_th, y_th * TARGET_DEGREES, 'b--', 'LineWidth', 2, 'DisplayName', 'Theory');
  end
  plot(timeData, posData_deg, 'r-', 'LineWidth', 2.5, 'DisplayName', 'Hardware');
  
  title(sprintf('[%s] Position Response | Target: %.1f Degrees | Kp=%.3f Ki=%.3f Kd=%.3f N=%.1f', ...
    upper(TARGET_JOINT), TARGET_DEGREES, Kp, Ki, Kd, filter_n), 'Interpreter', 'none');
  ylabel('Joint Position (Degrees)'); xlabel('Time (s)'); 
  legend('Location','southeast');
  y_margin = max(5, abs(TARGET_DEGREES) * 0.2);
  ylim([min(0, TARGET_DEGREES) - y_margin, max(0, TARGET_DEGREES) + y_margin]);
  hold off;
  
  
  % --- FIGURE 2: CONTROL EFFORT ---
  fig_name_eff2 = sprintf('TERGANE | %s | EFFORT | Tgt: %.1f Deg', upper(TARGET_JOINT), TARGET_DEGREES);
  figure('Name', fig_name_eff2, 'Color', 'w', 'WindowState', 'maximized');
  hold on; grid on;
  
  % Plot Theoretical Effort (already in Volts)
  if has_tf
      u_th_clipped = max(min(u_th, 15.0), -15.0);
      plot(t_th, u_th_clipped, 'b--', 'LineWidth', 2, 'DisplayName', 'Theory V');
  end

  % Plot Hardware Effort (convert PWM → Volts, flip sign for inverted joints)
  effort_v15 = effortData * (15.0 / 255.0);
  plot(timeData, effort_v15, 'g-', 'LineWidth', 2, 'DisplayName', 'Hardware V');
  
  title('Control Effort (Motor Voltage)');
  xlabel('Time (s)'); ylabel('Motor Voltage (-15V to 15V)');
  
  yline(0, 'k-', 'LineWidth', 1);
  yline(15.0, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Saturation (15V)');
  yline(-15.0, 'r--', 'LineWidth', 1.5);
  ylim([-16 16]); 
  legend('Location', 'northeast');
  hold off;

  % --- EXPORT CLOSED-LOOP DATA FOR SYSTEM ID ---
  disp('Packaging closed-loop data...');
  dt_avg = mean(diff(timeData));
  u_target = TARGET_DEGREES * ones(size(timeData(:))); 
  y_pos = posData(:) * (360.0 / 3.3);
  Data_CL = iddata(y_pos, u_target, dt_avg);
  Data_CL.InputName  = 'Reference Target'; 
  Data_CL.InputUnit  = 'Degrees';
  Data_CL.OutputName = 'Joint Angle';  
  Data_CL.OutputUnit = 'Degrees';
  % Auto-generate variable name (e.g., 'wrist70degrees', 'elbow_n50degrees')
  deg_val = abs(TARGET_DEGREES);
  if TARGET_DEGREES < 0
      deg_str = sprintf('n%g', deg_val);  % 'n' prefix for negative
  else
      deg_str = sprintf('%g', deg_val);
  end
  deg_str = strrep(deg_str, '.', '_');
  save_name = sprintf('%s%sdegrees', lower(TARGET_JOINT), deg_str);
  % Push to workspace explicitly
  assignin('base', save_name, Data_CL); 
  disp('--- SUCCESS ---');
  fprintf('Closed-loop data saved to workspace as "%s".\n', save_name);
% --- PERFORMANCE METRICS EXPORT ---
  % Run this at the end of closed-loop to print a text summary
  disp(' ');
  disp('====================================');
  disp('     TERGANE DIAGNOSTIC SUMMARY     ');
  disp('====================================');
  fprintf('Joint Tested    : %s\n', upper(TARGET_JOINT));
  
  % --- Print the Plant Model (TF) ---
  if has_tf
      fprintf('Plant Model (TF): Hardcoded (302.1/15) / (s^3 + 25.58s^2 + 324.9s)\n');
  else
      fprintf('Plant Model (TF): NONE LOADED\n');
  end
  
  fprintf('Target          : %.1f Degrees\n', TARGET_DEGREES);
  fprintf('PID Gains       : Kp=%.3f | Ki=%.3f | Kd=%.3f\n', Kp, Ki, Kd);
  fprintf('Final Position  : %.1f Degrees\n', posData_deg(end));
  
  steady_err = TARGET_DEGREES - posData_deg(end);
  fprintf('Steady Error    : %.2f Degrees\n', steady_err);
  
  max_overshoot = max(0, max(posData_deg) - TARGET_DEGREES);
  fprintf('Max Overshoot   : %.2f Degrees\n', max_overshoot);
  
  fprintf('Peak Voltage Effort : %.2f V\n', max(abs(effortData)) * (15.0 / 255.0));
  
  % Calculate average output voltage over the last 0.5 seconds to find holding stiction
  samples_to_average = min(length(effortData), floor(0.5 / dt_avg));
  steady_volts = mean(effortData(end-samples_to_average:end)) * (15.0 / 255.0);
  fprintf('Steady State Effort : %.2f V (Holding effort)\n', steady_volts);
  
  fprintf('CRC Failures    : %d\n', crcFails);
  disp('====================================');
  disp(' ');