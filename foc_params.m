%% foc_params.m
%  Parameters for sensored (quadrature encoder) FOC of a PMSM / BLDC motor on
%     - TI LAUNCHXL-F280025C  (C2000, 100 MHz, ePWM + 12-bit ADC + eQEP)
%     - TI DRV8353RS-EVM      (DRV8353RS gate driver, CSD19532Q5B FETs,
%                              3 x low-side shunts + CSA, SPI configurable)
%
%  Every hardware number below is written the way the firmware sees it
%  (TBPRD counts, dead-band counts, ADC counts, eQEP counts), so the same
%  numbers carry straight over to Code Composer Studio / C2000Ware.
%
%  Run this script before simulating (build_foc_model.m calls it for you).
%  Everything lives in ONE struct "P", which the MATLAB Function blocks
%  receive as a parameter.
%
%  Items marked  [VERIFY]  should be checked against your own hardware /
%  motor datasheet before you quote results in the thesis.

clear P

%% ======================= 1. MOTOR =====================================
% Default: Teknic M-2310P-LN-04K (the motor TI ships with its C2000
% motor-control kits; 4000-count encoder). Values are those in TI
% MotorControl SDK user_mtr1.h for "Teknic_M2310PLN04K".  [VERIFY]
% Replace with your own motor (Ld ~= Lq is supported, i.e. IPMSM).
P.mot.pp      = 4;                    % pole pairs
P.mot.Rs      = 0.381334811;          % phase (line-to-neutral) resistance  [ohm]
P.mot.Ld      = 0.000169791776;       % d-axis inductance                   [H]
P.mot.Lq      = 0.000169791776;       % q-axis inductance                   [H]
P.mot.flux_VpHz = 0.0398557819;       % TI "rated flux" [V/Hz]
P.mot.psi     = P.mot.flux_VpHz/(2*pi);   % PM flux linkage (peak, per phase) [Wb]
P.mot.J       = 7.06e-6;              % rotor inertia (0.001 oz-in-s^2)      [kg m^2]
P.mot.J_load  = 0;                    % extra coupled inertia (coupling/load)[kg m^2]
P.mot.B       = 2e-5;                 % viscous friction          [N m s/rad] [VERIFY]
P.mot.Tc      = 3e-3;                 % Coulomb friction          [N m]       [VERIFY]
P.mot.w_eps   = 0.5;                  % smoothing speed for Coulomb friction [rad/s]
P.mot.thm0    = 1.0;                  % initial rotor angle (unknown to controller) [rad mech]
P.mot.Kt      = 1.5*P.mot.pp*P.mot.psi;   % torque constant (amplitude-invariant) [N m/A_peak]
P.mot.I_rated = 7.1;                  % continuous current  [A rms]
P.mot.rpm_max = 5000;

%% ======================= 2. POWER STAGE: DRV8353RS-EVM ================
P.inv.Vdc     = 24;                   % DC-bus voltage [V] (EVM: 9-95 V)
P.inv.Rds_on  = 4.9e-3;               % CSD19532Q5B on-resistance   [ohm]  [VERIFY]
P.inv.Vf      = 0.8;                  % body-diode forward drop      [V]    [VERIFY]
P.inv.Rsh     = 0.007;                % low-side shunt (EVM)          [ohm]
%   (7 mohm follows from TI's SDK scaling for this EVM:
%    full-scale current 47.14 A at CSA gain 10 V/V -> 3.3/47.14/10 = 7 mohm)

% ---- Dead time --------------------------------------------------------
% ePWM dead-band module (Active-High-Complementary, RED = FED) in TBCLK
% counts, and the DRV8353 internal dead time (DEAD_TIME bits: 50/100/200/400 ns).
% In 6x-PWM mode the bridge sees the LARGER of the two.   [VERIFY on scope]
P.inv.DB_counts   = 20;               % MCU dead band (RED = FED) [TBCLK counts]
P.inv.Td_drv      = 100e-9;           % DRV8353 DEAD_TIME setting [s] (default 100 ns)

%% ======================= 3. F280025C ePWM =============================
P.pwm.TBCLK   = 100e6;                % EPWMCLK = SYSCLK = 100 MHz
P.pwm.fpwm    = 20e3;                 % switching frequency [Hz]
P.pwm.TBPRD   = round(P.pwm.TBCLK/(2*P.pwm.fpwm));   % up-down count -> 2500
P.pwm.Ts      = 2*P.pwm.TBPRD/P.pwm.TBCLK;            % PWM period = ISR period [s]
P.pwm.dmin    = 0.00;                 % duty clamp (high-side on-time fraction)
P.pwm.dmax    = 0.94;                 % keeps >= 3 us of low-side ON around CTR=0
                                      % so the low-side shunt CSA can settle before SOC
% Action qualifier used in the model (and to replicate in CCS):
%   CTR = CMPA counting up   -> EPWMxA HIGH
%   CTR = CMPA counting down -> EPWMxA LOW
% => high-side pulse centred on CTR = TBPRD,  duty d = 1 - CMPA/TBPRD
% => all low-sides ON around CTR = 0, which is where the ADC is triggered (SOCA @ CTR=0)
P.inv.Td_mcu  = P.inv.DB_counts/P.pwm.TBCLK;
P.inv.Td      = max(P.inv.Td_mcu, P.inv.Td_drv);      % effective dead time [s]

%% ======================= 4. CURRENT / VOLTAGE SENSING =================
P.adc.bits      = 12;
P.adc.Vref      = 3.3;                % ADC VREFHI [V]
P.adc.counts    = 2^P.adc.bits;       % 4096
P.adc.csa_gain  = 10;                 % DRV8353 CSA gain (SPI: 5/10/20/40 V/V)
P.adc.Vbias     = P.adc.Vref/2;       % CSA output at zero current (VREF/2)
P.adc.csa_sign  = +1;                 % +1: ADC rises for current flowing INTO the motor
                                      % (check once on hardware; flip here AND in firmware)
P.adc.V_per_A   = P.adc.csa_gain*P.inv.Rsh;                      % 0.07 V/A
P.adc.A_per_count = (P.adc.Vref/P.adc.counts)/P.adc.V_per_A;     % 11.5 mA / count
P.adc.I_fullscale = (P.adc.Vref/2)/P.adc.V_per_A;                % +-23.6 A
P.adc.Vdc_fullscale = 132.7979508;    % EVM bus divider full scale [V] (TI SDK)
P.adc.Vdc_per_count = P.adc.Vdc_fullscale/P.adc.counts;
P.adc.offset_err = [6; -4; 3];        % per-phase CSA/ADC offset error [counts]
                                      % (non-zero on purpose: the firmware calibrates it out)
P.adc.noise_lsb  = 0.7;               % ADC + CSA noise [LSB rms] (0 = noise-free)

%% ======================= 5. eQEP / ENCODER ============================
P.qep.lines   = 1000;                 % encoder lines per rev
P.qep.CPR     = 4*P.qep.lines;        % quadrature counts per rev (QPOSMAX+1) = 4000

%% ======================= 6. CONTROLLER (runs in the ADC ISR) ==========
Ts = P.pwm.Ts;
% --- start-up sequence (same as TI's labs: offset cal -> align -> run)
P.ctl.T_offset   = 0.05;              % ADC offset calibration window [s] (PWM at 50 %)
P.ctl.T_align    = 0.30;              % d-axis alignment time [s]
P.ctl.T_align_ramp = 0.15;            % id ramp-up time during alignment [s]
P.ctl.I_align    = 2.0;               % alignment current [A]
P.ctl.I_trip     = 15.0;              % software over-current trip [A]

% --- current (d/q) PI: pole-zero cancellation, bandwidth fc_cur
P.ctl.fc_cur  = 1000;                 % current-loop bandwidth [Hz]
wc = 2*pi*P.ctl.fc_cur;
P.ctl.Kp_d = P.mot.Ld*wc;   P.ctl.Ki_d = P.mot.Rs*wc;   % [V/A], [V/(A s)]
P.ctl.Kp_q = P.mot.Lq*wc;   P.ctl.Ki_q = P.mot.Rs*wc;
P.ctl.decouple   = 1;                 % 1 = dq cross-coupling + back-EMF feed-forward
P.ctl.theta_comp = 1.5;               % angle advance for PWM/computation delay [periods]

% --- speed loop (decimated)
P.ctl.N_spd   = 10;                   % speed loop every 10 ISRs -> 2 kHz
P.ctl.Tspd    = P.ctl.N_spd*Ts;
P.ctl.fc_wfilt = 300;                 % 1st-order LPF on eQEP (M-method) speed [Hz]
P.ctl.fc_spd  = 40;                   % speed-loop bandwidth [Hz]
Jt = P.mot.J + P.mot.J_load;
ws = 2*pi*P.ctl.fc_spd;
P.ctl.Kp_w = Jt*ws/P.mot.Kt;          % [A/(rad/s)]
P.ctl.Ki_w = P.ctl.Kp_w*ws/4;         % [A/rad]
P.ctl.Iq_max  = 5.0;                  % torque-current limit [A]
P.ctl.rpm_slew = 6000;                % speed-reference slew rate [rpm/s]

% --- dead-time compensation hook (OFF = uncompensated baseline)
P.dtc.enable = 0;                     % 1 = conventional sign(i) feed-forward
P.dtc.Td     = P.inv.Td;              % dead time assumed by the compensator [s]
P.dtc.Vf_comp = 0;                    % extra voltage compensated [V] (e.g. diode/FET drop)
P.dtc.i_th   = 0.15;                  % linear zone around i = 0 [A] (avoids chatter)

%% ======================= 7. SIMULATION ================================
P.sim.Nout    = 10;                   % plant output samples per PWM period (5 us)
P.sim.Tplant  = Ts/P.sim.Nout;
P.sim.dt_dead = 20e-9;                % integration step inside dead-time segments [s]
P.sim.dt_max  = 5e-6;                 % max integration step elsewhere [s]
P.sim.Tstop   = 1.4;

% --- test profile: speed reference [rpm] and load torque [N m] vs time
P.ref.t_spd   = [0   0.40  0.4001  1.00  1.0001  P.sim.Tstop];
P.ref.rpm     = [0   0     1000    1000  3000    3000];
P.ref.t_load  = [0   0.70  0.7001  P.sim.Tstop];
P.ref.TL      = [0   0     0.10    0.10];

% --- post-processing window (steady state: 1000 rpm, 0.1 N m load)
P.post.win    = [0.88 0.98];          % [s] used for locus, FFT/THD, v-error plots

clear Ts wc Jt ws

fprintf('foc_params: TBPRD=%d  Ts=%.1f us  Td=%.0f ns  I_FS=+-%.2f A  CPR=%d\n', ...
    P.pwm.TBPRD, P.pwm.Ts*1e6, P.inv.Td*1e9, P.adc.I_fullscale, P.qep.CPR);
fprintf('           Kp_dq=%.3f V/A  Ki_dq=%.0f V/As  Kp_w=%.4f A/(rad/s)  Ki_w=%.3f A/rad\n', ...
    P.ctl.Kp_q, P.ctl.Ki_q, P.ctl.Kp_w, P.ctl.Ki_w);
