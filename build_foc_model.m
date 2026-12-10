function mdl = build_foc_model(mdl)
%BUILD_FOC_MODEL  Generate the Simulink model for encoder-based FOC on
%  LAUNCHXL-F280025C + DRV8353RS-EVM.
%
%    >> build_foc_model            % creates FOC_F280025C_DRV8353RS_Encoder.slx
%    >> run_foc_sim                % simulate + plots
%
%  Needs only MATLAB + Simulink (no Motor Control Blockset, Simscape or
%  C2000 support package). The algorithm lives in plain .m files that are
%  embedded into MATLAB Function blocks, so the SAME code can be run from
%  a script (foc_script_sim.m) or later moved to an Embedded Coder / C2000
%  model.
%
%  Model structure (all rates are those of the real hardware):
%
%   Speed ref --ZOH(Ts)--+
%                        v
%   ADC counts ---> [F280025C_FOC_ISR] --CMPA--> [Unit Delay Ts] --+
%   eQEP count ---> (runs every Ts = 50 us)     (shadow load @CTR=0) |
%        ^                                                           v
%        |                         Load torque --ZOH--> [ePWM + dead band +
%        |                                               DRV8353RS-EVM bridge +
%        |                                               PMSM + load] (Ts/Nout)
%        |                                                           |
%   [eQEP] <--theta-- RT(Ts) <-- mech ---------------------------------+
%   [CSA + ADC] <--i_abc-- RT(Ts) <-- i_abc -----------------------------+

if nargin < 1, mdl = 'FOC_F280025C_DRV8353RS_Encoder'; end
here = fileparts(mfilename('fullpath'));
addpath(here);
evalin('base', 'foc_params;');           % P in the base workspace

if bdIsLoaded(mdl), close_system(mdl, 0); end
slx = fullfile(here, [mdl '.slx']);
if exist(slx, 'file'), delete(slx); end

new_system(mdl);
open_system(mdl);

% ---------------- solver: fixed-step discrete, single-tasking ------------
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', 'P.sim.Tplant', 'StartTime', '0', 'StopTime', 'P.sim.Tstop');
try, set_param(mdl, 'EnableMultiTasking', 'off'); catch, end
try, set_param(mdl, 'SolverMode', 'SingleTasking'); catch, end
try, set_param(mdl, 'ReturnWorkspaceOutputs', 'on'); catch, end
set_param(mdl, 'PreLoadFcn', 'foc_params;');
set_param(mdl, 'InitFcn', 'if ~exist(''P'',''var''), foc_params; end');

% ======================= references ======================================
add(mdl, 'simulink/Sources/Clock', 'Clock', [20 95 40 115]);
add(mdl, 'simulink/Lookup Tables/1-D Lookup Table', 'Speed_Ref_rpm', [80 80 150 130], ...
    'Table', 'P.ref.rpm', 'BreakpointsForDimension1', 'P.ref.t_spd', 'ExtrapMethod', 'Clip');
add(mdl, 'simulink/Discrete/Zero-Order Hold', 'ZOH_ref', [190 90 225 120], 'SampleTime', 'P.pwm.Ts');
add(mdl, 'simulink/Lookup Tables/1-D Lookup Table', 'Load_Torque_Nm', [80 560 150 610], ...
    'Table', 'P.ref.TL', 'BreakpointsForDimension1', 'P.ref.t_load', 'ExtrapMethod', 'Clip');
add(mdl, 'simulink/Discrete/Zero-Order Hold', 'ZOH_load', [190 570 225 600], 'SampleTime', 'P.sim.Tplant');

% ======================= F280025C controller =============================
ctl = add(mdl, 'simulink/User-Defined Functions/MATLAB Function', 'F280025C_FOC_ISR', [330 60 560 220]);
set_mlfcn(ctl, fullfile(here, 'foc_controller.m'), 'P.pwm.Ts');
add(mdl, 'simulink/Discrete/Unit Delay', 'CMPA_ShadowLoad', [640 70 690 110], ...
    'SampleTime', 'P.pwm.Ts', 'InitialCondition', 'round(P.pwm.TBPRD/2)*ones(3,1)');

% ======================= power stage + motor ============================
plt = add(mdl, 'simulink/User-Defined Functions/MATLAB Function', 'ePWM_DRV8353RS_PMSM', [760 470 1010 640]);
set_mlfcn(plt, fullfile(here, 'pmsm_inverter_plant.m'), 'P.sim.Tplant');

% ======================= sensing (runs at CTR = 0) =======================
add(mdl, 'simulink/Signal Attributes/Rate Transition', 'RT_iabc', [1070 475 1110 505], 'OutPortSampleTime', 'P.pwm.Ts');
add(mdl, 'simulink/Signal Attributes/Rate Transition', 'RT_mech', [1070 540 1110 570], 'OutPortSampleTime', 'P.pwm.Ts');
add(mdl, 'simulink/Signal Attributes/Rate Transition', 'RT_vavg', [1070 605 1110 635], 'OutPortSampleTime', 'P.pwm.Ts');
adc = add(mdl, 'simulink/User-Defined Functions/MATLAB Function', 'DRV8353_CSA_F280025C_ADC', [330 290 560 340]);
set_mlfcn(adc, fullfile(here, 'adc_sense.m'), 'P.pwm.Ts');
add(mdl, 'simulink/Signal Routing/Demux', 'Demux_mech', [1160 530 1165 580], 'Outputs', '3');
qep = add(mdl, 'simulink/User-Defined Functions/MATLAB Function', 'Encoder_eQEP', [330 380 560 420]);
set_mlfcn(qep, fullfile(here, 'eqep_count.m'), 'P.pwm.Ts');

% ---------------- main signal flow ---------------------------------------
wire(mdl, 'Clock/1',             'Speed_Ref_rpm/1');
wire(mdl, 'Speed_Ref_rpm/1',     'ZOH_ref/1');
wire(mdl, 'ZOH_ref/1',           'F280025C_FOC_ISR/3');
wire(mdl, 'Clock/1',             'Load_Torque_Nm/1');
wire(mdl, 'Load_Torque_Nm/1',    'ZOH_load/1');
wire(mdl, 'ZOH_load/1',          'ePWM_DRV8353RS_PMSM/2');
wire(mdl, 'F280025C_FOC_ISR/1',  'CMPA_ShadowLoad/1');
% slow (Ts) -> fast (Tplant): plain hold, no extra delay in single- OR multi-tasking
try
    add(mdl, 'simulink/Signal Attributes/Rate Transition', 'RT_cmpa', [710 75 745 105], ...
        'Integrity', 'off', 'Deterministic', 'off', 'OutPortSampleTime', 'P.sim.Tplant');
    wire(mdl, 'CMPA_ShadowLoad/1', 'RT_cmpa/1');
    wire(mdl, 'RT_cmpa/1',         'ePWM_DRV8353RS_PMSM/1');
catch
    if getSimulinkBlockHandle([mdl '/RT_cmpa']) > 0, delete_block([mdl '/RT_cmpa']); end
    wire(mdl, 'CMPA_ShadowLoad/1', 'ePWM_DRV8353RS_PMSM/1');
end
wire(mdl, 'ePWM_DRV8353RS_PMSM/1', 'RT_iabc/1');
wire(mdl, 'ePWM_DRV8353RS_PMSM/2', 'RT_mech/1');
wire(mdl, 'ePWM_DRV8353RS_PMSM/3', 'RT_vavg/1');
wire(mdl, 'RT_iabc/1',           'DRV8353_CSA_F280025C_ADC/1');
wire(mdl, 'DRV8353_CSA_F280025C_ADC/1', 'F280025C_FOC_ISR/1');
wire(mdl, 'RT_mech/1',           'Demux_mech/1');
wire(mdl, 'Demux_mech/2',        'Encoder_eQEP/1');
wire(mdl, 'Encoder_eQEP/1',      'F280025C_FOC_ISR/2');
add(mdl, 'simulink/Sinks/Terminator', 'Term_w',  [1200 525 1215 540]);
add(mdl, 'simulink/Sinks/Terminator', 'Term_Te', [1200 570 1215 585]);
wire(mdl, 'Demux_mech/1', 'Term_w/1');
wire(mdl, 'Demux_mech/3', 'Term_Te/1');

% ======================= scopes ==========================================
dbgnames = 'dbg = [id iq id_ref iq_ref speed_rpm rpm_ref theta_e vd vq state i_alpha i_beta]';
% speed: ramped ref, eQEP estimate, true
add(mdl, 'simulink/Math Operations/Gain', 'Sel_speed', [700 150 760 180], ...
    'Gain', selmat([6 5], 12), 'Multiplication', 'Matrix(K*u)');
add(mdl, 'simulink/Math Operations/Gain', 'True_rpm', [1240 395 1300 425], ...
    'Gain', mat2str([60/(2*pi) 0 0], 12), 'Multiplication', 'Matrix(K*u)');
add(mdl, 'simulink/Signal Routing/Mux', 'Mux_speed', [1360 150 1365 200], 'Inputs', '2');
add(mdl, 'simulink/Sinks/Scope', 'Speed_rpm_ref_est_true', [1420 160 1460 190]);
wire(mdl, 'F280025C_FOC_ISR/3', 'Sel_speed/1');
wire(mdl, 'Sel_speed/1', 'Mux_speed/1');
wire(mdl, 'RT_mech/1', 'True_rpm/1');
wire(mdl, 'True_rpm/1', 'Mux_speed/2');
wire(mdl, 'Mux_speed/1', 'Speed_rpm_ref_est_true/1');
% id / iq
add(mdl, 'simulink/Math Operations/Gain', 'Sel_idq', [700 220 760 250], ...
    'Gain', selmat([3 1 4 2], 12), 'Multiplication', 'Matrix(K*u)');
add(mdl, 'simulink/Sinks/Scope', 'Idref_Id_Iqref_Iq', [1420 220 1460 250]);
wire(mdl, 'F280025C_FOC_ISR/3', 'Sel_idq/1');
wire(mdl, 'Sel_idq/1', 'Idref_Id_Iqref_Iq/1');
% phase currents (plant rate -> shows PWM ripple)
add(mdl, 'simulink/Sinks/Scope', 'Phase_currents_abc', [1420 290 1460 320]);
wire(mdl, 'ePWM_DRV8353RS_PMSM/1', 'Phase_currents_abc/1');
% torque vs load
add(mdl, 'simulink/Math Operations/Gain', 'Sel_Te', [1070 680 1130 710], ...
    'Gain', mat2str([0 0 1]), 'Multiplication', 'Matrix(K*u)');
add(mdl, 'simulink/Signal Routing/Mux', 'Mux_T', [1200 680 1205 730], 'Inputs', '2');
add(mdl, 'simulink/Sinks/Scope', 'Te_and_TL_Nm', [1420 690 1460 720]);
wire(mdl, 'ePWM_DRV8353RS_PMSM/2', 'Sel_Te/1');
wire(mdl, 'Sel_Te/1', 'Mux_T/1');
wire(mdl, 'ZOH_load/1', 'Mux_T/2');
wire(mdl, 'Mux_T/1', 'Te_and_TL_Nm/1');
% i_alpha / i_beta locus
add(mdl, 'simulink/Math Operations/Gain', 'Sel_ialpha', [700 290 760 310], ...
    'Gain', selmat(11, 12), 'Multiplication', 'Matrix(K*u)');
add(mdl, 'simulink/Math Operations/Gain', 'Sel_ibeta',  [700 330 760 350], ...
    'Gain', selmat(12, 12), 'Multiplication', 'Matrix(K*u)');
wire(mdl, 'F280025C_FOC_ISR/3', 'Sel_ialpha/1');
wire(mdl, 'F280025C_FOC_ISR/3', 'Sel_ibeta/1');
try
    add(mdl, 'simulink/Sinks/XY Graph', 'XY_ialpha_ibeta', [1420 360 1460 400]);
    wire(mdl, 'Sel_ialpha/1', 'XY_ialpha_ibeta/1');
    wire(mdl, 'Sel_ibeta/1',  'XY_ialpha_ibeta/2');
catch
    % XY Graph not available in this release: terminate, use foc_plots instead
    add(mdl, 'simulink/Sinks/Terminator', 'Term_ia', [1420 360 1435 375]);
    add(mdl, 'simulink/Sinks/Terminator', 'Term_ib', [1420 390 1435 405]);
    wire(mdl, 'Sel_ialpha/1', 'Term_ia/1');
    wire(mdl, 'Sel_ibeta/1',  'Term_ib/1');
end

% ======================= logging for post-processing =====================
add(mdl, 'simulink/Signal Routing/Mux', 'Mux_log', [1240 60 1245 140], 'Inputs', '6');
add(mdl, 'simulink/Sinks/To Workspace', 'foc_log', [1300 85 1370 115], ...
    'VariableName', 'foc_log', 'SaveFormat', 'Structure With Time', ...
    'SampleTime', 'P.pwm.Ts', 'MaxDataPoints', 'inf');
wire(mdl, 'RT_iabc/1', 'Mux_log/1');
wire(mdl, 'RT_mech/1', 'Mux_log/2');
wire(mdl, 'RT_vavg/1', 'Mux_log/3');
wire(mdl, 'F280025C_FOC_ISR/2', 'Mux_log/4');
wire(mdl, 'F280025C_FOC_ISR/3', 'Mux_log/5');
wire(mdl, 'F280025C_FOC_ISR/1', 'Mux_log/6');
wire(mdl, 'Mux_log/1', 'foc_log/1');

add(mdl, 'simulink/Signal Routing/Mux', 'Mux_hi', [1240 760 1245 810], 'Inputs', '2');
add(mdl, 'simulink/Sinks/To Workspace', 'plant_log', [1300 770 1370 800], ...
    'VariableName', 'plant_log', 'SaveFormat', 'Structure With Time', ...
    'SampleTime', 'P.sim.Tplant', 'MaxDataPoints', 'inf');
wire(mdl, 'ePWM_DRV8353RS_PMSM/1', 'Mux_hi/1');
wire(mdl, 'ePWM_DRV8353RS_PMSM/2', 'Mux_hi/2');
wire(mdl, 'Mux_hi/1', 'plant_log/1');

% scopes: keep all samples
scopes = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'Scope');
for s = 1:numel(scopes)
    try, set_param(scopes{s}, 'LimitDataPoints', 'off'); catch, end
end

% ---------------- annotations -------------------------------------------
note(mdl, [330 10], sprintf(['F280025C ADC ISR @ 20 kHz (SOCA at CTR=0).  ' ...
    'State: 0 offset-cal -> 1 d-axis align -> 2 speed FOC -> 9 trip.   %s'], dbgnames));
note(mdl, [760 440], ['ePWM (up-down, TBPRD=2500, AQ: CAU set / CAD clear) + dead band (RED=FED) + ' ...
    'DRV8353RS-EVM bridge (Rds_on, body diodes, 7 mOhm shunts) + PMSM + load.  Event-exact switching.']);
note(mdl, [330 450], ['Sensing: DRV8353 CSA (G=10) -> 12-bit ADC counts;  quadrature encoder -> eQEP QPOSCNT. ' ...
    'CMPA_ShadowLoad = one-PWM-period delay of the real hardware.']);

% ---------------- tidy + save --------------------------------------------
try
    set_param(mdl, 'SimulationCommand', 'update');
    fprintf('build_foc_model: model compiled OK.\n');
catch err
    warning('build_foc_model:update', 'Model update reported: %s', err.message);
end
save_system(mdl, slx);
fprintf('build_foc_model: saved %s\n', slx);
end

% =========================================================================
function b = add(mdl, lib, name, pos, varargin)
b = [mdl '/' name];
add_block(lib, b, 'Position', pos, varargin{:});
end

function wire(mdl, src, dst)
add_line(mdl, src, dst, 'autorouting', 'on');
end

function s = selmat(idx, n)
E = eye(n);
s = mat2str(E(idx, :));
end

function set_mlfcn(blk, file, Ts)
% Put the code of FILE into MATLAB Function block BLK, make the input
% called "P" a (non-tunable) parameter, and fix the block's sample time.
code = fileread(file);
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
ch.Script = code;
pd = ch.find('-isa', 'Stateflow.Data', 'Name', 'P');
pd.Scope = 'Parameter';
try, pd.Tunable = false; catch, end
try
    ch.ChartUpdate = 'DISCRETE';
    ch.SampleTime  = Ts;
catch
    % older releases: the block inherits the rate from its inputs, which
    % already carry the correct sample times in this model
end
end

function note(mdl, xy, txt)
try
    a = Simulink.Annotation([mdl '/' strrep(txt, '/', '//')]);
    a.Position = [xy xy + [600 30]];
    try, a.FontSize = 10; catch, end
catch
end
end
