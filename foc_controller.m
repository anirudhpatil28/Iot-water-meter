function [cmpa, vcmd, dbg] = foc_controller(adc, qep, rpm_ref, P)
%FOC_CONTROLLER  Sensored FOC exactly as it runs in the F280025C ADC ISR.
%
%  Called once per PWM period (ADCINT1, after SOCA at CTR = 0). The CMPA
%  values it returns are shadow-loaded at the NEXT CTR = 0, so they act one
%  PWM period later (that delay is the Unit Delay in the Simulink model).
%
%  Inputs  (all in "register" units, like the firmware)
%    adc     : [4x1] ADCRESULT counts  [Ia; Ib; Ic; Vdc]
%    qep     : eQEP QPOSCNT (0 ... CPR-1)
%    rpm_ref : speed command [rpm]
%    P       : parameter struct (foc_params.m)
%  Outputs
%    cmpa    : [3x1] CMPA counts for ePWM1/2/3  (-1 = trip, both FETs off)
%    vcmd    : [3x1] commanded phase-to-neutral voltages [V]
%    dbg     : [12x1] [id iq id_ref iq_ref speed_rpm rpm_ref_ramped theta_e
%                      vd vq state i_alpha i_beta]
%
%  State machine (same idea as TI's labs):
%    0 OFFSET : PWM at 50 %, zero current -> average ADC offsets
%    1 ALIGN  : id ramps to I_align with theta_e = 0 -> rotor d-axis locks on
%               phase A; eQEP count captured as the electrical zero
%    2 RUN    : closed speed loop (2 kHz) + d/q current loops (20 kHz)
%    9 TRIP   : software over-current -> both FETs off in every leg
%#codegen

persistent st n ofs acc ui_d ui_q ui_w w_f cnt_prev enc_off dec id_ref iq_ref rpm_r
if isempty(st)
    st = 0;  n = 0;
    ofs = (P.adc.counts/2)*ones(3,1);  acc = zeros(3,1);
    ui_d = 0;  ui_q = 0;  ui_w = 0;  w_f = 0;
    cnt_prev = 0;  enc_off = 0;  dec = 0;
    id_ref = 0;  iq_ref = 0;  rpm_r = 0;
end

Ts    = P.pwm.Ts;
TBPRD = P.pwm.TBPRD;
pp    = P.mot.pp;
CPR   = P.qep.CPR;
dmin  = P.pwm.dmin;   dmax = P.pwm.dmax;

cmpa = round(0.5*TBPRD)*ones(3,1);
vcmd = zeros(3,1);
dbg  = zeros(12,1);

% ---------------- ADC scaling -------------------------------------------
Vdc  = max(adc(4)*P.adc.Vdc_per_count, 1.0);
iabc = P.adc.csa_sign*(adc(1:3) - ofs)*P.adc.A_per_count;

% ---------------- protection --------------------------------------------
if st == 1 || st == 2
    if max(abs(iabc)) > P.ctl.I_trip
        st = 9;
    end
end

th = 0;  we = 0;  id = 0;  iq = 0;  vd = 0;  vq = 0;  ial = 0;  ibe = 0;

if st == 0
    % ======================= OFFSET CALIBRATION ==========================
    n   = n + 1;
    acc = acc + adc(1:3);
    if n >= round(P.ctl.T_offset/Ts)
        ofs = acc/n;
        n   = 0;
        st  = 1;
    end
elseif st == 9
    % ======================= TRIPPED =====================================
    cmpa = -ones(3,1);
else
    % ======================= ALIGN / RUN =================================
    if st == 1
        n = n + 1;
        t = n*Ts;
        id_ref = P.ctl.I_align*min(1, t/P.ctl.T_align_ramp);
        iq_ref = 0;
        th = 0;
        if t >= P.ctl.T_align
            enc_off  = qep;             % electrical zero of the encoder
            cnt_prev = qep;
            w_f = 0;  ui_w = 0;  rpm_r = 0;  dec = 0;
            id_ref = 0;
            st = 2;
        end
    end
    if st == 2
        % ---- electrical angle from eQEP
        dcnt = qep - enc_off;
        th = mod(pp*2*pi*dcnt/CPR, 2*pi);
        % ---- speed loop, every N_spd ISRs
        dec = dec + 1;
        if dec >= P.ctl.N_spd
            dec = 0;
            d = qep - cnt_prev;                 % M-method on QPOSCNT
            if d >  CPR/2, d = d - CPR; end
            if d < -CPR/2, d = d + CPR; end
            cnt_prev = qep;
            w_raw = d*2*pi/CPR/P.ctl.Tspd;      % [rad/s mech]
            a_w = 1 - exp(-2*pi*P.ctl.fc_wfilt*P.ctl.Tspd);
            w_f = w_f + a_w*(w_raw - w_f);
            % reference slew limiter
            dr = P.ctl.rpm_slew*P.ctl.Tspd;
            rpm_r = rpm_r + min(max(rpm_ref - rpm_r, -dr), dr);
            e_w = rpm_r*2*pi/60 - w_f;
            ui_w = min(max(ui_w + P.ctl.Ki_w*P.ctl.Tspd*e_w, -P.ctl.Iq_max), P.ctl.Iq_max);
            iq_ref = min(max(P.ctl.Kp_w*e_w + ui_w, -P.ctl.Iq_max), P.ctl.Iq_max);
            id_ref = 0;
        end
        we = pp*w_f;
    end

    % ---------------- Clarke / Park (3 shunts) --------------------------
    ial = (2*iabc(1) - iabc(2) - iabc(3))/3;
    ibe = (iabc(2) - iabc(3))/sqrt(3);
    c = cos(th);  s = sin(th);
    id =  c*ial + s*ibe;
    iq = -s*ial + c*ibe;

    % ---------------- d/q PI current controllers ------------------------
    Vmax = Vdc*(dmax - dmin)/sqrt(3);          % linear SVPWM limit
    ed = id_ref - id;
    eq = iq_ref - iq;
    ffd = 0;  ffq = 0;
    if P.ctl.decouple
        ffd = -we*P.mot.Lq*iq;
        ffq =  we*(P.mot.Ld*id + P.mot.psi);
    end
    ui_d = min(max(ui_d + P.ctl.Ki_d*Ts*ed, -Vmax), Vmax);
    ui_q = min(max(ui_q + P.ctl.Ki_q*Ts*eq, -Vmax), Vmax);
    vd = min(max(P.ctl.Kp_d*ed + ui_d + ffd, -Vmax), Vmax);   % d-axis priority
    vqmax = sqrt(max(Vmax^2 - vd^2, 0));
    vq = min(max(P.ctl.Kp_q*eq + ui_q + ffq, -vqmax), vqmax);

    % ---------------- inverse Park (+ delay compensation) ---------------
    thc = th + P.ctl.theta_comp*we*Ts;
    c = cos(thc);  s = sin(thc);
    val = c*vd - s*vq;
    vbe = s*vd + c*vq;
    va = val;
    vb = -0.5*val + (sqrt(3)/2)*vbe;
    vc = -0.5*val - (sqrt(3)/2)*vbe;
    vcmd = [va; vb; vc];

    % ---------------- SVPWM (min-max injection) -------------------------
    vcm  = 0.5*(max(vcmd) + min(vcmd));
    dmid = 0.5*(dmax + dmin);
    duty = dmid + (vcmd - vcm)/Vdc;

    % ---------------- dead-time compensation hook -----------------------
    if P.dtc.enable
        dcomp = P.dtc.Td/Ts + P.dtc.Vf_comp/Vdc;
        duty  = duty + dcomp*min(max(iabc/P.dtc.i_th, -1), 1);
    end

    duty = min(max(duty, dmin), dmax);
    cmpa = round(TBPRD*(1 - duty));            % high-side ON while CTR > CMPA
end

dbg = [id; iq; id_ref; iq_ref; w_f*60/(2*pi); rpm_r; th; vd; vq; st; ial; ibe];
end
