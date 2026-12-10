function adc = adc_sense(iabc, P)
%ADC_SENSE  DRV8353 current-sense amplifiers + F280025C 12-bit ADC.
%  Triggered by ePWM SOCA at CTR = 0 (centre of the low-side ON interval),
%  so this block runs at the PWM rate and sees the currents at that instant.
%
%  adc = [Ia_cnt; Ib_cnt; Ic_cnt; Vdc_cnt]   (0 ... 4095, as ADCRESULT regs)
%
%  CSA:  V_SO = VREF/2 + csa_sign * G * Rsh * i      (DRV835x datasheet form)
%#codegen

cnt_per_V = P.adc.counts/P.adc.Vref;
adc = zeros(4,1);
for ph = 1:3
    vso = P.adc.Vbias + P.adc.csa_sign*P.adc.V_per_A*iabc(ph);
    c   = vso*cnt_per_V + P.adc.offset_err(ph) + P.adc.noise_lsb*randn;
    adc(ph) = min(max(round(c), 0), P.adc.counts - 1);
end
cv = P.inv.Vdc/P.adc.Vdc_per_count + P.adc.noise_lsb*randn;
adc(4) = min(max(round(cv), 0), P.adc.counts - 1);
end
