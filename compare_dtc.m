%% compare_dtc.m
%  Baseline (no dead-time compensation) vs conventional sign(i) dead-time
%  compensation, same profile, overlaid in one figure.
%  This is the starting point for the thesis comparison: replace the
%  "P.dtc" block in foc_controller.m with the adaptive scheme and rerun.
%
%  Set useSimulink = false to run the identical code without Simulink
%  (foc_script_sim; slower but needs only MATLAB).

useSimulink = true;
mdl  = 'FOC_F280025C_DRV8353RS_Encoder';
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here);

foc_params;
P_base = P;
labels = {'uncompensated', 'sign(i) DT comp'};
Rs = cell(1,2);  Ms = cell(1,2);
for r = 1:2
    P = P_base;
    P.dtc.enable = (r == 2);
    if useSimulink
        if ~exist(fullfile(here, [mdl '.slx']), 'file'), build_foc_model(mdl); end
        load_system(fullfile(here, [mdl '.slx']));
        assignin('base', 'P', P);
        simOut = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
        Rs{r} = foc_unpack(simOut, P);
    else
        Rs{r} = foc_script_sim(P);
    end
    Ms{r} = foc_plots(Rs{r}, P, labels{r});
end
P = P_base;  assignin('base', 'P', P);

% ---------------- overlay ------------------------------------------------
figure('Name', 'Dead-time compensation: before / after', 'Color', 'w');
cols = {[0 0.45 0.74], [0.85 0.33 0.10]};
for r = 1:2
    R = Rs{r};  d = R.dbg;  t = R.t;
    w = (t >= P.post.win(1)) & (t < P.post.win(2));
    subplot(1,3,1); hold on;
    plot(d(w,11), d(w,12), '.', 'MarkerSize', 3, 'Color', cols{r});
    subplot(1,3,3); hold on;
    kk = find(w);  kk = kk(kk > 2);
    dv = R.vcmd(kk-2,1) - R.vavg(kk,1);
    im = 0.5*(R.iabc(kk-1,1) + R.iabc(kk,1));
    plot(im, dv, '.', 'MarkerSize', 3, 'Color', cols{r});
end
subplot(1,3,1); axis equal; grid on; box on;
xlabel('i_\alpha [A]'); ylabel('i_\beta [A]'); title('\alpha\beta locus'); legend(labels);
subplot(1,3,2);
bar([Ms{1}.h5 Ms{2}.h5; Ms{1}.h7 Ms{2}.h7; Ms{1}.THD Ms{2}.THD]);
set(gca, 'XTickLabel', {'5th', '7th', 'THD'}); grid on;
ylabel('% of fundamental'); legend(labels); title('i_a harmonics');
subplot(1,3,3); grid on; box on;
xlabel('i_a [A]'); ylabel('v_a^* - v_a [V]'); title('residual voltage error'); legend(labels);
