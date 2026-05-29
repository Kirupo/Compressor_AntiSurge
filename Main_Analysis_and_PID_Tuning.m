clear; clc; close all;

fprintf('=== Compressor Anti-Surge & Throughput Control ===\n');
fprintf('Ziegler-Nichols Mathematical Analysis & PID Simulation\n\n');

%% SECTION 1: PROCESS MODEL DEFINITIONS

s = tf('s');

G_sur = 1.8 / ((2*s + 1)*(0.5*s + 1));
G_th  = 2.2 / (s*(3*s + 1));

G_rv = 1/(0.2*s + 1);

H_f = 1/(0.05*s + 1);
H_p = 1/(0.05*s + 1);

G_ld = 1.5/(0.5*s + 1);

G_sur_total = minreal(G_rv*G_sur*H_p);
G_th_total  = minreal(G_rv*G_th*H_f);

%% SECTION 2: OPEN-LOOP PROCESS REACTION CURVE DATA

% Surge loop: self-regulating process, so the classical Ziegler-Nichols
% open-loop reaction-curve method can be applied directly.
t_react = 0:0.001:20;
y_sur_react = step(G_sur_total,t_react);
dy_sur = gradient(y_sur_react,t_react);
[R_sur,idx_sur] = max(dy_sur);
t_inf_sur = t_react(idx_sur);
y_inf_sur = y_sur_react(idx_sur);

K_sur = dcgain(G_sur_total);
L_sur_ol = t_inf_sur - y_inf_sur/R_sur;
T_sur_ol = K_sur/R_sur;

Kc_sur_ol_pid = 1.2*T_sur_ol/(K_sur*L_sur_ol);
Ti_sur_ol_pid = 2*L_sur_ol;
Td_sur_ol_pid = 0.5*L_sur_ol;

% Throughput loop: integrating process. The output does not settle after
% a step input, so the final linear ramp is used. The slope is R and the
% apparent dead time is found from the ramp intercept.
t_th_react = 0:0.01:80;
y_th_react = step(G_th_total,t_th_react);
tail_idx = t_th_react > 45;
ramp_fit = polyfit(t_th_react(tail_idx),y_th_react(tail_idx),1);
R_th = ramp_fit(1);
L_th_ol = -ramp_fit(2)/R_th;

Kc_th_ol_pi = 0.9/(R_th*L_th_ol);
Ti_th_ol_pi = 3.33*L_th_ol;

%% SECTION 3: CLOSED-LOOP ULTIMATE-GAIN ZIEGLER-NICHOLS DATA

% For closed-loop Ziegler-Nichols, the proportional-only loop is increased
% until sustained oscillation. In frequency-domain form:
% Ku = 1 / |G(jwu)| at phase -180 deg, and Pu = 2*pi/wu.
[Ku_sur,~,wu_sur,~] = margin(G_sur_total);
Pu_sur = 2*pi/wu_sur;

Kc_sur_cl_pid = 0.6*Ku_sur;
Ti_sur_cl_pid = 0.5*Pu_sur;
Td_sur_cl_pid = 0.125*Pu_sur;

[Ku_th,~,wu_th,~] = margin(G_th_total);
Pu_th = 2*pi/wu_th;

Kc_th_cl_p  = 0.5*Ku_th;
Kc_th_cl_pi = 0.45*Ku_th;
Ti_th_cl_pi = Pu_th/1.2;

% The textbook closed-loop ZN PI value is kept for comparison in the
% printed table and report. It is not used for the implemented throughput
% controller because this process already contains an integrator.

%% SECTION 4: SELECTED CONTROLLER VALUES FOR IMPLEMENTATION

% Surge loop selected controller:
% Closed-loop ZN PID is used because the pressure-ratio process is
% self-regulating and the open-loop and closed-loop ZN results agree closely.
Kc_sur = Kc_sur_cl_pid;
Ti_sur = Ti_sur_cl_pid;
Td_sur = Td_sur_cl_pid;

% Throughput loop selected controller:
% Open-loop ZN PI for an integrating/ramp process is used because the
% standard closed-loop ZN PI rule is unstable for this integrating plant.
Kc_th = Kc_th_ol_pi;
Ti_th = Ti_th_ol_pi;
Td_th = 0;

C_sur = pid(Kc_sur,Kc_sur/Ti_sur,Kc_sur*Td_sur);
C_th  = pid(Kc_th,Kc_th/Ti_th,Td_th);

fprintf('--- ZN OPEN-LOOP REACTION CURVE RESULTS ---\n');
fprintf('Surge: K=%.4f, R=%.4f, L=%.4f s, T=%.4f s\n',K_sur,R_sur,L_sur_ol,T_sur_ol);
fprintf('Surge ZN open-loop PID: Kc=%.4f, Ti=%.4f s, Td=%.4f s\n', ...
    Kc_sur_ol_pid,Ti_sur_ol_pid,Td_sur_ol_pid);
fprintf('Throughput: R=%.4f unit/s, L=%.4f s\n',R_th,L_th_ol);
fprintf('Throughput ZN open-loop PI: Kc=%.4f, Ti=%.4f s\n\n', ...
    Kc_th_ol_pi,Ti_th_ol_pi);

fprintf('--- ZN CLOSED-LOOP ULTIMATE-GAIN RESULTS ---\n');
fprintf('Surge: Ku=%.4f, Pu=%.4f s\n',Ku_sur,Pu_sur);
fprintf('Surge ZN closed-loop PID: Kc=%.4f, Ti=%.4f s, Td=%.4f s\n', ...
    Kc_sur_cl_pid,Ti_sur_cl_pid,Td_sur_cl_pid);
fprintf('Throughput: Ku=%.4f, Pu=%.4f s\n',Ku_th,Pu_th);
fprintf('Throughput ZN closed-loop P: Kc=%.4f\n',Kc_th_cl_p);
fprintf('Throughput ZN closed-loop PI comparison: Kc=%.4f, Ti=%.4f s\n\n', ...
    Kc_th_cl_pi,Ti_th_cl_pi);

fprintf('--- SELECTED IMPLEMENTATION VALUES ---\n');
fprintf('Surge PID: Kp=%.4f, Ki=%.4f, Kd=%.4f\n',Kc_sur,Kc_sur/Ti_sur,Kc_sur*Td_sur);
fprintf('Throughput PI: Kp=%.4f, Ki=%.4f, Kd=%.4f\n\n',Kc_th,Kc_th/Ti_th,Td_th);

%% SECTION 5: CLOSED LOOP AND FREQUENCY RESPONSE

OL_sur = C_sur*G_sur_total;
CL_sur = feedback(OL_sur,1);

OL_th = C_th*G_th_total;
CL_th = feedback(OL_th,1);

[Gm_sur,Pm_sur,Wgm_sur,Wpm_sur] = margin(OL_sur);
[Gm_th,Pm_th,Wgm_th,Wpm_th] = margin(OL_th);

T_dist_sur = feedback(G_ld,C_sur*G_sur_total);

info_sur_open = stepinfo(G_sur_total);
info_sur_cl = stepinfo(CL_sur);
info_th_cl = stepinfo(CL_th);

fprintf('--- CLOSED-LOOP RESPONSE SUMMARY ---\n');
fprintf('Surge loop: Overshoot=%.2f%%, Rise=%.3f s, Settling=%.3f s\n', ...
    info_sur_cl.Overshoot,info_sur_cl.RiseTime,info_sur_cl.SettlingTime);
fprintf('Throughput loop: Overshoot=%.2f%%, Rise=%.3f s, Settling=%.3f s\n', ...
    info_th_cl.Overshoot,info_th_cl.RiseTime,info_th_cl.SettlingTime);
fprintf('Surge controlled margin: GM=%.3f, PM=%.3f deg\n',Gm_sur,Pm_sur);
fprintf('Throughput controlled margin: GM=%.3f, PM=%.3f deg\n\n',Gm_th,Pm_th);

%% SECTION 6: FIGURE 1 - OPEN-LOOP REACTION CURVES

figure('Name','Fig1','Position',[50 50 1300 550])

subplot(1,2,1)
plot(t_react,y_sur_react,'b','LineWidth',2)
hold on
tangent_sur = R_sur*(t_react - L_sur_ol);
plot(t_react,tangent_sur,'r--','LineWidth',1.6)
yline(K_sur,'k:','Final value')
xline(L_sur_ol,'m--','L')
xline(L_sur_ol + T_sur_ol,'g--','L+T')
grid on
title('Surge Open-Loop Reaction Curve')
xlabel('Time (s)')
ylabel('Pressure-ratio response')
ylim([0 K_sur*1.15])
text(5,0.45*K_sur, ...
    sprintf('K = %.2f\nL = %.3fs\nT = %.3fs\nR = %.3f/s', ...
    K_sur,L_sur_ol,T_sur_ol,R_sur), ...
    'FontSize',10,'BackgroundColor',[1 1 .88],'EdgeColor','k')

subplot(1,2,2)
plot(t_th_react,y_th_react,'g','LineWidth',2)
hold on
plot(t_th_react,R_th*(t_th_react - L_th_ol),'r--','LineWidth',1.6)
xline(L_th_ol,'m--','L')
grid on
title('Throughput Integrating Reaction Curve')
xlabel('Time (s)')
ylabel('Mass-flow response')
text(8,max(y_th_react)*0.55, ...
    sprintf('Ramp slope R = %.2f/s\nApparent L = %.2fs\nNo finite DC gain', ...
    R_th,L_th_ol), ...
    'FontSize',10,'BackgroundColor',[1 1 .88],'EdgeColor','k')

saveas(gcf,'Fig1_OpenLoop.png')

%% SECTION 7: FIGURE 2 - BODE AND ULTIMATE-GAIN MARGINS

figure('Name','Bode','Position',[50 50 1300 800])

subplot(2,2,1)
bode(G_sur_total)
grid on
title('Surge Plant with Valve and Sensor')

subplot(2,2,2)
margin(G_sur_total)
grid on
title(sprintf('Surge Ultimate Test: Ku=%.2f, Pu=%.2fs',Ku_sur,Pu_sur))

subplot(2,2,3)
bode(G_th_total)
grid on
title('Throughput Plant with Valve and Sensor')

subplot(2,2,4)
margin(G_th_total)
grid on
title(sprintf('Throughput Ultimate Test: Ku=%.2f, Pu=%.2fs',Ku_th,Pu_th))

saveas(gcf,'Fig2_Bode.png')

%% SECTION 8: FIGURE 3 - CLOSED-LOOP RESPONSES

t = 0:0.05:80;

figure('Name','ClosedLoop','Position',[50 50 1300 550])

subplot(1,2,1)
step(CL_sur,t)
hold on
grid on
title('Surge PID Closed Loop - ZN Ultimate Tuning')
xlabel('Time (s)')
ylabel('Normalized pressure-ratio response')
yline(1,'r--','Setpoint')
legend('PID','SP','Location','best')
text(5,.35, ...
    sprintf('Kp=%.3f\nKi=%.3f\nKd=%.3f\nOS=%.1f%%\nTs=%.2fs', ...
    Kc_sur,Kc_sur/Ti_sur,Kc_sur*Td_sur, ...
    info_sur_cl.Overshoot,info_sur_cl.SettlingTime), ...
    'FontSize',10,'BackgroundColor',[0.88 1 1],'EdgeColor','k')

subplot(1,2,2)
step(CL_th,t)
hold on
grid on
title('Throughput PI Closed Loop - ZN Reaction-Curve Tuning')
xlabel('Time (s)')
ylabel('Normalized mass-flow response')
yline(1,'r--','Setpoint')
legend('PI','SP','Location','best')
text(25,.35, ...
    sprintf('Kp=%.3f\nKi=%.4f\nKd=0\nOS=%.1f%%\nTs=%.2fs', ...
    Kc_th,Kc_th/Ti_th,info_th_cl.Overshoot,info_th_cl.SettlingTime), ...
    'FontSize',10,'BackgroundColor',[0.88 1 1],'EdgeColor','k')

saveas(gcf,'Fig3_ClosedLoop.png')

%% SECTION 9: FIGURE 4 - HIGH-SELECT OVERRIDE SIMULATION

figure('Name','High Select','Position',[50 50 1400 750])

t_sim = 0:.1:80;
n = length(t_sim);

PR = 2.2*ones(1,n);
MF = 25*ones(1,n);
RV = zeros(1,n);
Override = zeros(1,n);

I_sur = 0;
I_th = 0;

e_sur_prev = 0;
e_th_prev = 0;

Ts = .1;

PR_SP = 2.8;
MF_SP_base = 25;

sur_x1 = 0;
sur_x2 = PR(1)/1.8;

th_v = 0;
th_y = MF(1);

rv_state = 0;
ld_state = 0;

rv_a = exp(-Ts/.2);
rv_b = 1-rv_a;

s1_a = exp(-Ts/2);
s1_b = 1-s1_a;

s2_a = exp(-Ts/.5);
s2_b = 1-s2_a;

tv_a = exp(-Ts/3);
tv_b = 2.2*(1-tv_a);

ld_a = exp(-Ts/.5);
ld_b = 1.5*(1-ld_a);

C_sur_out_arr = zeros(1,n);
C_th_out_arr = zeros(1,n);
MF_SP_arr = MF_SP_base*ones(1,n);

for k=2:n

    load_dist = 0;
    if t_sim(k) >= 15 && t_sim(k) < 20
        load_dist = 1;
    end

    MF_SP = MF_SP_base;
    if t_sim(k) >= 35
        MF_SP = 30;
    end
    MF_SP_arr(k) = MF_SP;

    e_sur = PR_SP - PR(k-1);
    I_sur = I_sur + (Kc_sur*Ts/(2*Ti_sur))*(e_sur + e_sur_prev);
    I_sur = max(0,min(100,I_sur));
    C_sur_out = Kc_sur*e_sur + I_sur + Kc_sur*Td_sur*(e_sur - e_sur_prev)/Ts;
    C_sur_out = max(0,min(100,C_sur_out));
    C_sur_out_arr(k) = C_sur_out;
    e_sur_prev = e_sur;

    e_th = MF_SP - MF(k-1);
    I_th = I_th + (Kc_th*Ts/(2*Ti_th))*(e_th + e_th_prev);
    I_th = max(0,min(100,I_th));
    C_th_out = Kc_th*e_th + I_th;
    C_th_out = max(0,min(100,C_th_out));
    C_th_out_arr(k) = C_th_out;
    e_th_prev = e_th;

    if C_sur_out >= C_th_out
        RV(k) = C_sur_out;
        Override(k) = 1;
        I_th = RV(k);
    else
        RV(k) = C_th_out;
        Override(k) = 0;
        I_sur = RV(k);
    end

    rv_state = rv_a*rv_state + rv_b*RV(k);

    sur_x1 = s1_a*sur_x1 + s1_b*rv_state;
    sur_x2 = s2_a*sur_x2 + s2_b*sur_x1;

    ld_state = ld_a*ld_state + ld_b*load_dist;

    PR(k) = 1.8*sur_x2 + 2.2 + ld_state;

    th_v = tv_a*th_v + tv_b*rv_state;
    th_y = th_y + Ts*th_v;
    MF(k) = max(0,th_y);

end

subplot(2,2,1)
plot(t_sim,PR,'b','LineWidth',2)
hold on
yline(PR_SP,'r--','PR SP')
grid on
title('Pressure Ratio Scope Signal')
xlabel('Time (s)')
ylabel('PR')

subplot(2,2,2)
plot(t_sim,MF,'g','LineWidth',2)
hold on
plot(t_sim,MF_SP_arr,'r--','LineWidth',1.2)
grid on
title('Mass Flow Scope Signal')
xlabel('Time (s)')
ylabel('Mass flow')
legend('MF','MF SP','Location','best')

subplot(2,2,3)
plot(t_sim,RV,'r','LineWidth',2)
hold on
plot(t_sim,C_sur_out_arr,'b--','LineWidth',1.2)
plot(t_sim,C_th_out_arr,'g--','LineWidth',1.2)
grid on
title('Recycle Valve and Competing PID Outputs')
xlabel('Time (s)')
ylabel('Valve command')
legend('Selected RV','Surge PID','Throughput PI','Location','best')

subplot(2,2,4)
area(t_sim,Override)
ylim([0 1.1])
grid on
title('High-Select Override State')
xlabel('Time (s)')
ylabel('1 = surge PID selected')

saveas(gcf,'Fig4_HighSelect.png')

%% SECTION 10: FIGURE 5 - ZN METHOD COMPARISON

figure('Name','ZN Comparison','Position',[50 50 1300 600])

C_sur_ol = pid(Kc_sur_ol_pid,Kc_sur_ol_pid/Ti_sur_ol_pid,Kc_sur_ol_pid*Td_sur_ol_pid);
C_sur_cl = pid(Kc_sur_cl_pid,Kc_sur_cl_pid/Ti_sur_cl_pid,Kc_sur_cl_pid*Td_sur_cl_pid);

C_th_ol = pid(Kc_th_ol_pi,Kc_th_ol_pi/Ti_th_ol_pi,0);
C_th_cl = pid(Kc_th_cl_pi,Kc_th_cl_pi/Ti_th_cl_pi,0);

subplot(1,2,1)
step(feedback(C_sur_ol*G_sur_total,1),feedback(C_sur_cl*G_sur_total,1),0:0.02:15)
grid on
title('Surge PID: Open-Loop ZN vs Closed-Loop ZN')
xlabel('Time (s)')
ylabel('Normalized response')
legend('Open-loop reaction PID','Closed-loop ultimate PID','Location','best')

subplot(1,2,2)
step(feedback(C_th_ol*G_th_total,1),0:0.05:80)
hold on
try
    step(feedback(C_th_cl*G_th_total,1),0:0.05:80)
catch
end
grid on
title('Throughput PI: Stable Open-Loop ZN vs Aggressive Closed-Loop ZN')
xlabel('Time (s)')
ylabel('Normalized response')
legend('Open-loop integrating PI','Closed-loop ultimate PI comparison','Location','best')

saveas(gcf,'Fig5_ZN_Comparison.png')

%% SECTION 11: ROOT LOCUS AND POLE-ZERO MAP

figure('Name','Root Locus','Position',[50 50 1200 500])

subplot(1,2,1)
rlocus(G_sur_total)
grid on
title('Surge Plant Root Locus')

subplot(1,2,2)
pzmap(CL_sur,CL_th)
grid on
legend('Surge closed loop','Throughput closed loop')
title('Closed-Loop Pole-Zero Map')

saveas(gcf,'Fig6_RootLocus_PZMap.png')

%% SECTION 12: WRITE NUMERIC RESULTS FOR THE REPORT GENERATOR

results = struct();
results.K_sur = K_sur;
results.R_sur = R_sur;
results.L_sur_ol = L_sur_ol;
results.T_sur_ol = T_sur_ol;
results.Kc_sur_ol_pid = Kc_sur_ol_pid;
results.Ti_sur_ol_pid = Ti_sur_ol_pid;
results.Td_sur_ol_pid = Td_sur_ol_pid;
results.Ku_sur = Ku_sur;
results.Pu_sur = Pu_sur;
results.Kc_sur_cl_pid = Kc_sur_cl_pid;
results.Ti_sur_cl_pid = Ti_sur_cl_pid;
results.Td_sur_cl_pid = Td_sur_cl_pid;
results.Kc_sur = Kc_sur;
results.Ki_sur = Kc_sur/Ti_sur;
results.Kd_sur = Kc_sur*Td_sur;
results.R_th = R_th;
results.L_th_ol = L_th_ol;
results.Kc_th_ol_pi = Kc_th_ol_pi;
results.Ti_th_ol_pi = Ti_th_ol_pi;
results.Ku_th = Ku_th;
results.Pu_th = Pu_th;
results.Kc_th_cl_p = Kc_th_cl_p;
results.Kc_th_cl_pi = Kc_th_cl_pi;
results.Ti_th_cl_pi = Ti_th_cl_pi;
results.Kc_th = Kc_th;
results.Ki_th = Kc_th/Ti_th;
results.Kd_th = Td_th;
results.OS_sur = info_sur_cl.Overshoot;
results.Rise_sur = info_sur_cl.RiseTime;
results.Settle_sur = info_sur_cl.SettlingTime;
results.OS_th = info_th_cl.Overshoot;
results.Rise_th = info_th_cl.RiseTime;
results.Settle_th = info_th_cl.SettlingTime;
results.Gm_sur = Gm_sur;
results.Pm_sur = Pm_sur;
results.Gm_th = Gm_th;
results.Pm_th = Pm_th;

save('ZN_Tuning_Results.mat','results');

fprintf('Figures saved: Fig1 through Fig6. Numeric results saved to ZN_Tuning_Results.mat.\n');
