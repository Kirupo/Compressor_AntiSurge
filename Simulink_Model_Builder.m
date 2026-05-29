clear; clc; bdclose all;

model='Compressor_Control';

fprintf('Building Simulink model: %s\n',model);

if bdIsLoaded(model)
    close_system(model,0);
end

new_system(model);
open_system(model);

%% helpers
add=@(blk,name,pos)add_block(blk,[model '/' name],...
    'Position',pos);

conn=@(src,dst)add_line(model,src,dst,'autorouting','on');

%% ---------------- SETPOINTS ----------------

add('simulink/Sources/Constant',...
'PR_Setpoint',[30 100 100 130]);

set_param([model '/PR_Setpoint'],...
'Value','1.8');

add('simulink/Sources/Constant',...
'MF_Setpoint',[30 300 100 330]);

set_param([model '/MF_Setpoint'],...
'Value','25');

%% MF step at 35s

add('simulink/Sources/Step',...
'MF_Step',[30 370 100 400]);

set_param([model '/MF_Step'],...
'Time','35',...
'Before','0',...
'After','5');

add('simulink/Math Operations/Sum',...
'Sum_MF_SP',[150 300 190 340]);

set_param([model '/Sum_MF_SP'],...
'Inputs','++');

%% -------- ERROR BLOCKS --------

add('simulink/Math Operations/Sum',...
'Sum_Surge',[180 100 220 140]);

set_param([model '/Sum_Surge'],...
'Inputs','+-');

add('simulink/Math Operations/Sum',...
'Sum_Thru',[180 300 220 340]);

set_param([model '/Sum_Thru'],...
'Inputs','+-');

%% -------- PID --------

add('simulink/Continuous/PID Controller',...
'Surge_PID',[280 80 380 140]);

set_param([model '/Surge_PID'],...
'P','4.7833',...
'I','4.8148',...
'D','1.1880');

add('simulink/Continuous/PID Controller',...
'Thru_PI',[280 280 380 340]);

set_param([model '/Thru_PI'],...
'P','0.1259',...
'I','0.01163',...
'D','0');

%% -------- HIGH SELECT --------

add('simulink/Math Operations/MinMax',...
'High_Select',[450 180 520 230]);

set_param([model '/High_Select'],...
'Function','max',...
'Inputs','2');

%% -------- SATURATION --------

add('simulink/Discontinuities/Saturation',...
'RV_Clamp',[580 190 650 220]);

set_param([model '/RV_Clamp'],...
'UpperLimit','100',...
'LowerLimit','0');

%% -------- VALVE --------

add('simulink/Continuous/Transfer Fcn',...
'G_rv',[720 190 820 220]);

set_param([model '/G_rv'],...
'Numerator','[1]',...
'Denominator','[0.2 1]');

%% -------- SURGE PLANT --------

add('simulink/Continuous/Transfer Fcn',...
'G_sur',[900 80 1020 120]);

set_param([model '/G_sur'],...
'Numerator','[1.8]',...
'Denominator','[1 2.5 1]');

%% -------- THROUGHPUT --------

add('simulink/Continuous/Transfer Fcn',...
'G_th',[900 300 1020 340]);

set_param([model '/G_th'],...
'Numerator','[2.2]',...
'Denominator','[3 1 0]');

%% -------- SENSORS --------

add('simulink/Continuous/Transfer Fcn',...
'H_p',[1100 80 1200 120]);

set_param([model '/H_p'],...
'Numerator','[1]',...
'Denominator','[0.05 1]');

add('simulink/Continuous/Transfer Fcn',...
'H_f',[1100 300 1200 340]);

set_param([model '/H_f'],...
'Numerator','[1]',...
'Denominator','[0.05 1]');

%% ---------- DISTURBANCE ----------

add('simulink/Sources/Step',...
'Load_Step',[720 20 780 50]);

set_param([model '/Load_Step'],...
'Time','15',...
'Before','0',...
'After','1');

add('simulink/Continuous/Transfer Fcn',...
'G_ld',[820 20 920 50]);

set_param([model '/G_ld'],...
'Numerator','[1.5]',...
'Denominator','[0.5 1]');

add('simulink/Math Operations/Sum',...
'Dist_Add',[1260 80 1300 120]);

set_param([model '/Dist_Add'],...
'Inputs','++');

%% ---------- SCOPES ----------

add('simulink/Sinks/Scope',...
'Scope_PR',[1450 80 1510 120]);

add('simulink/Sinks/Scope',...
'Scope_MF',[1450 300 1510 340]);

add('simulink/Sinks/Scope',...
'Scope_Valve',[900 220 970 260]);

%% ---------- CONNECTIONS ----------

conn('PR_Setpoint/1','Sum_Surge/1');

conn('MF_Setpoint/1','Sum_MF_SP/1');
conn('MF_Step/1','Sum_MF_SP/2');
conn('Sum_MF_SP/1','Sum_Thru/1');

conn('Sum_Surge/1','Surge_PID/1');
conn('Sum_Thru/1','Thru_PI/1');

conn('Surge_PID/1','High_Select/1');
conn('Thru_PI/1','High_Select/2');

conn('High_Select/1','RV_Clamp/1');

conn('RV_Clamp/1','G_rv/1');
conn('RV_Clamp/1','Scope_Valve/1');

conn('G_rv/1','G_sur/1');
conn('G_rv/1','G_th/1');

conn('G_sur/1','H_p/1');

conn('H_p/1','Dist_Add/1');
conn('H_p/1','Sum_Surge/2');

conn('Load_Step/1','G_ld/1');
conn('G_ld/1','Dist_Add/2');

conn('Dist_Add/1','Scope_PR/1');

conn('G_th/1','H_f/1');

conn('H_f/1','Scope_MF/1');
conn('H_f/1','Sum_Thru/2');

%% settings

set_param(model,...
'StopTime','80',...
'Solver','ode45',...
'MaxStep','0.1');

save_system(model);

fprintf('Done.\n');

open_system(model);

sim(model);
