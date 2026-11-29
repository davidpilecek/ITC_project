function results = compare_height()
% Run from the initialized project session. Both runs use the live plant.
src = 'efficient_discrete_ADRC';
Ts = evalin('base','Ts_h');
p = evalin('base','adrcD.z');
assert(abs(Ts-p.Ts)<1e-12,'Height controller and plant sample times disagree.');
[~,mdl] = fileparts(tempname);
new_system(mdl);
cleanup = onCleanup(@()close_system(mdl,0));
add_block('built-in/Subsystem',[mdl '/PlantCopy']);
Simulink.BlockDiagram.copyContentsToSubsystem(src,[mdl '/PlantCopy']);
Simulink.BlockDiagram.expandSubsystem([mdl '/PlantCopy']);
cfg = copy(getActiveConfigSet(src));
set_param(cfg,'Name','HeightComparison');
attachConfigSet(mdl,cfg);
setActiveConfigSet(mdl,'HeightComparison');
for b = find_system(mdl,'BlockType','ToFile')'
    set_param(b{1},'Filename',[tempname '.mat']);
end
s = [mdl '/Subsystem'];
for item = ["Step3","In1","U1"]
    tap = char("log"+item);
    add_block('simulink/Sinks/To Workspace',[s '/' tap], ...
        'VariableName',tap,'SaveFormat','Timeseries','SampleTime',num2str(Ts));
    if item=="U1"
        ports=get_param([s '/U1'],'PortHandles');
        line=get_param(ports.Inport,'Line');
        source=get_param(line,'SrcPortHandle');
        sink=get_param([s '/' tap],'PortHandles');
        add_line(s,source,sink.Inport);
    else
        add_line(s,char(item+"/1"),[tap '/1']);
    end
end
rows = runCase(mdl,"ADRC",NaN,NaN,NaN);
% Parallel PID: backward Euler integral and filtered derivative on height.
% Nominal acceleration plant b0/s^2. Match a three-pole polynomial,
% then select bandwidth using the nonlinear model's tracking error.
add_block('simulink/Math Operations/Sum',[s '/Error'],'Inputs','+-');
add_line(s,'Step3/1','Error/1'); add_line(s,'In1/1','Error/2');
add_block('simulink/Discrete/Discrete PID Controller',[s '/PI'], ...
    'Controller','PI','SampleTime',num2str(Ts),'IntegratorMethod','Backward Euler');
add_block('simulink/Discrete/Discrete Transfer Fcn',[s '/MeasuredDerivative'], ...
    'SampleTime',num2str(Ts));
add_block('simulink/Math Operations/Sum',[s '/PIDcommand'],'Inputs','+-');
add_line(s,'Error/1','PI/1'); add_line(s,'In1/1','MeasuredDerivative/1');
add_line(s,'PI/1','PIDcommand/1'); add_line(s,'MeasuredDerivative/1','PIDcommand/2');
for dest = ["U1","logU1"]
    delete_line(s,'ADRC_z/1',char(dest+"/1"));
    add_line(s,'PIDcommand/1',char(dest+"/1"));
end
for w = p.wc*[0.5 0.75 1 1.25]
    kp=1.5*w^2/p.b0; ki=0.25*w^3/p.b0; kd=2.25*w/p.b0;
    tau=1/(8*w);
    set_param([s '/PI'],'P',num2str(kp,17),'I',num2str(ki,17));
    set_param([s '/MeasuredDerivative'],'Numerator',mat2str(kd*[1 -1]/(tau+Ts)), ...
        'Denominator',mat2str([1 -tau/(tau+Ts)]));
    rows=[rows;runCase(mdl,"PID",kp,ki,kd)]; %#ok<AGROW>
end
results=rows;
disp(results);
end

function row=runCase(mdl,controller,Kp,Ki,Kd)
out=sim(mdl,'ReturnWorkspaceOutputs','on');
t=out.logIn1.Time(:); y=out.logIn1.Data(:);
r=out.logStep3.Data(:); u=out.logU1.Data(:);
IAE=trapz(t,abs(r-y)); FinalError=r(end)-y(end);
PeakAboveFinal_m=max(0,max(y)-r(end)); PeakAbsCommand=max(abs(u));
row=table(controller,Kp,Ki,Kd,IAE,FinalError,PeakAboveFinal_m,PeakAbsCommand);
end

