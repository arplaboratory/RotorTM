function options=rotortm_options(options,defaultTime,defaultStop)
% Runtime-only additions. Existing dynamics and controller equations are unchanged.
defaults=struct('TimeLimit',defaultTime,'MinRunTime',0,'StopAtGoal',defaultStop, ...
 'RealTime',true,'PublishROS',true,'PublishDesiredPath',true,'WallTimeLimit',Inf,'HistorySeconds',Inf, ...
 'MaxPathPoints',Inf,'InitialFrameHook',[],'FrameHook',[], ...
 'ReferenceUpdate',[],'GoalRadius',[],'InitialYaw',0,'GoalAllowed',@()true);
names=fieldnames(defaults);
for k=1:numel(names)
 if ~isfield(options,names{k}), options.(names{k})=defaults.(names{k}); end
end
validateattributes(options.TimeLimit,{'numeric'},{'scalar','positive','finite'});
end
