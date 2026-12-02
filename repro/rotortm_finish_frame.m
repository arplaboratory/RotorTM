function [data,desired,times,diagnostics,stop]=rotortm_finish_frame(data,desired,times,diagnostics,options,simTime,state,trajhandle)
% Bounded returned history and a hook for streaming complete frame data.
diagnostics.final_time=simTime;
diagnostics.final_state=state;
diagnostics.wall_seconds=toc(diagnostics.clock);
diagnostics.frames=diagnostics.frames+1;
if ~all(isfinite(state)), error('RotorTM:NonfiniteState','State contains NaN or Inf at t=%g',simTime); end
if ~isempty(options.FrameHook)
 options.FrameHook(simTime,state,trajhandle(simTime,[]),diagnostics.wall_seconds);
end
if isfinite(options.HistorySeconds)
 for k=1:numel(times)
  keep=times{k}>=simTime-options.HistorySeconds;
  times{k}=times{k}(keep); data{k}=data{k}(:,keep); desired{k}=desired{k}(:,keep);
 end
end
stop=diagnostics.wall_seconds>=options.WallTimeLimit;
if stop, diagnostics.status='wall_duration_reached'; end
end
