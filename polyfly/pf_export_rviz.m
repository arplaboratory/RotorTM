function archive=pf_export_rviz(historyFile)
% Export recorded point-mass poses with a standalone ROS Noetic player.
historyFile=char(historyFile);
root=fileparts(fileparts(mfilename('fullpath')));
d=load(historyFile,'report','data','desired','times','diagnostics','prepared');
assert(d.report.passed && strcmp(d.report.scenario,'pointmass') && ~isempty(d.prepared), ...
 'PolyFly:ReplayFile','Choose a passed PolyFly flight.');
t=[d.times{1}(:).' d.diagnostics.final_time];
x=[d.data{1} d.diagnostics.final_state];
desired=[d.desired{1}(1:3,:) d.prepared.stop(:)];
assert(all(isfinite([t;x;desired]),'all') && all(diff(t)>=0) && t(end)>t(1), ...
 'PolyFly:ReplayFile','Flight samples are invalid.');
% Export at most 20 Hz plus the final state, retaining original sample times.
idx=unique([find(diff([-1 floor((t-t(1))*20+1e-8)])>0) numel(t)]);
q=x(13:16,idx);
assert(all(vecnorm(q)>eps),'PolyFly:ReplayFile','Invalid attitude.');
q=q./vecnorm(q);
% Simulator-to-body WXYZ -> body-to-world XYZW for ROS.
samples=[t(idx)-t(1);x(1:3,idx);x(7:9,idx);-q(2:4,:);q(1,:);desired(:,idx)].';
c=d.prepared.config;
boxes=zeros(numel(c.obstacles),6);
for k=1:numel(c.obstacles)
 boxes(k,:)=[c.obstacles(k).center.' c.obstacles(k).size.'];
end
flight=struct('samples',samples,'obstacles',{num2cell(boxes,2)},'goal',c.goal,'source',d.report.trajectory);
folder=fileparts(historyFile);
[~,runName]=fileparts(folder);
out=fullfile(folder,'rviz');
if ~isfolder(out),mkdir(out);end
archive=fullfile(out,['PolyFly-' runName '.zip']);
if isfile(archive),return;end
stage=tempname;mkdir(stage);
cleanup=onCleanup(@()rmdir(stage,'s'));
rotortm_write_json(fullfile(stage,'flight.json'),flight);
copyfile(fullfile(root,'tools','rviz_replay','*'),stage);
copyfile(fullfile(root,'launch','polyfly.rviz'),stage);
copyfile(fullfile(root,'LICENSE'),stage);
zip(archive,{'flight.json','polyfly.rviz','LICENSE','make_bag.py', ...
 'replay.launch','replay.sh','Replay.cmd','README.txt'},stage);
end
