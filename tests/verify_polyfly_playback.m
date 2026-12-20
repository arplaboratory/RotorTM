function verify_polyfly_playback
% Exercise both online output choices without a solver, ROS or any network.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);rotortm_add_paths;
original=pwd;restore=onCleanup(@()cd(original));
r=pf_online_example("forest",Mode="saved",View="rviz",Plot=false);
assert(r.passed && isfile(r.replay_file));
verifyZip(r.replay_file,3);
flight=load(fullfile(r.output_dir,'history.mat'),'prepared');
app=PolyFlyWorkbench('off',true);
cleanup=onCleanup(@()delete(app.Window));
assert(strcmp(app.OutputMode.Value,'live') && strcmp(app.ReplayButton.Enable,'off'));
assert(~app.PublishROS.Value && strcmp(app.PublishROS.Enable,'off'));
app.RealTime.Value=false;
app.Prepared=flight.prepared;
app.OutputMode.Value='rviz';
app.runFlight();
assert(isempty(app.LastError),app.LastError);
assert(app.LastReport.passed && isfile(app.ReplayFile));
assert(strcmp(app.ReplayButton.Enable,'on') && strcmp(app.PublishROS.Enable,'off'));
saved=load(fullfile(app.LastReport.output_dir,'history.mat'),'args');
assert(~saved.args.NativeViewer && ~saved.args.RealTime && ~saved.args.ConnectROS);
app.ReplayButton.ButtonPushedFcn([],[]);
assert(strcmp(pwd,fileparts(app.ReplayFile)));
first=app.ReplayFile;
app.OutputMode.Value='live';
app.runFlight();
assert(isempty(app.LastError),app.LastError);
windows=findall(groot,'Tag','pf_flight_viewer');
v=getappdata(windows(1),'PolyFlyViewer');
closeLive=onCleanup(@()delete(v.Window));
assert(~v.Live && app.LastReport.passed && isempty(app.ReplayFile));
app.ReplayButton.ButtonPushedFcn([],[]);
assert(strcmp(pwd,fileparts(app.ReplayFile)) && ~strcmp(first,app.ReplayFile));
data=verifyZip(app.ReplayFile,3);
assert(norm(data.samples(end,2:7).'-v.States([1:3 7:9],end))<1e-8);
app.invalidate();
assert(strcmp(app.ReplayButton.Enable,'off') && isempty(app.ReplayFile));
disp('PolyFly Workbench playback and RViz ZIP checks passed.');
end

function flight=verifyZip(file,count)
folder=tempname;mkdir(folder);
cleanup=onCleanup(@()rmdir(folder,'s'));
unzip(file,folder);
for name=["flight.json","polyfly.rviz","LICENSE","make_bag.py", ...
 "replay.launch","replay.sh","Replay.cmd","README.txt"]
 assert(isfile(fullfile(folder,name)));
end
flight=jsondecode(fileread(fullfile(folder,'flight.json')));
assert(isequal(size(flight.obstacles),[count 6]));
s=flight.samples;
assert(size(s,2)==14 && s(1,1)==0 && all(diff(s(:,1))>0));
assert(all(abs(vecnorm(s(:,8:11),2,2)-1)<1e-8));
end
