function bridge=spartan_rviz(root)
% Drive the existing RViz ROS1 topics from Windows without ROS Toolbox.
uri=getenv('ROTORTM_MASTER_URI');
parts=regexp(uri,'^http://([^:/]+):[0-9]+/?$','tokens','once');
assert(~isempty(parts),'Spartan:RVizSession','Start Workbench and RViz with start-polyfly.cmd.');
script=fullfile(root,'tools','spartan_rviz.py');
script=strrep(script,'\','/');
assert(numel(script)>2&&script(2)==':','Spartan:RVizPath','The Workbench must be on a Windows drive visible to WSL.');
script=['/mnt/',lower(script(1)),script(3:end)];
args={fullfile(getenv('SystemRoot'),'System32','wsl.exe'),'-d','Ubuntu-20.04','--','/usr/bin/env', ...
 'PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages','LD_LIBRARY_PATH=/opt/ros/noetic/lib', ...
 ['ROS_MASTER_URI=',uri],['ROS_IP=',parts{1}],'/usr/bin/python3','-u',script};
command=java.util.ArrayList();
for k=1:numel(args),command.add(java.lang.String(args{k}));end
builder=java.lang.ProcessBuilder(command);
errorLog=[tempname,'.log'];
builder.redirectError(java.io.File(errorLog));
worker=builder.start();
output=java.io.BufferedOutputStream(worker.getOutputStream());
reader=java.io.BufferedReader(java.io.InputStreamReader(worker.getInputStream()));
bridge.owner=onCleanup(@()closeWorker(worker,output,errorLog));
ready=readReply();
assert(ready.ready,'Spartan:RVizBridge','Could not start the Spartan RViz publisher.');
mesh='';
bridge.scene=@scene;
bridge.frame=@frame;
bridge.paths=@paths;
bridge.finish=@finish;

 function scene(camera,config,baseline,sketch,vehicleMesh)
  mesh=vehicleMesh;
  data=struct('kind','scene','camera',struct('height',camera.height,'width',camera.width, ...
   'frame_id',camera.frameId,'f',camera.focalLength,'cx',camera.principalPoint(1),'cy',camera.principalPoint(2)), ...
   'obstacles',config.obstacles,'ground',pf_ground_geometry(config),'start',config.start, ...
   'goal',config.goal,'guide',sketch.guide.','baseline',baseline.','style',pf_visual_style);
  send(data,[]);
 end

 function frame(state,captured,waitForViewer)
  body=state(13:16);body(2:4)=-body(2:4);
  packet=struct('kind','frame','payload',state(1:3),'quad',state(7:9), ...
   'body_orientation',body,'camera_position',captured.position,'camera_orientation',captured.orientation, ...
   'mesh',mesh,'wait',waitForViewer);
  pixels=typecast(reshape(single(captured.image.'),1,[]),'int8');
  send(packet,pixels);
  if waitForViewer
   result=readReply();
   assert(result.initial_rendered,'Spartan:RVizCamera','RViz did not render the initial Spartan camera frame.');
   pause(2.5);
  end
 end

 function paths(actual,reference)
  send(struct('kind','paths','actual',actual.','reference',reference.'),[]);
 end

 function info=finish()
  send(struct('kind','finish'),[]);
  info=readReply();
 end

 function send(packet,pixels)
  message=typecast(unicode2native(jsonencode(packet),'UTF-8'),'int8');
  bytes=[typecast(uint32(numel(message)),'int8'),message,reshape(pixels,1,[])];
  output.write(bytes,int32(0),int32(numel(bytes)));
  output.flush();
 end

 function response=readReply
  clock=tic;
  while toc(clock)<16
   if reader.ready()
    raw=reader.readLine();
    if isempty(raw)&&~worker.isAlive(),break;end
    line=char(raw);
    if startsWith(line,'{'),response=jsondecode(line);return;end
   elseif ~worker.isAlive()
    break;
   else
    pause(.03);
   end
  end
  details='';
  if isfile(errorLog),details=strtrim(fileread(errorLog));end
  if worker.isAlive(),status='timed out';else,status='stopped';end
  error('Spartan:RVizBridge','The Spartan RViz publisher %s. %s',status,details);
 end
end

function closeWorker(worker,output,errorLog)
try,output.close();catch,end
ms=javaMethod('valueOf','java.util.concurrent.TimeUnit','MILLISECONDS');
if ~worker.waitFor(int64(1000),ms),worker.destroy();end
if isfile(errorLog),delete(errorLog);end
end
