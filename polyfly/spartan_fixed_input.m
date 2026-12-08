function result=spartan_fixed_input(root,depth,goalX,speed)
% Validate an existing ONNX export against the checkpoint with uniform depth.
if nargin<4,speed=3;end
profile=spartan_profiles(speed);
artifacts=fullfile(root,'runtime','spartan');
python=fullfile(artifacts,'venv','Scripts','python.exe');
checkpoints=fullfile(artifacts,'checkpoints');
export=fullfile(artifacts,profile.model_dir);
tool=fullfile(root,'tools','export_spartan.py');
assert(isfile(python)&&isfile(fullfile(export,'policy.onnx')), ...
 'Spartan:ModelFiles','Export the %g m/s Spartan model before running this check.',speed);
resultPath=[tempname,'.json'];logPath=[tempname,'.log'];
cleanup=onCleanup(@()removeTestFiles(resultPath,logPath));
argumentsList={python,'-B',tool,checkpoints,export,'--verify-only','--speed',sprintf('%d',speed),'--depth-m', ...
 sprintf('%.9g',depth),'--goal-x-m',sprintf('%.9g',goalX),'--result-json',resultPath};
command=java.util.ArrayList();
for k=1:numel(argumentsList),command.add(java.lang.String(argumentsList{k}));end
builder=java.lang.ProcessBuilder(command);
builder.redirectErrorStream(true);
builder.redirectOutput(java.io.File(logPath));
process=builder.start();
seconds=javaMethod('valueOf','java.util.concurrent.TimeUnit','SECONDS');
if ~process.waitFor(int64(60),seconds)
 process.destroy();
 error('Spartan:TestTimeout','The Spartan model test timed out.');
end
if process.exitValue()~=0 || ~isfile(resultPath)
 message=strtrim(fileread(logPath));lines=splitlines(string(message));lines=lines(strlength(lines)>0);
 if ~isempty(lines),message=char(lines(end));end
 error('Spartan:TestRun','Spartan model test failed. %s',message);
end
result=jsondecode(fileread(resultPath));
end

function removeTestFiles(resultPath,logPath)
for file={resultPath,logPath}
 if isfile(file{1}),delete(file{1});end
end
end
