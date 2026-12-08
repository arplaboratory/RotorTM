function model = spartan_model(modelDir, pythonExe)
% One ONNX session in a separate Python process, with binary stdin/stdout.
pythonExe = char(java.io.File(char(pythonExe)).getCanonicalPath());
modelDir = char(java.io.File(char(modelDir)).getCanonicalPath());
assert(isfile(pythonExe), 'Spartan:PythonEnvironment', 'Python executable not found: %s', pythonExe);
assert(isfile(fullfile(modelDir,'policy.onnx')) && isfile(fullfile(modelDir,'norm_stats.yaml')), ...
    'Spartan:ModelFiles', 'Missing Spartan model or normalization stats in %s',modelDir);
tools = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'tools');

command = java.util.ArrayList();
parts = {pythonExe,'-B','-u',fullfile(tools,'spartan_runtime.py'),modelDir};
for k=1:numel(parts),command.add(java.lang.String(parts{k}));end
builder = java.lang.ProcessBuilder(command);
redirect=java.lang.Class.forName('java.lang.ProcessBuilder$Redirect');
inherit=redirect.getField('INHERIT');
builder.redirectError(inherit.get(builder));
process = builder.start();
input = java.nio.channels.Channels.newChannel(process.getInputStream());
output = java.io.BufferedOutputStream(process.getOutputStream());
owner = onCleanup(@()closeWorker(process,output));

stats = readFloats(352);
model.worker = owner;
model.stateMean = stats(1:16);
model.stateScale = stats(17:32) + single(1e-6);
model.futureMean = zeros(16,10,'single');
model.futureScale = zeros(16,10,'single');
cursor = 32;
row = 0;
for width=[3 3 4 3 3]
    count = 10 * width;
    model.futureMean(row+(1:width),:) = reshape(stats(cursor+(1:count)),width,10);
    cursor = cursor + count;
    model.futureScale(row+(1:width),:) = reshape(stats(cursor+(1:count)),width,10) + single(1e-6);
    cursor = cursor + count;
    row = row + width;
end
model.infer = @infer;

    function values = readFloats(count)
        buffer = java.nio.ByteBuffer.allocate(int32(4*count));
        while buffer.hasRemaining()
            assert(input.read(buffer)>=0, 'Spartan:InferenceWorker', ...
                'The Spartan Python process closed its output. Check the MATLAB startup terminal for Python errors.');
        end
        values = reshape(typecast(int8(buffer.array()),'single'),[],1);
        assert(all(isfinite(values)), 'Spartan:NonfiniteInference', 'Policy data is not finite');
    end

    function [trajectory, depth, probability] = infer(state,image)
        % MATLAB is column-major. Transpose once to send optical rows to OpenCV.
        dimensions = typecast(uint32(size(image)),'int8');
        pixels = typecast(reshape(single(image.'),1,[]),'int8');
        payload = [dimensions,reshape(typecast(single(state(:)),'int8'),1,[]),pixels];
        output.write(payload,int32(0),int32(numel(payload)));
        output.flush();
        values = readFloats(4257);
        depth = reshape(values(1:4096),64,64).';
        trajectory = reshape(values(4097:4256),16,10);
        probability = values(4257);
    end
end

function closeWorker(process,output)
% EOF lets the Windows virtual-environment launcher reap its Python child.
try,output.close();catch,end
milliseconds=javaMethod('valueOf','java.util.concurrent.TimeUnit','MILLISECONDS');
if ~process.waitFor(int64(500),milliseconds),process.destroy();end
end
