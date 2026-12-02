function verify_polyfly_recovery_execution(directPrepared)
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);rotortm_add_paths;
out=fullfile(root,'results','polyfly_user_decisions','integrated_recovery');
report=struct('passed',false,'cases',{{}},'failures',{{}});
try
 previous=cd(root);cleanup=onCleanup(@()cd(previous));
 settings=struct('start',[0;0;0],'radius',.6,'period',20,'duration',16,'path',[0 0 0;.5 0 .15;2.5 0 0], ...
 'mass',.07,'length',.5,'initial_slack',false);
 c=pf_configuration([],pf_pointmass_setup(.07,.5));
 if nargin<1||isempty(directPrepared),directPrepared=pf_workflow('polyfly',settings,c,'if_blocked');end
 runCase('polyfly_single',directPrepared);
 opts=struct('seed',42,'count',3,'min_size',.2,'max_size',.35,'spacing',.15);
 [c.obstacles,metadata]=generate_forest_matlab(c,opts);
 prepared=pf_workflow('polyfly',settings,c,'if_blocked');prepared.workflow.forest=metadata;
 runCase('forest_seed42',prepared);report.passed=true;
catch ex
 report.failures{end+1}=struct('id',ex.identifier,'message',ex.message,'stack',{ex.stack});
end
saveProgress;disp(report);
if ~report.passed,error('PolyFly:RecoveryExecution','Execution checks failed; see execution_validation.json');end
 function saveProgress
  rotortm_write_json(fullfile(out,'execution_validation.json'),report);
 end
 function runCase(name,prepared)
  folder=fullfile(out,name);if ~isfolder(folder),mkdir(folder);end
  save(fullfile(folder,'prepared.mat'),'prepared');
  result=run_rotortm_demo('Scenario','pointmass','Trajectory','polyfly','PreparedTrajectory',prepared, ...
   'PayloadMass',.07,'CableLength',.5,'PublishROS',false,'ConnectROS',false,'RealTime',false,'Visualize',false,'OutputDir',folder);
  entry=struct('name',name,'passed',result.passed,'N',numel(prepared.plan.h),'iterations',prepared.plan.iterations, ...
   'rmse',result.rmse,'max_position_error',result.max_position_error,'endpoint_error',result.endpoint_error, ...
   'clearance',result.polyfly.min_clearance_lower_bound);
  report.cases{end+1}=entry;saveProgress;
  assert(result.passed,'PolyFly:RecoveryFlight','Execution failed: %s',name);
 end
end
