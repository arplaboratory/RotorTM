function verify_polyfly_circle_guidance
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);rotortm_add_paths;
out=fullfile(root,'results','polyfly_flexible_circle');if ~isfolder(out),mkdir(out);end
previous=cd(root);cleanup=onCleanup(@()cd(previous));
report=struct('passed',false,'checks',{{}});
try
 settings=struct('start',[0;0;0],'radius',.6,'period',20,'duration',16, ...
  'path',[0 0 0;.5 0 .15;2.5 0 0],'mass',.07,'length',.5,'initial_slack',false);
 setup=pf_pointmass_setup(.07,.5);base=pf_configuration([],setup);
 base.lower(1)=-2;base.obstacles=struct('center',{},'size',{});
 nominal=pf_nominal('circle',settings);
 before=pf_reference_route(pf_task_config(base,setup,nominal),nominal);
 [~,at]=min(before.checkpoint_positions(1,:));blockedPoint=before.checkpoint_positions(:,at);
 changed=before;changed.obstacles=struct('center',blockedPoint,'size',[.2;.2;3]);
 after=pf_reference_route(pf_task_config(changed,setup,nominal),nominal);
 assert(isequal(before.circle_task.original_checkpoints,after.circle_task.original_checkpoints));
 assert(norm(after.checkpoint_positions(:,at)-blockedPoint)>.2);
 assert(strcmp(after.circle_task.checkpoint_mode,'soft')&&after.circle_task.moved(at));
 assert(isequal(after.lower,base.lower)&&isequal(after.upper,base.upper));
 assert(after.global_planner_robot_radius==base.global_planner_robot_radius&&after.margin==base.margin);
 report.checks{end+1}='An obstacle placed at an old guide regenerates a displaced guide; stale task data and user settings are handled correctly';
 % AABB expansion is deliberately conservative at corners. It must remain
 % a seed preference and must not reject a source-initializable task.
 corner=base;corner.obstacles=struct('center',[.425;.425;0],'size',[.2;.2;3]);
 fallback=pf_reference_route(pf_task_config(corner,setup,nominal),nominal);
 assert(strcmp(fallback.circle_task.seed_info.method,'A* Circle fallback'));
 assert(strcmp(fallback.circle_task.checkpoint_mode,'soft')&&size(fallback.seed_path,2)>2);
 report.checks{end+1}='Conservative seed geometry falls back to the original initializer instead of adding a feasibility gate';
 partial=settings;partial.duration=8;partialNominal=pf_nominal('circle',partial);
 short=pf_reference_route(pf_task_config(changed,setup,partialNominal),partialNominal);
 assert(norm(short.goal-partialNominal.stop)<1e-12);
 assert(abs(short.circle_task.requested_sweep-2*pi)>.5);
 assert(all(diff(short.circle_task.reference_progress)>=0));
 report.checks{end+1}='Regenerated guides retain partial-Circle goal and ordered task phase';
 elevatedSettings=settings;elevatedSettings.height=.5;elevatedNominal=pf_nominal('circle',elevatedSettings);
 elevatedBase=base;elevatedBase.upper(3)=1.5;
 blockedClimb=elevatedBase;blockedClimb.obstacles=struct('center',[0;0;.4],'size',[.2;.2;.3]);
 climbFailed=false;
 try
  pf_reference_route(pf_task_config(blockedClimb,setup,elevatedNominal),elevatedNominal);
 catch climbEx
  climbFailed=strcmp(climbEx.identifier,'PolyFly:CircleClimbBlocked');
 end
 assert(climbFailed,'Blocked vertical climb must be rejected clearly.');
 planarWall=elevatedBase;planarWall.obstacles=struct('center',[-.6;0;.5],'size',[.2;2;1.0]);
 elevatedRoute=pf_reference_route(pf_task_config(planarWall,setup,elevatedNominal),elevatedNominal);
 assert(all(abs(elevatedRoute.checkpoint_positions(3,:)-.5)<1e-12));
 assert(any(elevatedRoute.circle_task.moved));
 elevatedCorner=elevatedBase;elevatedCorner.obstacles=struct('center',[.425;.425;.5],'size',[.2;.2;1.0]);
 elevatedFallback=pf_reference_route(pf_task_config(elevatedCorner,setup,elevatedNominal),elevatedNominal);
 assert(strcmp(elevatedFallback.circle_task.seed_info.method,'A* Circle fallback'));
 assert(all(abs(elevatedFallback.checkpoint_positions(3,:)-.5)<1e-12));
 floorSettings=settings;floorSettings.height=1.0;floorNominal=pf_nominal('circle',floorSettings);
 floorClear=elevatedBase;floorClear.upper(3)=2.0;
 floorClear.obstacles=struct('center',[-.6;0;0],'size',[.2;2;.4]);
 floorWorkflow=pf_workflow('circle',floorSettings,floorClear,'if_blocked');
 assert(~floorWorkflow.workflow.used_polyfly,'Low obstacle below elevated Circle envelope should not block nominal.');
 report.checks{end+1}='Elevated Circle checks vertical climb, keeps detours in the target z plane, and ignores disjoint-z obstacles';
 report.passed=true;
catch ex
 report.error=struct('id',ex.identifier,'message',ex.message,'stack',{ex.stack});
end
rotortm_write_json(fullfile(out,'guidance_validation.json'),report);disp(report);
if ~report.passed,error('PolyFly:CircleGuidance','Circle guidance checks failed');end
end
