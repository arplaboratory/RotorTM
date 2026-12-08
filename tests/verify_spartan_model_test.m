function verify_spartan_model_test
% Conversion checks run independently of the flight Workbench.
root=rotortm_add_paths;
profiles=spartan_profiles();
trajectories=cell(1,numel(profiles));
for k=1:numel(profiles)
 p=profiles(k);
 result=spartan_fixed_input(root,2,5,p.speed);
 assert(result.passed&&result.model_speed_mps==p.speed);
 assert(strcmp(result.checkpoint,sprintf('policy_ep%04d.pth',p.epoch)));
 assert(isequal(size(result.steps),[10 7]));
 trajectories{k}=result.steps;
end
assert(norm(trajectories{1}(:,2:7)-trajectories{2}(:,2:7),'fro')>1e-4);
assert(norm(trajectories{2}(:,2:7)-trajectories{3}(:,2:7),'fro')>1e-4);
disp('Spartan fixed-input conversion checks passed.');
end
