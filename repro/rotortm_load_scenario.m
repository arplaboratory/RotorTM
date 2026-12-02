function setup=rotortm_load_scenario(name)
scenarios=rotortm_scenarios; index=find(strcmp({scenarios.name},name),1);
assert(~isempty(index),'RotorTM:UnknownScenario','Unknown scenario: %s',name);
setup=scenarios(index);
setup.quad=read_control_gains_params(setup.uav_gains,read_uav_params(setup.uav));
setup.payload_params=robot_team_setup(setup.payload,setup.uav,setup.mechanism);
setup.payload_params=read_control_gains_params(setup.payload_gains,setup.payload_params);
p=setup.payload_params;
if ~isempty(setup.initial)
 initial=ReadYaml(['config/initial_condition/' setup.initial '.yaml']);
 a=initial.payload_start;
 setup.start=[a.x;a.y;a.z;a.qw;a.qx;a.qy;a.qz];
 setup.robots=cell(1,numel(initial.robot_start));
 for k=1:numel(initial.robot_start)
  a=initial.robot_start{k}; setup.robots{k}=[a.x;a.y;a.z];
 end
else
 setup.start=[0;0;0;1;0;0;0]; setup.robots=cell(1,p.nquad);
 for k=1:p.nquad, setup.robots{k}=p.rho_robot(:,k); end
end
assert(numel(setup.robots)==p.nquad,'RotorTM:RobotCount','Initial-condition robot count mismatch');
end
