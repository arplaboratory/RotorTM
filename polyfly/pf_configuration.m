function c=pf_configuration(input,setup)
c=polyfly_single_obstacle;
if ~isempty(input)
 if ischar(input)||isstring(input),input=feval(char(input));end
 assert(isstruct(input)&&isscalar(input),'PolyFly:Configuration','PlannerConfig must be a scalar struct or configuration function name');
 for name=fieldnames(input)',c.(name{1})=input.(name{1});end
end
assert(strcmp(setup.name,'pointmass'),'PolyFly:Scenario','PolyFly v1 supports the single point-mass scenario');
c.mass_quad=setup.quad.mass;c.mass_load=setup.payload_params.mass;c.cable_length=setup.payload_params.cable_length;
assert(norm(c.start-setup.start(1:3))<1e-9,'PolyFly:Start','Planner start must match simulation initial payload position');
end
