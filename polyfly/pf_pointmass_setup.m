function setup=pf_pointmass_setup(mass,length)
previous=cd(fileparts(fileparts(mfilename('fullpath'))));cleanup=onCleanup(@()cd(previous));
setup=rotortm_load_scenario('pointmass');
if nargin<1||isempty(mass),mass=setup.payload_params.mass;end
if nargin<2||isempty(length),length=setup.payload_params.cable_length;end
validateattributes(mass,{'numeric'},{'scalar','positive','finite'});
validateattributes(length,{'numeric'},{'scalar','positive','finite'});
setup.payload_params.mass=mass;setup.payload_params.cable_length=length;
setup.robots={setup.start(1:3)+[0;0;length]};
end
