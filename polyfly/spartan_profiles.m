function profiles=spartan_profiles(speed)
% The handoff profiles are shared by the exporter and Workbench.
root=fileparts(fileparts(mfilename('fullpath')));
profiles=jsondecode(fileread(fullfile(root,'tools','spartan_profiles.json')));
if nargin>0
 validateattributes(speed,{'numeric'},{'scalar','real','finite'});
 profiles=profiles([profiles.speed]==speed);
 assert(isscalar(profiles),'Spartan:SpeedProfile','Choose the 3, 4 or 6 m/s Spartan policy.');
end
end
