function pf_setup
root=fileparts(fileparts(mfilename('fullpath')));
dependency=fullfile(root,'runtime','casadi','casadi-3.7.2-windows64-matlab2018b');
assert(isfolder(fullfile(dependency,'+casadi')),'PolyFly:MissingCasadi','Run tools/Setup-PolyFlyCasadi.ps1 first');
addpath(dependency);
assert(strcmp(casadi.CasadiMeta.version(),'3.7.2'),'PolyFly:CasadiVersion','Expected CasADi 3.7.2');
end
