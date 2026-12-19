function pf_setup(install)
% Desktop launchers install separately. Only the online setup opts into downloads.
if nargin==0,install=false;end
root=fileparts(fileparts(mfilename('fullpath')));
switch computer('arch')
 case 'win64'
  platform='windows64';
  digest='62c14a93949d907e4354c2a30741cfe03a64935b9fd88b2f14ef18edafefb28a';
 case 'glnxa64'
  platform='linux64';
  digest='931b7719f028f4545cf05801f1af49a18f30269e15911f0f1b1642b853b89d25';
 otherwise
  error('PolyFly:Platform','No bundled CasADi installer for %s.',computer('arch'));
end
package=['casadi-3.7.2-' platform '-matlab2018b'];
dependency=fullfile(root,'runtime','casadi',package);
if install && ~isfolder(dependency)
 installPackage(dependency,package,digest);
end
assert(isfile(fullfile(dependency,'+casadi','CasadiMeta.m')) && ...
 isfile(fullfile(dependency,['casadiMEX.' mexext])),'PolyFly:MissingCasadi', ...
 'Missing or incomplete CasADi installation in %s. Run setup_polyfly_online or the Windows launcher.',dependency);
addpath(dependency);
assert(strcmp(casadi.CasadiMeta.version(),'3.7.2'),'PolyFly:CasadiVersion','Expected CasADi 3.7.2');
end

function installPackage(destination,package,digest)
parent=fileparts(destination);
if ~isfolder(parent),mkdir(parent);end
stage=tempname(parent);mkdir(stage);
cleanup=onCleanup(@()rmdir(stage,'s'));
archive=fullfile(parent,[package '.zip']);
if ~isfile(archive)
 fprintf('Downloading %s from the CasADi release on GitHub...\n',package);
 url=['https://github.com/casadi/casadi/releases/download/3.7.2/' package '.zip'];
 archive=websave(fullfile(stage,'package.zip'),url,weboptions('Timeout',120));
end
md=java.security.MessageDigest.getInstance('SHA-256');
fid=fopen(archive,'rb');
assert(fid>=0,'PolyFly:Archive','Cannot read %s.',archive);
closeFile=onCleanup(@()fclose(fid));
while ~feof(fid)
 bytes=fread(fid,1048576,'*int8');
 if ~isempty(bytes),md.update(bytes);end
end
clear closeFile
actual=reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[]);
assert(strcmpi(actual,digest),'PolyFly:Checksum','SHA-256 mismatch for %s. Discard the invalid archive.',archive);
folder=fullfile(stage,'extracted');
unzip(archive,folder);
assert(isfile(fullfile(folder,['casadiMEX.' mexext])) && isfile(fullfile(folder,'+casadi','CasadiMeta.m')), ...
 'PolyFly:Archive','Unexpected package layout for %s.',package);
movefile(folder,destination);
end
