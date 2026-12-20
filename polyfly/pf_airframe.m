function [faces,vertices]=pf_airframe
% Read the bundled OGRE v1.41 Hummingbird, whose shared vertex buffer
% contains float32 XYZ and normals, followed by one 32-bit index list.
% Reduce the static mesh once. Only its parent transform moves during flight.
persistent F V
if isempty(F)
 root=fileparts(fileparts(mfilename('fullpath')));
 file=fullfile(root,'mesh','hummingbird.mesh');
 fid=fopen(file,'rb','ieee-le');
 assert(fid>=0,'PolyFly:Mesh','Missing %s.',file);
 cleanup=onCleanup(@()fclose(fid));
 assert(fread(fid,1,'uint16')==4096 && strcmp(fgetl(fid),'[MeshSerializer_v1.41]'), ...
  'PolyFly:Mesh','Expected the bundled Hummingbird mesh.');
 % Offsets are specific to the supplied asset, not a general OGRE importer.
 fseek(fid,38,'bof');n=fread(fid,1,'uint32');
 assert(n==109779,'PolyFly:Mesh','Unexpected vertex count.');
 fseek(fid,96,'bof');xyz=fread(fid,[6 n],'single');
 assert(fread(fid,1,'uint16')==hex2dec('4000'),'PolyFly:Mesh','Missing submesh.');
 fread(fid,1,'uint32');fgetl(fid);
 shared=fread(fid,1,'uint8');count=fread(fid,1,'uint32');wide=fread(fid,1,'uint8');
 assert(shared && wide && count==114792,'PolyFly:Mesh','Unexpected triangle format.');
 triangles=fread(fid,[3 count/3],'uint32').'+1;
 % Match the 0.5 scale used by the RViz system marker.
 [F,V]=reducepatch(triangles,.5*xyz(1:3,:).',6500);
end
faces=F;vertices=V;
end
