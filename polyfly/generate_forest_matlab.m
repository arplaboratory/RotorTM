function [obstacles,metadata]=generate_forest_matlab(c,options)
% MATLAB port of uniform box generation/rejection in generate_forest.py.
% All sizes are FULL sizes, not the inconsistent upstream half-size names.
defaults=struct('seed',42,'count',3,'min_size',0.2,'max_size',0.45,'spacing',0.15,'height',3,'central_trunk',true);
for key=fieldnames(defaults)',if ~isfield(options,key{1}),options.(key{1})=defaults.(key{1});end,end
validateattributes(options.seed,{'numeric'},{'scalar','integer','>=',0,'<=',2^32-1});
validateattributes(options.count,{'numeric'},{'scalar','integer','>=',1});
validateattributes(options.min_size,{'numeric'},{'scalar','positive','finite'});
assert(options.max_size>=options.min_size&&isfinite(options.max_size),'PolyFly:ForestSize','Invalid size range');
validateattributes(options.spacing,{'numeric'},{'scalar','nonnegative','finite'});
stream=RandStream('mt19937ar','Seed',options.seed);
obstacles=struct('center',{},'size',{});attempts=0;
rangeLo=c.lower(1:2)+0.6;rangeHi=c.upper(1:2)-0.6;
% Bias sampling to the task extent while allowing routes around the forest.
if norm(c.goal(1:2)-c.start(1:2))>0.5
 rangeLo=max(rangeLo,min(c.start(1:2),c.goal(1:2))-[0;1.5]);
 rangeHi=min(rangeHi,max(c.start(1:2),c.goal(1:2))+[0;1.5]);
 rangeLo(1)=max(rangeLo(1),min(c.start(1),c.goal(1))+0.45);
 rangeHi(1)=min(rangeHi(1),max(c.start(1),c.goal(1))-0.45);
end
assert(all(rangeHi>rangeLo),'PolyFly:ForestBounds','Workspace is too small');
while numel(obstacles)<options.count
 attempts=attempts+1;
 sz=[options.min_size+(options.max_size-options.min_size)*rand(stream,2,1);options.height];
 if isempty(obstacles)&&options.central_trunk
  center=[(c.start(1:2)+c.goal(1:2))/2;0];
  if isfield(options,'reference_point'),center(1:2)=options.reference_point(1:2);end
 else
  center=[rangeLo+(rangeHi-rangeLo).*rand(stream,2,1);0];
 end
 candidate=struct('center',center,'size',sz);valid=true;
 for endpoint={c.start,c.goal}
  cc=c;cc.obstacles=candidate;[centers,R,half]=pf_geometry([endpoint{1};zeros(6,1)],cc);
  valid=valid&&all(pf_clearances(centers,R,half,cc)>c.margin);
 end
 for prev=obstacles
  valid=valid&&any(abs(candidate.center(1:2)-prev.center(1:2))>(candidate.size(1:2)+prev.size(1:2))/2+options.spacing);
 end
 if valid,obstacles(end+1)=candidate;elseif isempty(obstacles)&&options.central_trunk
  error('PolyFly:ForestCentral','Central obstacle conflicts with an endpoint; change the task');
 end
end
assert(numel(obstacles)==options.count,'PolyFly:ForestPacking','Could not place the requested forest; reduce count, sizes or spacing');
metadata=struct('options',options,'attempts',attempts,'generator','MATLAB uniform rejection sampler, based on PolyFly generate_forest.py','same_seed_reproducible',true);
end
