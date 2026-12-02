function [path,info]=pf_seed(c)
% Use source A*, then adapt its reverse result to the RotorTM route interface.
[~,info]=pf_source_seed(c);
p=info.reverse_path(:,end:-1:1);
path=[p;repmat(c.start(3),1,size(p,2))];
path(:,1)=c.start;path(:,end)=c.goal;
end
