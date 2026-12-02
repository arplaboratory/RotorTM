function gaps=pf_clearances(centers,rotations,half,c)
gaps=inf(1,3);
for j=1:numel(c.obstacles)
 for k=1:3
  gaps(k)=min(gaps(k),pf_box_clearance(centers{k},rotations{k},half{k},c.obstacles(j)));
 end
end
end
