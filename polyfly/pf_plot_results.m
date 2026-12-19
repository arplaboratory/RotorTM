function fig=pf_plot_results(prepared,history,report)
% Render only logged samples. Clearance values include the final audit sample.
style=pf_visual_style;
c=prepared.config;
t=history.times{1};
actual=history.data{1}(1:3,:);ref=history.desired{1}(1:3,:);
% Let MATLAB dock the report within the browser viewport.
fig=figure('Name','PolyFly | Flight report','NumberTitle','off','Color','w','WindowStyle','docked');
if isprop(fig,'Theme'),fig.Theme='light';end
tiles=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
status='FAILED';if report.passed,status='PASSED';end
title(tiles,sprintf('PolyFly   /   %s   /   %s   /   FLIGHT %s',upper(report.workflow.example), ...
 upper(report.workflow.plan_source),status),'FontSize',15);
if ~isempty(prepared.plan)
 v=prepared.plan.verification;
 label=sprintf('Minimum sampled reference distance %.3f m   |   Planning margin %.3f m', ...
  min(v.min_verified_distance),c.margin);
 if ~v.margin_satisfied
  subtitle(tiles,[label '   |   Below margin'],'Color',[.72 .28 .03]);
 else
  subtitle(tiles,label);
 end
end
for panel=1:2
 ax=nexttile(tiles);hold(ax,'on');grid(ax,'on');box(ax,'on');
 for obs=c.obstacles
  vertices=obs.center.'+obs.size.'.*(dec2bin(0:7,3)-'0'-.5);
  faces=[1 2 4 3;5 6 8 7;1 2 6 5;3 4 8 7;1 3 7 5;2 4 8 6];
  patch(ax,'Faces',faces,'Vertices',vertices,'FaceColor',[.43 .5 .57], ...
   'EdgeColor',[.36 .4 .45],'FaceAlpha',.17,'EdgeAlpha',.4,'HandleVisibility','off');
 end
 plot3(ax,ref(1,:),ref(2,:),ref(3,:),'Color',style.reference,'LineWidth',2.4);
 plot3(ax,actual(1,:),actual(2,:),actual(3,:),'--','Color',style.actual,'LineWidth',1.6);
 scatter3(ax,c.start(1),c.start(2),c.start(3),45,[0 .47 .39],'filled');
 scatter3(ax,c.goal(1),c.goal(2),c.goal(3),60,[.1 .2 .35],'d','LineWidth',1.5);
 xlabel(ax,'x (m)');ylabel(ax,'y (m)');axis(ax,'equal');axis(ax,'padded');
 if panel==1
  view(ax,-38,24);zlabel(ax,'z (m)');title(ax,'Payload trajectory');
 else
  view(ax,2);title(ax,'Top view');
  legend(ax,{'Reference','Payload','Start','Goal'},'Location','southoutside','Orientation','horizontal');
 end
end
ax=nexttile(tiles);
plot(ax,t,vecnorm(actual-ref),'LineWidth',1.6,'Color',style.reference);grid(ax,'on');
title(ax,sprintf('Tracking error   /   RMSE %.1f mm',1000*report.rmse));
xlabel(ax,'Time (s)');ylabel(ax,'Position error (m)');
ax=nexttile(tiles);
if isempty(c.obstacles)
 plot(ax,t,actual-ref,'LineWidth',1.4);
 title(ax,'Tracking error by axis');ylabel(ax,'Signed error (m)');legend(ax,{'x','y','z'});
else
 d=load(fullfile(report.output_dir,'collision_controls.mat'),'audit');
 plot(ax,d.audit.time,d.audit.gaps,'LineWidth',1.4);hold(ax,'on');
 yline(ax,0,'k:','HandleVisibility','off');
 title(ax,'Sampled clearance lower bounds');ylabel(ax,'Distance (m)');
 legend(ax,{'Payload','Cable','Quadrotor'},'Location','best');
end
grid(ax,'on');xlabel(ax,'Time (s)');drawnow;
end
