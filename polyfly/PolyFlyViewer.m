classdef PolyFlyViewer < handle
 % MATLAB-only viewer for RotorTM point-mass states, independent of ROS.
 properties (SetAccess=private)
  Window; Axes; Body; Payload; Cable; Trail; Depth; Center; Telemetry
  Status; Play; Slider; Speed; Clock; Camera
  Times=[]; States=[]; Index=1; Live=true; Playing=false; Paused=false
 end
 properties (Access=private)
  LastDraw; LastDepth=-Inf; Duration; SceneLimits; Following=false
 end
 methods
  function obj=PolyFlyViewer(prepared,visible)
   if nargin<2,visible='on';end
   obj.Duration=prepared.finish;
   obj.Camera=pf_depth_camera(prepared.config);
   ink=[.08 .15 .24];blue=[.01 .38 .49];
   w=uifigure('Name','PolyFly  |  3D flight and depth','Visible','off', ...
    'Position',[60 35 1120 640],'Color','w','Tag','pf_flight_viewer');
   obj.Window=w;
   if isprop(w,'Theme'),w.Theme='light';end
   layout=uigridlayout(w,[3,2],'ColumnWidth',{'1x',300},'RowHeight',{36,'1x',62}, ...
    'Padding',[16 12 16 10],'ColumnSpacing',16,'BackgroundColor','w');
   obj.Status=uilabel(layout,'Text','LIVE   /   Payload flight','FontSize',18,'FontWeight','bold','FontColor',ink);
   uilabel(layout,'Text','FORWARD DEPTH    /    m','FontWeight','bold','FontColor',blue);
   obj.Axes=uiaxes(layout);
   obj.buildScene(prepared);
   side=uigridlayout(layout,[5 1],'RowHeight',{272,'1x',32,32,32}, ...
    'Padding',[4 0 4 0],'RowSpacing',5,'BackgroundColor','w');
   obj.buildDepthPanel(side);
   obj.Telemetry=uilabel(side,'Text','','FontColor',ink,'FontSize',13);
   uibutton(side,'Text','Follow quadrotor','ButtonPushedFcn',@(~,~)obj.follow());
   uibutton(side,'Text','Reset 3D view','ButtonPushedFcn',@(~,~)obj.resetView(false));
   uibutton(side,'Text','Top view','ButtonPushedFcn',@(~,~)obj.resetView(true));
   bar=uigridlayout(layout,[1 4],'ColumnWidth',{92,82,'1x',130},'BackgroundColor','w','Padding',[0 8 0 8]);
   bar.Layout.Row=3;bar.Layout.Column=[1 2];
   obj.Play=uibutton(bar,'Text','Pause','FontWeight','bold','BackgroundColor',blue, ...
    'FontColor','w','ButtonPushedFcn',@(~,~)obj.toggle());
   obj.Speed=uidropdown(bar,'Items',{'0.25x','0.5x','1x','2x','4x'}, ...
    'ItemsData',[.25 .5 1 2 4],'Value',1,'Enable','off');
   obj.Slider=uislider(bar,'Limits',[0 1],'Value',0,'Enable','off', ...
    'MajorTicks',[],'MinorTicks',[],'ValueChangedFcn',@(~,e)obj.seek(e.Value));
   obj.Clock=uilabel(bar,'Text','0.00 s','HorizontalAlignment','right','FontWeight','bold','FontColor',ink);
   setappdata(w,'PolyFlyViewer',obj);
   movegui(w,'center');w.Visible=visible;
  end

  function record(obj,t,x)
   if ~isgraphics(obj.Window),return;end
   obj.Times(end+1)=t;obj.States(:,end+1)=x(:);
   % Preserve every control frame. Limit graphics traffic on MATLAB Online.
   if isempty(obj.LastDraw) || toc(obj.LastDraw)>=.065 || obj.Paused
    obj.show(numel(obj.Times));
    while obj.Paused && isgraphics(obj.Window),pause(.04);end
    obj.LastDraw=tic;
   end
  end

  function finish(obj,passed)
   if ~isgraphics(obj.Window) || ~obj.Live,return;end
   obj.Live=false;obj.Paused=false;result='Flight check failed';
   if passed,result='Flight check passed';end
   obj.Status.Text=['REPLAY   /   ' result];
   obj.Play.Text='Replay';
   if numel(obj.Times)<2
    obj.Play.Enable='off';return
   end
   obj.Duration=obj.Times(end);
   obj.Slider.Enable='on';obj.Speed.Enable='on';
   obj.show(numel(obj.Times));
  end

  function toggle(obj)
   if obj.Live
    obj.Paused=~obj.Paused;
    if obj.Paused,obj.Play.Text='Resume';else,obj.Play.Text='Pause';end
   elseif obj.Playing
    obj.Playing=false;obj.Play.Text='Play';
   elseif numel(obj.Times)>1
    if obj.Index==numel(obj.Times),obj.show(1);end
    if ~isgraphics(obj.Window),return;end
    obj.Playing=true;obj.Play.Text='Pause';
    t=obj.Times(obj.Index);previous=tic;
    while obj.Playing && isgraphics(obj.Window)
     dt=toc(previous);previous=tic;t=t+dt*obj.Speed.Value;
     k=find(obj.Times<=t,1,'last');
     if k~=obj.Index,obj.show(k);end
     if ~isgraphics(obj.Window),break;end
     if obj.Index==numel(obj.Times)
      obj.Playing=false;obj.Play.Text='Replay';break
     end
     pause(.015);
    end
   end
  end

  function seek(obj,fraction)
   if obj.Live || isempty(obj.Times),return;end
   obj.Playing=false;
   [~,k]=min(abs(obj.Times-fraction*obj.Duration));
   obj.Play.Text='Play';
   if k==numel(obj.Times),obj.Play.Text='Replay';end
   obj.show(k);
  end

  function follow(obj)
   if isempty(obj.Times),return;end
   obj.resetView(false);
   obj.Following=true;
   obj.track(obj.States(1:3,obj.Index),obj.States(7:9,obj.Index));
  end

  function resetView(obj,top)
   ax=obj.Axes;
   obj.Following=false;
   axis(ax,obj.SceneLimits);
   if top,view(ax,2);else,view(ax,-32,30);end
   ax.CameraViewAngleMode='auto';ax.CameraTargetMode='auto';
  end
 end

 methods (Static)
  function obj=fromHistory(file,visible)
   % Re-open a saved Workbench or example flight without a solver.
   if nargin<2,visible='on';end
   d=load(file,'prepared','times','data','diagnostics','report');
   assert(isfield(d,'prepared')&&~isempty(d.prepared)&&strcmp(d.prepared.scenario,'pointmass'), ...
    'PolyFly:History','Use a PolyFly Workbench or online example history.mat.');
   t=[d.times{1}(:).' d.diagnostics.final_time];
   x=[d.data{1} d.diagnostics.final_state];
   assert(numel(t)==size(x,2)&&size(x,1)>=16&&all(isfinite(t))&&all(diff(t)>=0)&& ...
    all(isfinite(x),'all')&&t(end)>t(1),'PolyFly:History','Invalid flight samples.');
   [t,idx]=unique(t,'last');
   obj=PolyFlyViewer(d.prepared,visible);
   obj.Times=t-t(1);obj.States=x(:,idx);obj.finish(d.report.passed);obj.seek(0);
  end
 end

 methods (Access=private)
  function buildDepthPanel(obj,side)
   % Match tools/polyfly_rviz.py. The display saturates at 3 m, while
   % the camera and the center reading retain their full measurement range.
   navy=[15 20 29]/255;white=[238 243 248]/255;
   stops=[250 69 30;255 192 47;59 206 145;45 125 226;67 61 157]/255;
   near=.10;far=3;step=.001;
   ramp=interp1(linspace(near,far,size(stops,1)),stops,near:step:far);
   panel=uipanel(side,'BorderType','none','BackgroundColor',navy);
   cam=obj.Camera;
   ax=uiaxes(panel);ax.Toolbar.Visible='off';disableDefaultInteractivity(ax);
   obj.Depth=imagesc(ax,zeros(cam.height,cam.width,'single'));
   axis(ax,'image');axis(ax,'off');ax.InnerPosition=[12 62 268 201];
   % One millimetre per color bin. The first bin is for missing returns (0).
   colormap(ax,[navy;ramp]);clim(ax,[near-1.5*step far+.5*step]);
   hold(ax,'on');
   crosshair=cam.principalPoint+1;
   plot(ax,crosshair(1),crosshair(2),'+','Color',navy,'LineWidth',2.5,'MarkerSize',10);
   plot(ax,crosshair(1),crosshair(2),'w+','LineWidth',1,'MarkerSize',10);
   obj.Center=uilabel(panel,'Text','Center','Position',[12 36 268 23], ...
    'FontColor',white,'FontSize',13,'FontWeight','bold');
   scale=uiaxes(panel,'Tag','pf_depth_scale');
   scale.Toolbar.Visible='off';disableDefaultInteractivity(scale);
   image(scale,'CData',repmat(reshape(ramp,1,[],3),9,1),'XData',[near far],'YData',[21 29]);
   scale.YDir='normal';axis(scale,[near far 0 30]);axis(scale,'off');
   scale.InnerPosition=[12 5 268 30];
   ticks=[near 1 2 far];labels={'0.10','1','2','3+ m'};
   align={'left','center','center','right'};
   for k=1:numel(ticks)
    text(scale,ticks(k),9,labels{k},'HorizontalAlignment',align{k}, ...
     'Color',white,'FontUnits','pixels','FontSize',12);
   end
  end

  function track(obj,p,q)
   mid=(p+q)/2;
   radius=max(.46,.5*norm(q-p)+.22);
   limits=mid+[-radius radius];
   axis(obj.Axes,reshape(limits.',1,6));
  end

  function show(obj,k)
   obj.Index=k;t=obj.Times(k);s=obj.States(:,k);
   p=s(1:3);q=s(7:9);R=QuatToRot(s(13:16)).';
   obj.Body.Matrix=[R q;0 0 0 1];
   obj.Payload.Matrix=[eye(3) p;0 0 0 1];
   if obj.Following,obj.track(p,q);end
   set(obj.Cable,'XData',[p(1) q(1)],'YData',[p(2) q(2)],'ZData',[p(3) q(3)]);
   path=obj.States(1:3,1:k);
   set(obj.Trail,'XData',path(1,:),'YData',path(2,:),'ZData',path(3,:));
   if (~obj.Live && (~obj.Playing || k==numel(obj.Times))) || t<obj.LastDepth || t-obj.LastDepth>=1/obj.Camera.frameRate-1e-8
    depth=pf_render_depth(obj.Camera,q,s(13:16));
    center=depth(obj.Camera.height/2+1,obj.Camera.width/2+1);
    if isfinite(center),value=sprintf('%.2f m',center);
    elseif center<0,value='< 0.10 m';else,value='No return';end
    depth(~isfinite(depth))=0;
    obj.Depth.CData=depth;obj.Center.Text=['Center    ' value];obj.LastDepth=t;
   end
   obj.Telemetry.Text=sprintf('Quadrotor height     %.2f m\nPayload height        %.2f m\nPayload speed         %.2f m/s\nCable span               %.2f m', ...
    q(3),p(3),norm(s(4:6)),norm(q-p));
   obj.Slider.Value=min(1,t/max(eps,obj.Duration));
   if obj.Live,obj.Clock.Text=sprintf('%.2f s',t);
   else,obj.Clock.Text=sprintf('%.2f / %.2f s',t,obj.Duration);end
   drawnow;
  end

  function buildScene(obj,prepared)
   ax=obj.Axes;c=prepared.config;hold(ax,'on');
   ax.Color=[.97 .98 1];ax.FontSize=11;axis(ax,'equal');grid(ax,'on');
   xlabel(ax,'x (m)');ylabel(ax,'y (m)');zlabel(ax,'z (m)');
   t=linspace(0,prepared.finish,300);ref=zeros(3,numel(t));
   for k=1:numel(t),r=prepared.handle(t(k),[]);ref(:,k)=r.pos_des;end
   extent=[ref c.goal c.start];
   for b=c.obstacles
    lo=b.center-b.size/2;hi=b.center+b.size/2;
    extent=[extent lo hi]; %#ok<AGROW>
    vertices=lo.'+(dec2bin(0:7,3)-'0').*b.size.';
    patch(ax,'Vertices',vertices,'Faces',[1 2 4 3;5 6 8 7;1 2 6 5;3 4 8 7;1 3 7 5;2 4 8 6], ...
     'FaceColor',[.18 .57 .72],'FaceAlpha',.22,'EdgeColor',[.12 .41 .54],'EdgeAlpha',.65);
   end
   low=min(extent,[],2)-[.34;.34;.08];high=max(extent,[],2)+[.34;.34;.12];
   low(3)=min(-.08,min(ref(3,:))-.13);
   high(3)=max(high(3),max(ref(3,:))+c.cable_length+.24);
   obj.SceneLimits=reshape([low high].',1,6);
   axis(ax,obj.SceneLimits);
   ground=pf_ground_geometry;z=ground.center(3)+ground.size(3)/2;
   [gx,gy]=meshgrid(linspace(low(1),high(1),13),linspace(low(2),high(2),13));
   surf(ax,gx,gy,z+zeros(size(gx)),'FaceColor',[.75 .81 .86],'FaceAlpha',.24, ...
    'EdgeColor',[.54 .62 .69],'EdgeAlpha',.32);
   refLine=plot3(ax,ref(1,:),ref(2,:),ref(3,:),'Color',[.42 .14 .73],'LineWidth',2.6);
   obj.Trail=plot3(ax,NaN,NaN,NaN,'Color',[.88 .16 .13],'LineWidth',2);
   start=scatter3(ax,c.start(1),c.start(2),c.start(3),50,[.01 .52 .39],'filled');
   goal=scatter3(ax,c.goal(1),c.goal(2),c.goal(3),80,[.08 .18 .26],'d','LineWidth',1.8);
   obj.Cable=plot3(ax,NaN,NaN,NaN,'Color',[.12 .19 .26],'LineWidth',2.2);
   obj.Body=hgtransform('Parent',ax);obj.Payload=hgtransform('Parent',ax);
   [faces,vertices]=pf_airframe;
   patch('Parent',obj.Body,'Faces',faces,'Vertices',vertices,'EdgeColor','none', ...
    'FaceColor',[.11 .24 .35],'FaceLighting','gouraud','AmbientStrength',.48);
   line('Parent',obj.Body,'XData',[0 .13],'YData',[0 0],'ZData',[.021 .021], ...
    'Color',[1 .46 .04],'LineWidth',3);
   [x,y,z]=sphere(18);
   surface('Parent',obj.Payload,'XData',.05*x,'YData',.05*y,'ZData',.05*z, ...
    'FaceColor',[1 .52 .06],'EdgeColor','none','FaceLighting','gouraud');
   obj.resetView(false);camlight(ax,'headlight');
   legend(ax,[refLine obj.Trail start goal],{'Reference','Payload','Start','Goal'}, ...
    'Location','southoutside','Orientation','horizontal','AutoUpdate','off','Box','off');
  end
 end
end
