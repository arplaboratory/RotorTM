function rotortm_connect_ros
% ROTORTM_MASTER_URI and ROTORTM_NODE_HOST are set by the Windows launcher.
uri=getenv('ROTORTM_MASTER_URI'); host=getenv('ROTORTM_NODE_HOST');
rosshutdown;
if isempty(uri)
 rosinit;
elseif isempty(host)
 rosinit(uri);
else
 rosinit(uri,'NodeHost',host);
end
end
