function info=rotortm_trajectory_info(value)
persistent current
if nargin, current=value; end
info=current;
end
