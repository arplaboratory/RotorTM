function c=pf_task_config(input,setup,nominal)
c=pf_reset_task_data(pf_configuration(input,setup));
c.task_kind='polyfly';
if ~isempty(nominal),c.goal=nominal.stop;c.task_kind=nominal.kind;end
end
