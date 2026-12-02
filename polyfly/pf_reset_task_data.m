function c=pf_reset_task_data(c)
% Discard derived task data while retaining user configuration.
markers={'task_kind','circle_task','reference_task','checkpoint_positions','checkpoint_indices'};
if any(isfield(c,markers))
 fields=[markers,{'seed_path'}];fields=fields(isfield(c,fields));
 if ~isempty(fields),c=rmfield(c,fields);end
end
end
