function audit=pf_audit_flight(data,times,diagnostics,plan,setup,reference)
if nargin<6,reference=@(t,s)pf_reference(t,s,plan);end
states=[data{1},diagnostics.final_state];t=[times{1},diagnostics.final_time];
minimum=inf(1,3);gaps=zeros(numel(t),3);thrust=zeros(1,numel(t));moments=zeros(3,numel(t));saturated=false(size(t));
payload=setup.payload_params;payload.sim_start=false;
for k=1:numel(t)
 state=states(:,k);[centers,R,half]=pf_actual_geometry(state,plan.config);
 gaps(k,:)=pf_clearances(centers,R,half,plan.config);minimum=min(minimum,gaps(k,:));
 q=stateToPtPl(state(1:6));q.qd_pos=state(7:9);q.qd_vel=state(10:12);q.qd_quat=state(13:16);q.qd_omega=state(17:19);q.qd_rot=QuatToRot(q.qd_quat)';
 q=reference(t(k),q);
 [F,M]=single_payload_geometric_controller(q,t(k),setup.quad,payload);
 [Fc,Mc]=clamp_thrust_moment(F,M,setup.quad);thrust(k)=Fc;moments(:,k)=Mc;
 saturated(k)=abs(F-Fc)>1e-8||norm(M-Mc)>1e-8;
end
audit=struct('min_clearance_lower_bound',minimum,'collision_free',all(minimum>0), ...
 'clearance_pass',all(minimum>=plan.config.minimum_actual_clearance), ...
 'max_sample_interval',max(diff(t)),'sample_count',numel(t), ...
 'max_thrust',max(thrust),'min_thrust',min(thrust),'saturated_samples',nnz(saturated), ...
 'saturation_fraction',mean(saturated),'control_record','offline replay at saved ODE output states, not every internal ODE evaluation', ...
 'clearance_method','dense sampled OBB separating-axis lower bound; not a continuous collision proof');
audit.passed=audit.collision_free&&audit.clearance_pass&&all(isfinite([thrust,moments(:)']));
audit.time=t;audit.gaps=gaps;audit.thrust=thrust;audit.moments=moments;audit.saturated=saturated;
end
